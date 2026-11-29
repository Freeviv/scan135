"""Measure the vertical R/G/B line offsets of the final scan in a USBPcap capture (streaming, works on *.gz).

usage: python3 -I measure_channel_offsets.py <capture.pcapng[.gz]> <pixels_per_line> <exposures>

exposures: 1 for a normal scan, 2 for an IR ("toggle") scan whose lines alternate between two exposures.
The final scan starts at the bulk header with wIndex 8 and ends with the wValue 0x8D command. Lines are
pixel-interleaved R,G,B, 16-bit little-endian. For every sampled column and exposure, the 50 % crossings of
each channel are located with sub-line interpolation; the script prints the mean R-B and G-B offsets in lines
of that exposure, plus the line count and a check that the stream is a whole number of lines.
"""
import array
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcapng  # noqa: E402
from decode_usbpcap import parse_usbpcap  # noqa: E402

COLUMN_FRACTIONS = [0.30 + 0.025 * i for i in range(17)]  # inside the film window of a strip holder


def stream_final_scan(path):
    """Yields the bulk-IN payloads of the final scan."""
    dev = None
    active = False
    for _lt, _ts, d, _orig in pcapng.packets(path):
        p = parse_usbpcap(d)
        if p['xfer'] == 2 and p['resp'] and p['payload'][:2] == b'\x12\x01' and \
                struct.unpack_from('<HH', p['payload'], 8) == (0x07B3, 0x1436):
            dev = p['dev']
        if dev is None or p['dev'] != dev:
            continue
        if p['xfer'] == 2 and not p['resp'] and p['stage'] == 0:
            bm, _br, wv, wi, _wl = struct.unpack('<BBHHH', p['payload'][:8])
            if bm == 0x40 and wv == 0x82:
                if wi == 8:
                    active = True
                elif wi == 1:
                    active = False
            elif bm == 0x40 and wv == 0x8D and active:
                return
        elif active and p['xfer'] == 3 and p['ep'] & 0x80 and p['resp']:
            yield p['payload']


def crossings(values, start):
    if not values:
        return []
    hi, lo = max(values[start:]), min(values[start:])
    th = (hi + lo) / 2
    out = []
    for i in range(start + 1, len(values)):
        a, b = values[i - 1], values[i]
        if (a < th) != (b < th):
            out.append(i - 1 + (th - a) / (b - a))
    return out


def main():
    path, width, exposures = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    line_bytes = width * 6
    cols = [int(f * width) for f in COLUMN_FRACTIONS]
    # profiles[exposure][column][channel] -> samples along the scan
    profiles = [[[array.array('H') for _ in range(3)] for _ in cols] for _ in range(exposures)]
    buf = bytearray()
    nlines = 0
    total = 0
    for chunk in stream_final_scan(path):
        total += len(chunk)
        buf += chunk
        while len(buf) >= line_bytes:
            line = array.array('H')
            line.frombytes(bytes(buf[:line_bytes]))
            del buf[:line_bytes]
            exp = nlines % exposures
            for k, x in enumerate(cols):
                for ch in range(3):
                    profiles[exp][k][ch].append(line[3 * x + ch])
            nlines += 1
    print(f'final scan: {total} bytes = {nlines} lines of {line_bytes} bytes, remainder {len(buf)}')
    for exp in range(exposures):
        diffs = []
        for k in range(len(cols)):
            n = len(profiles[exp][k][0])
            start = n // 20  # skip the top of the holder
            cr = [crossings(list(profiles[exp][k][ch]), start) for ch in range(3)]
            if len(cr[0]) == len(cr[1]) == len(cr[2]) and cr[2]:
                diffs += [(r - b, g - b) for r, g, b in zip(*cr)]
        if diffs:
            rb = sum(d[0] for d in diffs) / len(diffs)
            gb = sum(d[1] for d in diffs) / len(diffs)
            print(f'exposure {exp}: {len(diffs)} edges, R-B {rb:.2f} lines, G-B {gb:.2f} lines')
        else:
            print(f'exposure {exp}: no consistent edges found')


if __name__ == '__main__':
    main()
