"""Decode a USBPcap pcapng of the scanner into a Genesys-level transaction log.

usage: python3 -I decode_usbpcap.py <capture.pcapng> <out.txt> [--bulkdump DIR]

Only USBPcap captures (link type 249, recorded on Windows) are supported. Successful write-acknowledge
polls (wValue 0x8E, wIndex 0x20) are folded into "(ack-poll xN)" lines. --bulkdump stores every bulk
OUT transfer <= 64 KiB and every bulk IN transfer <= 8 KiB as a file. Follow up with collapse_loops.py
to fold repeated polling loops.
"""
import hashlib
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcapng  # noqa: E402


def parse_usbpcap(d):
    """USBPcap packet header: u16 hdrlen, u64 irp, u32 status, u16 function, u8 info (bit0 = completion),
    u16 bus, u16 device, u8 endpoint, u8 transfer type, u32 data length [, u8 control stage]."""
    hl, irp, status, func, info, bus, dev, ep, xfer, dlen = struct.unpack_from('<HQIHBHHBBI', d, 0)
    stage = d[27] if xfer == 2 and hl >= 28 else None
    return dict(irp=irp, status=status, func=func, resp=bool(info & 1), bus=bus, dev=dev, ep=ep, xfer=xfer,
                stage=stage, payload=d[hl:hl + dlen], dlen=dlen)


def main():
    path, out = sys.argv[1], sys.argv[2]
    bulkdir = sys.argv[4] if len(sys.argv) > 4 and sys.argv[3] == '--bulkdump' else None
    if bulkdir:
        os.makedirs(bulkdir, exist_ok=True)
    pending = {}  # irp -> (ts, setup, outdata)
    target_dev = None
    t0 = None
    lines = []
    ack_run = 0
    bulk_seq = 0

    def emit(ts, s):
        nonlocal ack_run
        if ack_run:
            lines.append(f'{"":>10}   (ack-poll x{ack_run})')
            ack_run = 0
        lines.append(f'{(ts - t0) / 1e6:10.3f} {s}')

    for lt, ts, d, orig in pcapng.packets(path):
        if lt != 249:
            continue
        p = parse_usbpcap(d)
        if t0 is None:
            t0 = ts
        # find the scanner: device descriptor response with 07b3:1436
        if p['xfer'] == 2 and p['resp'] and len(p['payload']) >= 18 and p['payload'][:2] == b'\x12\x01':
            vid, pid = struct.unpack_from('<HH', p['payload'], 8)
            if (vid, pid) == (0x07B3, 0x1436):
                if target_dev != p['dev']:
                    target_dev = p['dev']
                    emit(ts, f'# scanner at bus {p["bus"]} dev {p["dev"]} bcdDevice {p["payload"][12:14][::-1].hex()}')
        if target_dev is None or p['dev'] != target_dev:
            continue
        if p['xfer'] == 2:  # control
            if not p['resp'] and p['stage'] == 0:
                setup = p['payload'][:8]
                pending[p['irp']] = (ts, setup, p['payload'][8:])
            elif p['resp']:
                if p['irp'] not in pending:
                    continue
                ts0, setup, odata = pending.pop(p['irp'])
                bm, breq, wv, wi, wl = struct.unpack('<BBHHH', setup)
                idata = p['payload'] if bm & 0x80 else b''
                st = '' if p['status'] == 0 else f' STATUS={p["status"]:#x}'
                if bm & 0x60 != 0x40:
                    emit(ts0, f'STD  {setup.hex()} in={idata.hex()}{st}')
                    continue
                if bm & 0x80 and wv == 0x8E and wi == 0x20 and wl == 1:
                    if idata[:1] and idata[0] & 1:
                        ack_run += 1
                    else:
                        emit(ts0, f'ACK-POLL not ready: {idata.hex()}')
                    continue
                if not bm & 0x80 and wv in (0x83, 0x183):
                    hi = 0x100 if wv == 0x183 else 0
                    pairs = ' '.join(f'{hi | odata[i]:03x}={odata[i + 1]:02x}' for i in range(0, len(odata) - 1, 2))
                    emit(ts0, f'WREG {pairs}{st}')
                elif bm & 0x80 and wv in (0x8E, 0x18E) and (wi & 0xFF) == 0x22:
                    reg = (wi >> 8) | (wv & 0x100)
                    emit(ts0, f'RREG {reg:03x} -> {idata.hex()}{st}')
                elif not bm & 0x80 and wv == 0x82:
                    emit(ts0, f'BULKHDR req={breq:02x} idx={wi:04x} addr={struct.unpack_from("<I", odata, 0)[0]:08x} len={struct.unpack_from("<I", odata, 4)[0]}{st}')
                else:
                    dirn = 'IN ' if bm & 0x80 else 'OUT'
                    data = idata if bm & 0x80 else odata
                    emit(ts0, f'CTRL {dirn} req={breq:02x} val={wv:04x} idx={wi:04x} len={wl} data={data.hex()}{st}')
        elif p['xfer'] == 3:  # bulk
            is_in = bool(p['ep'] & 0x80)
            if is_in and p['resp']:
                data = p['payload']
            elif not is_in and not p['resp']:
                data = p['payload']
            else:
                continue
            bulk_seq += 1
            h = hashlib.sha1(data).hexdigest()[:10]
            name = ''
            if bulkdir and len(data) <= 65536 and (not is_in or len(data) <= 8192):
                name = f' file=b{bulk_seq:05d}_{"in" if is_in else "out"}.bin'
                with open(os.path.join(bulkdir, name.split('=')[1]), 'wb') as f:
                    f.write(data)
            head = data[:16].hex()
            emit(ts, f'BULK {"IN " if is_in else "OUT"} ep={p["ep"]:02x} len={len(data)} sha1={h} head={head}{name}')
        elif p['xfer'] == 1:  # interrupt
            if p['resp'] and p['payload']:
                emit(ts, f'INTR ep={p["ep"]:02x} data={p["payload"].hex()}')
    with open(out, 'w') as f:
        f.write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
