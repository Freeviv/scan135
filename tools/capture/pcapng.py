"""Minimal pcapng reader for USB captures (usbmon mmapped / USBPcap). Reads *.gz captures as a stream."""
import gzip
import struct


def _open(path):
    return gzip.open(path, 'rb') if str(path).endswith('.gz') else open(path, 'rb')

def blocks(path):
    with _open(path) as f:
        endian = '<'
        while True:
            hdr = f.read(8)
            if len(hdr) < 8:
                return  # end of file (a truncated last block is ignored)
            btype, blen = struct.unpack(endian + 'II', hdr)
            if btype == 0x0A0D0D0A:
                bom = f.read(4)
                endian = '<' if bom == b'\x4d\x3c\x2b\x1a' else '>'
                blen = struct.unpack(endian + 'I', hdr[4:])[0]
                body = bom + f.read(blen - 12)
            else:
                body = f.read(blen - 8)
            yield btype, body[:-4], endian

def packets(path):
    """yields (linktype, ts_raw, data)"""
    ifaces = []
    for btype, body, e in blocks(path):
        if btype == 1:
            ifaces.append(struct.unpack(e + 'H', body[:2])[0])
        elif btype == 6:
            iid, th, tl, cap, orig = struct.unpack(e + 'IIIII', body[:20])
            yield ifaces[iid], (th << 32) | tl, body[20:20 + cap], orig
        elif btype == 3:
            orig = struct.unpack(e + 'I', body[:4])[0]
            yield ifaces[0], 0, body[4:], orig
