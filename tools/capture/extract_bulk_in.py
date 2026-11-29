"""Write the bulk-IN data of every bulk header (wIndex 0 or 8) of a USBPcap capture to its own file.

usage: python3 -I extract_bulk_in.py <capture.pcapng> <outdir> [min_length]
Files are named NNN_idx<wIndex>_<length>.bin; concatenate from the idx8 file on to get the final scan stream.
"""
import sys,os,struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcapng
from decode_usbpcap import parse_usbpcap
path,outdir=sys.argv[1],sys.argv[2]; os.makedirs(outdir,exist_ok=True)
minlen=int(sys.argv[3]) if len(sys.argv)>3 else 0
dev=None;pending={};cur=None;n=0;f=None
for lt,ts,d,o in pcapng.packets(path):
    p=parse_usbpcap(d)
    if p['xfer']==2 and p['resp'] and p['payload'][:2]==b'\x12\x01' and struct.unpack_from('<HH',p['payload'],8)==(0x07b3,0x1436): dev=p['dev']
    if p['dev']!=dev: continue
    if p['xfer']==2 and not p['resp'] and p['stage']==0:
        bm,br,wv,wi,wl=struct.unpack('<BBHHH',p['payload'][:8])
        if bm==0x40 and wv==0x82:
            addr,ln=struct.unpack('<II',p['payload'][8:16])
            if f: f.close(); f=None
            n+=1
            if wi in (0,8) and ln>=minlen:
                f=open(os.path.join(outdir,f'{n:03d}_idx{wi}_{ln}.bin'),'wb')
    elif p['xfer']==3 and p['ep']&0x80 and p['resp'] and f:
        f.write(p['payload'])
if f: f.close()
