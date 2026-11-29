"""Render a raw 16-bit little-endian scan stream as an 8-bit PNG (pure Python, no numpy).

usage: render_raw.py raw out.png width_px line_bytes mode step [first_line] [line_step]
mode: rgbi (pixel-interleaved RGB), planar (R, G, B line segments), pgray<k> / gray<k> (one channel)
"""
import sys,struct,zlib,array
raw,out,W,LB,mode,step=sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]),sys.argv[5],int(sys.argv[6])
first=int(sys.argv[7]) if len(sys.argv)>7 else 0
lstep=int(sys.argv[8]) if len(sys.argv)>8 else step
d=open(raw,'rb').read()
nl=len(d)//LB
rows=[]
for ln in range(first,nl,lstep):
    a=array.array('H'); a.frombytes(d[ln*LB:(ln+1)*LB])
    row=bytearray()
    for x in range(0,W,step):
        if mode=='rgbi': px=(a[3*x],a[3*x+1],a[3*x+2])
        elif mode=='planar': px=(a[x],a[W+x],a[2*W+x])
        elif mode.startswith('gray'):
            k=int(mode[-1]); px=(a[k*W+x],)*3
        elif mode.startswith('pgray'):
            k=int(mode[-1]); px=(a[3*x+k],)*3
        row+=bytes(v>>8 for v in px)
    rows.append(bytes(row))
w=len(rows[0])//3
def chunk(t,b): return struct.pack('>I',len(b))+t+b+struct.pack('>I',zlib.crc32(t+b)&0xffffffff)
png=b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',w,len(rows),8,2,0,0,0))+chunk(b'IDAT',zlib.compress(b''.join(b'\0'+r for r in rows),6))+chunk(b'IEND',b'')
open(out,'wb').write(png); print(out,w,len(rows))
