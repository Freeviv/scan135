"""Fold repeated line blocks (polling loops) of a decode_usbpcap.py log.

usage: python3 -I collapse_loops.py <decoded.log> <max-line-width> > collapsed.log
"""
import sys,re
L=[l.rstrip('\n') for l in open(sys.argv[1]) if 'ack-poll' not in l and 'repeated' not in l]
key=[re.sub(r'sha1=\w+ head=\w+( file=\S+)?','',l[11:]) for l in L]
out=[];i=0;n=len(L)
while i<n:
    best=None
    for p in range(1,13):
        if i+2*p>n: break
        r=1
        while i+(r+1)*p<=n and key[i+r*p:i+(r+1)*p]==key[i:i+p]: r+=1
        if r>=3 and (best is None or r*p>best[0]*best[1]): best=(r,p)
    if best:
        r,p=best
        out.append(f'{L[i][:10]} [loop x{r} of {p} lines, until {L[i+r*p-1][:10].strip()}]')
        out += ['            | '+l[11:][:200] for l in L[i:i+p]]
        i+=r*p
    else:
        out.append(L[i][:int(sys.argv[2])]); i+=1
print('\n'.join(out))
