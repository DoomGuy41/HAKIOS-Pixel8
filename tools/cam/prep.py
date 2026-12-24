# prep.py liblyric_hwl.so: the library as one relocated flat image for base B (img.bin), and its PLT/GOT slots with names (slots.txt),
# for h.c. The offsets are those of one build of the library: tools/firmware.sh checks it.
import struct,subprocess,re,sys
L=sys.argv[1]; d=open(L,'rb').read(); B=0x4000000000; SZ=0x17a8000
img=bytearray(SZ)
for off,va,fs in ((0,0,0x3f08f4),(0x3f4000,0x3f4000,0x1115090),(0x150c000,0x150c000,0x22e710),(0x173c000,0x173c000,0x5b044)): img[va:va+fs]=d[off:off+fs]
def add(a):
    v,=struct.unpack_from('<Q',img,a); struct.pack_into('<Q',img,a,v+B)
# RELR
where=0; n=0
for i in range(0x25bc0,0x25bc0+0xa088,8):
    e,=struct.unpack_from('<Q',d,i)
    if e&1==0: add(e); where=e+8; n+=1
    else:
        for j in range(63):
            if e>>(j+1)&1: add(where+8*j); n+=1
        where+=63*8
print('relr',n)
# APS2
p=0x1f828; assert d[p:p+4]==b'APS2'; pos=p+4
def sl():
    global pos
    r=0;s=0
    while 1:
        b=d[pos]; pos+=1; r|=(b&0x7f)<<s; s+=7
        if not b&0x80: break
    if b&0x40: r-=1<<s
    return r
cnt=sl(); off=sl(); addend=0; got=0; k=0; syms=[]
while k<cnt:
    gs=sl(); fl=sl()
    gd=sl() if fl&2 else None
    gi=sl() if fl&1 else None
    if fl&8 and fl&4: addend+=sl()
    if not fl&8: addend=0
    for _ in range(gs):
        off+=gd if gd is not None else sl()
        info=gi if gi is not None else sl()
        if fl&8 and not fl&4: addend+=sl()
        t=info&0xffffffff; s=info>>32
        if t==1027: struct.pack_into('<Q',img,off,B+addend)
        else: syms.append((off,s,t,addend))
        k+=1
print('aps2',cnt,'symbolic',len(syms))
ds=subprocess.run(['readelf','--dyn-syms','-W',L],capture_output=True,text=True).stdout
S={}
for l in ds.split('\n'):
    f=l.split()
    if len(f)>=8 and f[0][:-1].isdigit(): S[int(f[0][:-1])]=(int(f[1],16),f[6],f[7].split('@')[0])
slots=[]
for off,s,t,a in syms:
    v,ndx,name=S.get(s,(0,'UND','?'))
    if ndx!='UND': struct.pack_into('<Q',img,off,B+v+a)
    else: slots.append((off,name))
for i in range(0x2fc48,0x2fc48+0x7aa0,24):
    o,inf,a=struct.unpack_from('<QQq',d,i); v,ndx,name=S.get(inf>>32,(0,'UND','?'))
    if ndx!='UND': struct.pack_into('<Q',img,o,B+v+a)
    else: slots.append((o,name))
open('img.bin','wb').write(img); open('slots.txt','w').write(''.join('%x %s\n'%x for x in slots)); print('slots',len(slots))
