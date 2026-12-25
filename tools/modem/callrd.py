import sys,re
last=None; n=0; prev=''
names=dict(l.split() for l in open(__file__.rsplit('/',1)[0]+'/names.txt'))
def out(t,s):
    global prev
    if s!=prev: print(t,s)
    prev=s
for l in sys.stdin:
    m=re.match(r'\s*([\d.]+) < (\d+) cfg \w+, (\d+): ?(.*)',l)
    if not m: continue
    b=bytes.fromhex(m[4].replace(' ','').replace('...',''));ch=int(m[2])
    if ch!=245: out(m[1],'channel %d, %d bytes'%(ch,len(b))); continue
    i=int.from_bytes(b[2:4],'little')
    if i==0x906: continue
    if b[0]==1 and i==0:
        out(m[1],'list %d calls %s'%(b[12],b[13:75].hex() if b[12] else '')); continue
    out(m[1],('unasked ' if b[0]==2 else 'answer ')+names.get('%x'%i,'%x'%i)+' %d '%len(b)+(b[8:28].hex() if i in (1,2,8,9,0xa,0xc,0x74a,0x802) else ''))
