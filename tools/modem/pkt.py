#!/usr/bin/env python3
# packets of a data call for `mdm`: pkt.py make CAPTURE CID [NAME]: a DNS question for NAME (IPv4 to the call's own DNS server) and an echo request;
# pkt.py read < CAPTURE: the packets that came (addresses not shown)
import re,struct,sys
def frames(f):
    for l in f:
        m=re.match(r'\s*([\d.]+) < (\d+) cfg (\w+), (\d+): ?(.*)',l)
        if m: yield float(m[1]),int(m[2]),m[3],bytes.fromhex(m[5].replace(' ','').replace('...',''))
def ck(b):
    b+=b'\0'*(len(b)&1); s=sum(struct.unpack('>%dH'%(len(b)//2),b)); s=(s>>16)+(s&0xffff); return ~(s+(s>>16))&0xffff
def ip4(src,dst,proto,p):
    h=struct.pack('>BBHHHBBH4s4s',0x45,0,20+len(p),1,0x4000,64,proto,0,src,dst); return h[:10]+struct.pack('>H',ck(h))+h[12:]+p
def ip6(src,dst,proto,p,at):
    ps=src+dst+struct.pack('>IHBB',len(p),0,0,proto); c=ck(ps+p); p=p[:at]+struct.pack('>H',c)+p[at+2:]
    return struct.pack('>IHBB',0x60000000,len(p),proto,255)+src+dst+p
def make(cap,cid,name='example.com'):
    b=[b for t,c,g,b in frames(open(cap)) if c==245 and b[0]==1 and b[2:4]==b'\0\6' and len(b)>0x90 and b[14]==cid and b[12:14]==b'\0\0'][-1]
    a,d,a6,d6=b[0x11:0x15],b[0x26:0x2a],b[0x15:0x25],b[0x2a:0x3a]
    q=struct.pack('>HHHHHH',0x4849,0x100,1,0,0,0)+b''.join(bytes([len(x)])+x.encode() for x in name.split('.'))+b'\0\0\1\0\1'
    u=struct.pack('>HHHH',40000,53,8+len(q),0)+q; e=struct.pack('>BBHHH',8,0,0,7,1)+b'hakios-modem-ping'; e=e[:2]+struct.pack('>H',ck(e))+e[4:]
    o=[ip4(a,d,17,u),ip4(a,d,1,e)] if any(a) else []
    if any(a6):
        ll=b'\xfe\x80'+bytes(6)+a6[8:]; print('IPv6 address:','link-local' if a6[:2]==b'\xfe\x80' else 'global' if a6[0]>>5==1 else 'other',file=sys.stderr)
        o+=[ip6(ll,bytes.fromhex('ff02'+'00'*13+'02'),58,b'\x85'+bytes(7),2)]                           # router solicitation
        if a6[0]>>5==1: o+=[ip6(a6,d6,17,u,6),ip6(a6,d6,58,b'\x80\0\0\0'+b'\0\7\0\1hakios-modem-ping',2)]
    print(*['%d:%s'%(180+cid,x.hex()) for x in o])
def read():
    for t,c,g,b in frames(sys.stdin):
        if not 181<=c<=210: continue
        if b[0]>>4==4:
            n=(b[0]&15)*4; p=b[n:]; w={1:'ICMP type %d'%p[0],6:'TCP',17:'UDP'}.get(b[9],'protocol %d'%b[9])
            if b[9]==17 and p[:2]==b'\0\x35': w='DNS answer: %d records, code %d'%(struct.unpack('>H',p[14:16])[0],p[11]&15)
        elif b[6]==17 and b[40:42]==b'\0\x35': w='IPv6 DNS answer: %d records, code %d'%(struct.unpack('>H',b[54:56])[0],b[51]&15)
        else: w='IPv6 next %d'%b[6]+({129:' echo reply',134:' router advertisement'}.get(b[40],' type %d'%b[40]) if b[6]==58 else '')
        print('%6.2f channel %d queue %s: %d bytes, %s'%(t,c,g,len(b),w))
a=sys.argv
make(a[2],int(a[3]),*a[4:]) if a[1]=='make' else read()
