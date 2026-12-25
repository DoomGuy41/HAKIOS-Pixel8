#!/usr/bin/env python3
# messages of the modem's own IMS side for `mdm`.
# volte.py pdn CAPTURE CID [FEATURES]: ADD_PDN_INFO out of the data call's answer (a capture of ALL=1 mdm); time; dial NUMBER; hang ID
# volte.py read < CAPTURE: what IMS answered (registration, calls); identities are not shown
import re,struct,sys,time
def frames(f):
    for l in f:
        m=re.match(r'\s*([\d.]+) < (\d+) cfg \w+, (\d+): ?(.*)',l)
        if m and m[2]=='245': yield float(m[1]),bytes.fromhex(m[4].replace(' ','').replace('...',''))
        elif not m and l.startswith('try') and f is sys.stdin: print(l.strip())
def pdn(cap,cid,feat):
    b=[b for t,b in frames(open(cap)) if b[0]==1 and b[2:4]==b'\0\6' and len(b)>0x90 and b[14]==cid and b[12:14]==b'\0\0'][-1]
    typ=b[0x10]; v4,v6=b[0x11:0x15],b[0x15:0x25]; dns=[(b[0x26:0x2a],b[0x2a:0x3a]),(b[0x3a:0x3e],b[0x3e:0x4e])]
    p4=[b[0x4f+4*i:0x53+4*i] for i in range(3)]; p6=[b[0x5b+16*i:0x6b+16*i] for i in range(3)]; p4=[p for p in p4 if any(p)]; p6=[p for p in p6 if any(p)]
    o=bytes([2,typ])+v4+v6+bytes([17,0,0,1,0,0])+struct.pack('<H',feat)+bytes([0,0,1])+bytes(6)
    o+=bytes([len(p4)])+b''.join(p4)+bytes([len(p6)])+b''.join(p6)+dns[0][0]+dns[0][1]+dns[1][0]+dns[1][1]
    o+=bytes(23)+bytes(4)+bytes(10)+bytes(4)+bytes(2)+bytes(4)+bytes(1)+bytes(32)+struct.pack('<H',12)+struct.pack('<HHQ',1,8,0)+bytes(488)
    return '245=d08:'+o.hex()
def dial(n):
    n=n.encode(); return '245=d00:'+(struct.pack('<HBH',1,0,len(n))+n.ljust(513,b'\0')+bytes(7)+bytes(2+2+1+1+1+140)+bytes(3)+bytes(4)).hex()
def read():
    names=dict(l.split()[:2] for l in open(__file__.rsplit('/',1)[0]+'/names.txt'))
    for t,b in frames(sys.stdin):
        i=int.from_bytes(b[2:4],'little')
        if b[0]==0 or i in (0x906,0x74b,0x70e,0x70f,0x742,0x604,0xd): continue
        h='%6.2f %s %s'%(t,'answer' if b[0]==1 else 'unasked',names.get('%x'%i,'%x'%i))
        if b[0]==1: print(h,'error',int.from_bytes(b[10:12],'little'),len(b)); continue
        d=b[8:]
        if i==0xd05:
            st,fe,mask,code,ul,rl=struct.unpack('<BBIHHH',d[:12]); print(h,'state',st,'feature',fe,'mask %x'%mask,'status',code,'reason',d[12+ul:12+ul+rl][:80])
        elif i==0xd04: print(h,'type',d[0]|d[1]<<8,'call',d[2],'state',d[3],'rest',d[4:9].hex())
        else: print(h,len(b),d[:16].hex() if i>>8==0xd else '')
a=sys.argv
if a[1]=='pdn': print(pdn(a[2],int(a[3]),int(a[4],0) if len(a)>4 else 3))
elif a[1]=='time': print('245=d0b:'+struct.pack('<BBQ',0,2,int(time.time()*1000)).hex())
elif a[1]=='dial': print(dial(a[2]))
elif a[1]=='hang': print('245=d03:%02x0100'%int(a[2]))
else: read()
