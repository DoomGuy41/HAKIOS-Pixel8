#!/usr/bin/env python3
# data calls for `mdm`: dc.py CID APN TYPE IPTYPE PCSCF [MASK] [OFFSET=VALUE...] prints the 245=600:... argument
# TYPE 0 internet, 1 ims; IPTYPE 1 v4, 2 v6, 3 both; PCSCF 0 none, 1 v4, 2 v6, 3 both; MASK Android's APN types (0x11 internet, 0x40 ims)
import struct,sys
def call(cid,apn,typ,ip,pc,mask,**k):
    m=bytearray(983); a=apn.encode()
    m[0xc]=cid; m[0xd]=14; m[0xf]=typ; m[0x10:0x10+len(a)]=a; m[0xda]=ip; m[0xdb]=pc
    m[0xf1:0xf5]=struct.pack('<I',mask); m[0xf5]=2          # the message's version: 1 = 638 bytes, 2 = 983
    m[0xf6:0xfa]=b'\xff'*4; m[0xfc:0x100]=b'\xff'*4; m[0x101:0x105]=b'\xff'*4; m[0x105]=1   # no slice; the match-all rule is allowed
    for o,v in k.items(): m[int(o,16)]=v
    return '245=600:'+m[12:].hex()
if __name__=='__main__':
    a=sys.argv[1:]; kv=dict((x.split('=')[0],int(x.split('=')[1],0)) for x in a if '=' in x); a=[x for x in a if '=' not in x]
    print(call(int(a[0]),a[1],int(a[2]),int(a[3]),int(a[4]),int(a[5],0) if len(a)>5 else (0x40 if a[1]=='ims' else 0x11),**kv))
