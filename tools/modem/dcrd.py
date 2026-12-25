import sys,re
# data calls: ids, errors and which addresses are set; the addresses themselves are not shown
for l in sys.stdin:
    if l.startswith('try'): print(l.strip()); continue
    m=re.match(r'\s*([\d.]+) < (\d+) cfg \w+, (\d+): ?(.*)',l)
    if not m or m[2]!='245': continue
    b=bytes.fromhex(m[4].replace(' ','').replace('...','')); i=int.from_bytes(b[2:4],'little')
    if i in (0x906,0x74b,0x70e,0x70f) or b[0]==0: continue
    print('  ',m[1],'kind',b[0],'%x'%i,len(b),'err %d'%int.from_bytes(b[10:12],'little') if b[0]==1 else '', b[12:17].hex() if i>>8==6 else '')
    if i in (0x604,0x602) and len(b)>40:
        o=9 if i==0x604 else 13
        print('     count %d, first: status %d cid %d active %d type %d'%(b[o-1],int.from_bytes(b[o:o+2],'little',signed=True),b[o+2],b[o+3],b[o+4]))
    if i==0x600 and len(b)>0x80:
        print('     status %d cid %d active %d type %d'%(int.from_bytes(b[12:14],'little',signed=True),b[14],b[15],b[16]),
              ' '.join('%x:%s%s'%(o,'4' if any(b[o:o+4]) else '-','6' if any(b[o+4:o+20]) else '-') for o in range(0x11,min(len(b)-20,0xf5),20)))
