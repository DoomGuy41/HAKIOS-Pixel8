# reads mdm's output: names and states, without numbers of the card, the cell or the place
import sys,re
def show(l):
    m=re.match(r'\s*([\d.]+) < (24[56]) cfg \w+, (\d+): ?(.*)',l)
    if not m: return
    b=bytes.fromhex(m[4].replace(' ','').replace('...','')); 
    if len(b)<8: return
    k,i=b[0],int.from_bytes(b[2:4],'little'); t=m[1]+' '+m[2]
    if i in (0x906,0x24e,0x246,0x210,0x146,0x4601): return
    if k==1 and i==0x702: print(t,'operator',b[12:18])
    elif k==1 and i==0x700: print(t,'voice',b[12],'reject',b[13],'tech',b[14])
    elif k==1 and i==0x701: print(t,'data',b[12],'reject',b[13],b[14],'tech',b[15])
    elif i in (0x74b,0x70e,0x70c): print(t,'cells %x'%i,sorted({x.decode() for x in re.findall(rb'20[0-9]{3}[0-9#]',b)}))
    elif i==0x706: print(t,'networks',b[10:12].hex(),[x.decode('latin1') for x in re.findall(rb'20[0-9]{3}[0-9#]|[A-Za-z][A-Za-z ]{2,}',b)])
    elif k==1: print(t,'answer %x: error %d, %d bytes'%(i,int.from_bytes(b[10:12],'little'),len(b)), b[12:20].hex() if len(b)<=24 else '')
    else: print(t,'unasked %x, %d bytes'%(i,len(b)), b[8:24].hex() if len(b)<=24 else '')
for l in sys.stdin: show(l)
