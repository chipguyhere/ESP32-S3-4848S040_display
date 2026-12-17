import serial,time,sys
s=serial.Serial('/dev/cu.wchusbserial5B901694461',115200,timeout=0.2)
if sys.argv[1]=='reset':
    s.dtr=False; s.rts=True; time.sleep(0.2); s.rts=False
    cmds=sys.argv[3:]
else: cmds=sys.argv[2:]
wait=float(sys.argv[2]) if sys.argv[1]=='reset' else float(sys.argv[1])
def rd(t):
    e=time.time()+t; b=b''
    while time.time()<e: b+=s.read(4096)
    return b.decode('latin1')
print(rd(wait),end='')
for c in cmds:
    s.write((c+'\n').encode()); print('>',c); print(rd(1.5),end='')
