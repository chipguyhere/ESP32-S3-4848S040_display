#!/bin/bash
S=$(dirname "$0"); cd "$S"
arduino-cli upload -p /dev/cu.wchusbserial5B901694461 --fqbn "$(cat Balls$1/fqbn.txt)" --input-dir build-$1 Balls$1 2>&1 | grep -c Hash >/dev/null
python3 - "$1" <<'PY'
import serial,time,sys
s=serial.Serial('/dev/cu.wchusbserial5B901694461',115200,timeout=0.2)
s.dtr=False; s.rts=True; time.sleep(0.2); s.rts=False
def rd(t):
    e=time.time()+t; b=b''
    while time.time()<e: b+=s.read(4096)
    return b.decode('latin1')
o=rd(4.5)
st=[l for l in o.splitlines() if 'late' in l]
print(sys.argv[1], 'startup:', st[0].split('|')[1].strip() if st else '?')
for cmd in ['n 5','n 10','n 20']:
    s.write((cmd+'\n').encode()); rd(4.2); o=rd(6.1)
    L=o.splitlines()
    fps=[l.split('|')[0].strip() for l in L if l.startswith('fps')]
    late=[l.split('|')[1].strip() for l in L if 'late' in l]
    c0=[l.strip() for l in L if 'core0:' in l][-1:]; c1=[l.strip() for l in L if 'core1:' in l][-1:]
    print(' ',cmd,'|',' / '.join(fps),'|',' / '.join(late),'|',c0,c1)
PY
