#!/bin/bash
S=$(dirname "$0"); cd "$S"
arduino-cli upload -p /dev/cu.wchusbserial5B901694461 --fqbn "$(cat Rot$1/fqbn.txt)" --input-dir build-Rot$1 Rot$1 2>&1 | grep -c Hash >/dev/null
python3 - <<'PY'
import serial,time
s=serial.Serial('/dev/cu.wchusbserial5B901694461',115200,timeout=0.2)
s.dtr=False; s.rts=True; time.sleep(0.2); s.rts=False
def rd(t):
    e=time.time()+t; b=b''
    while time.time()<e: b+=s.read(4096)
    return b.decode('latin1')
def cmd(c,t): s.write((c+'\n').encode()); return rd(t)
o=rd(6.5)
for l in o.splitlines():
    if l.startswith('TEST') or 'Guru' in l or 'rst:' in l: print(' ',l.strip())
print('  5 balls :', [l for l in o.splitlines() if l.startswith('STAT')][-1:])
o=cmd('n 20',6.5); print('  20 balls:', [l for l in o.splitlines() if l.startswith('STAT')][-2:])
o=cmd('still',2.0)+cmd('check',4.0)
for l in o.splitlines():
    if 'CHECK' in l or 'fb1 vs' in l or 'Guru' in l: print(' ',l.strip())
PY
