import serial,time,sys,subprocess,re
P=sys.argv[2] if len(sys.argv) > 2 else '/dev/cu.wchusbserial21420'; SP=sys.argv[1]
def flash(core):
    for attempt in range(3):
        r=subprocess.run(['arduino-cli','upload','-p',P,'--fqbn',f'esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,LoopCore={core},UploadSpeed=230400','--input-dir',f'{SP}/bench/build-{core}',f'{SP}/bench/Balls{core}'],capture_output=True,text=True)
        if 'Hash of data verified' in r.stdout+r.stderr: return True
        print('  upload retry',attempt,flush=True)
    return False
def rd(s,t):
    e=time.time()+t; b=b''
    while time.time()<e: b+=s.read(4096)
    return b.decode('latin1')
def stats(o): return [l.strip() for l in o.splitlines() if l.startswith('STAT')]
def bad(o): return [l.strip() for l in o.splitlines() if re.search('Guru|panic|abort|rst:0x[^1]|WDT|assert',l)]
for core in (1,0):
    print(f'=== LoopCore={core}',flush=True)
    if not flash(core): print('  FLASH FAILED'); continue
    s=serial.Serial(P,115200,timeout=0.2); s.dtr=False; s.rts=True; time.sleep(0.1); s.rts=False
    rd(s,3)
    for rot in (0,90,180,270):
        s.write(f'rot {rot}\n'.encode()); o=rd(s,8)
        t=[l.strip() for l in o.splitlines() if l.startswith('TEST')]
        o5=rd(s,6.5)
        s.write(b'n 20\n'); rd(s,2.2); o20=rd(s,8.2)
        s.write(b'still\n'); rd(s,2); s.write(b'check\n'); oc=rd(s,3); s.write(b'go\n'); s.write(b'n 5\n')
        print(f' rot {rot}',t,flush=True)
        print('   5 balls :',stats(o5)[-2:],flush=True)
        print('   20 balls:',stats(o20)[-3:],flush=True)
        print('  ',[l.strip() for l in oc.splitlines() if 'CHECK' in l],bad(o+o5+o20+oc),flush=True)
    if core==0:
        s.write(b'rot 0\n'); rd(s,8); s.write(b'n 20\n')
        print(' soak core0 20 balls 300 s',flush=True)
        o=rd(s,300); st=stats(o)
        late=sum(int(l.split()[2]) for l in st)
        print('   STAT lines',len(st),'total late',late,'bad',bad(o),flush=True)
        print('   last',st[-2:],flush=True)
    s.close()
print('DONE',flush=True)
