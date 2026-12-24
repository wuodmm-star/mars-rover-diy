"""用官方 roboclaw.py 原文件连接三块虚拟驱动板和虚拟电机。用法：python 测试.py roboclaw.py所在目录"""
import ctypes as C,sys,types,subprocess,os
subprocess.check_call(['gcc','-O2','-Wall','-shared','-static-libgcc','-o','core.dll','core.c'])
L=C.CDLL(os.path.abspath('core.dll'))
class M(C.Structure): _fields_=[('enc',C.c_int32),('hist',C.c_int32*32),('hi',C.c_int),('speed',C.c_int32),('mode',C.c_int),('target',C.c_int32),('accel',C.c_int32),('cur',C.c_float),('integ',C.c_float),('p',C.c_float),('i',C.c_float),('d',C.c_float),('qpps',C.c_uint32),('out',C.c_int),('cur_ma',C.c_int),('heat',C.c_float),('limit_ma',C.c_int),('fault',C.c_int)]
class K(C.Structure): _fields_=[('addr',C.c_uint8),('buf',C.c_uint8*48),('n',C.c_int),('last',C.c_uint32),('am',C.c_uint32),('now',C.c_uint32),('alive',C.c_int),('m',M*2),('vbat_mv',C.c_int),('temp_dc',C.c_int),('estop',C.c_int),('tx',C.c_uint8*80),('txn',C.c_int)]
assert C.sizeof(K)==L.core_size()
B=[K() for _ in range(3)]
for i,b in enumerate(B): L.core_init(C.byref(b),128+i)
t=0;w=[[0.,0.] for _ in B];ph=[[0.,0.] for _ in B];load=[[0.,0.] for _ in B]
def run(ms):
    """电机：12V 空载 58 转/分，堵转 10 A / 75 kg·cm，减速比 139，每转 28 脉冲；时间常数 60 ms"""
    global t
    for _ in range(ms):
        t+=1
        for i,b in enumerate(B):
            for k in(0,1):
                m=b.m[k];v=L.core_pwm(C.byref(b),k,32767)/32767*b.vbat_mv/1000
                I=(v-w[i][k]/3762*12)/1.2;lim=m.limit_ma/1000;I=max(-lim,min(lim,I))
                s=1 if w[i][k]>0 else -1 if w[i][k]<0 else (1 if I>0 else -1)
                f=load[i][k]*10/75*s+.15*s
                if w[i][k]==0 and abs(I)<=abs(f): dv=0
                else: dv=(I-f)*376/60
                n=w[i][k]+dv
                w[i][k]=0. if w[i][k]*n<0 else n
                ph[i][k]+=w[i][k]/1000;d=int(ph[i][k]);ph[i][k]-=d;m.enc+=d;m.cur_ma=int(abs(I)*1000)
            L.core_tick(C.byref(b),t)
class Ser:
    corrupt=False
    def __init__(s,*a,**k): s.r=bytearray()
    def open(s): pass
    def flushInput(s): s.r.clear()
    def write(s,d):
        for x in bytes(d):
            if Ser.corrupt: x^=1;Ser.corrupt=False
            rep=0
            for b in B:
                b.txn=0;L.core_rx(C.byref(b),x,t)
                if b.txn: rep+=1;s.r+=bytes(b.tx[:b.txn])
            assert rep<2,'两块板同时说话'
    def read(s,n=1):
        if not s.r: run(10)
        o=bytes(s.r[:n]);del s.r[:n];return o
f=types.ModuleType('serial');f.Serial=Ser;sys.modules['serial']=f
sys.path.insert(0,sys.argv[1]);from roboclaw import Roboclaw
r=Roboclaw('x',115200);r.Open();ok=0
def chk(n,c,x=''):
    global ok;print('通过' if c else '失败',n,x);ok+=not c
for a in(128,129,130): chk(f'版本 {a}',r.ReadVersion(a)==(1,'Rover drive v0.1\n'))
chk('没有的地址不回话',r.ReadVersion(131)==(0,0))
chk('电压',r.ReadMainBatteryVoltage(128)==(1,148));chk('错误码为 0',r.ReadError(128)==(1,0))
chk('温度/电流/位置参数',r.ReadTemp(129)[0]==1 and r.ReadCurrents(129)==(1,0,0) and r.ReadM1PositionPID(129)[0]==1)
chk('存取参数应答',r.WriteNVM(128) and r.ReadNVM(128))
for a in(128,129,130):
    r.SetM1VelocityPID(a,2,10,0,3760);r.SetM2VelocityPID(a,2,10,0,3760)
q=r.ReadM1VelocityPID(128);chk('速度参数读回',q[1:5]==[2.,10.,0.,3760] ,q)
r.SpeedAccelM1(128,5000,2000);r.SpeedAccelM2(129,5000,-1500)
def go(ms,*a):
    for _ in range(ms//100): run(100);[r.ReadEncM1(x) for x in a]
go(2000,128,129)
v=r.ReadSpeedM1(128);u=r.ReadSpeedM2(129);chk('空载速度',abs(v[1]-2000)<100 and abs(u[1]+1500)<100,(v,u))
chk('没下令的不动',B[2].m[0].enc==0 and B[0].m[1].enc==0);chk('倒转计数为负',r.ReadEncM2(129)[1]<-1000)
load[0][0]=21.5;go(2000,128);v=r.ReadSpeedM1(128);chk('爬 30 度坡的负载下速度',abs(v[1]-2000)<150,(v,'电流 mA',B[0].m[0].cur_ma))
load[0][0]=200;go(1000,128);a=B[0].m[0].limit_ma;go(59000,128);chk('卡死后自动降电流',B[0].m[0].limit_ma==1500,(a,'->',B[0].m[0].limit_ma))
load[0][0]=0
e=B[1].m[0].enc;Ser.corrupt=True;r._trystimeout=1;x=r.DutyM1(129,20000);r._trystimeout=3
chk('坏包不执行',not x and B[1].m[0].mode==0);run(20)
chk('坏包后恢复',r.DutyM1(129,20000));go(500,129);chk('占空比方式能转',B[1].m[0].speed>1000,B[1].m[0].speed)
run(1500);chk('断线 1 秒后停车',B[1].m[0].out==0 and abs(w[1][0])<1)
r.DutyAccelM1(129,30000,20000);run(300);B[1].estop=1;run(5);chk('急停',B[1].m[0].out==0 and r.ReadError(129)==(1,1))
B[1].estop=0;run(100);chk('松开急停不会自己走',B[1].m[0].out==0)
r.ResetEncoders(128);chk('计数清零',abs(B[0].m[0].enc)<50 and abs(B[0].m[0].speed)<4500)
print('失败',ok);sys.exit(ok>0)
