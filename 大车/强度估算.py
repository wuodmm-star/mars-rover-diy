"""大车各处受力（手算公式）。力取模拟里最狠的：竖直 2100、正面 1350、侧向 900 牛。单位 N mm MPa"""
import numpy as np,math,importlib.util,os
H=os.path.dirname(os.path.abspath(__file__));s=importlib.util.spec_from_file_location('b',os.path.join(H,'大车.py'));b=importlib.util.module_from_spec(s);s.loader.exec_module(b)
def sec(a,op,t,ri,core,w,n=900):
    x=(np.arange(n)+.5)/n*a-a/2;X,Y=np.meshgrid(x,x);p,q=abs(X),abs(Y);h=a/2
    S=((p>h-t)&(q>op/2))|((q>h-t)&(p>op/2))|(abs(p-q)/2**.5<w/2)|(np.maximum(p,q)<core/2);S&=~(np.hypot(X,Y)<ri);da=(a/n)**2
    return S.sum()*da,(Y**2*S).sum()*da/h,S.sum()*da*2.7e-3
S40=sec(40,8.2,2,3.4,12,2);S30=sec(30,8.2,2,3.4,11,2);print('4040 面积 %.0f 抗弯 %.0f 每米 %.2f 公斤'%S40,'| 3030 面积 %.0f 抗弯 %.0f 每米 %.2f'%S30)
W=S40[1];I40=W*20;W8=2*(I40+S40[0]*400)/40;V8=2*W;print('4080 竖向抗弯 %.0f 横向 %.0f 每米 %.2f'%(W8,V8,2*S40[2]));YW,YS,YR,R=b.YW,b.YS,b.YR,b.R
def show(F,n):
    Fx,Fy,Fz=F;f=np.array([b.XF,YW,0 if not Fx else 100]);F=np.array(F,float);M=lambda p:np.cross(f-np.array(p,float),F);bend=lambda m:(abs(m[0])+abs(m[1]))/W;b8=lambda mv,mh:abs(mv)/W8+abs(mh)/V8
    print('\n'+n);A=lambda n_,v,l:print(f'  {n_:　<18}{v:6.0f}  允许 {l}')
    m=M((b.XF,345,R));A('轮毂电机伸出轴 25',math.hypot(m[0],m[2])/(math.pi*25**3/32*.85),'约 300')
    m=M((b.XF,YS,300));A('腿 4040（夹板上沿）',bend(m),'6063-T5 110，6061-T6 240')
    m=M((b.XF,YS,b.PZ+b.CZ[1]));A('转向轴 30（下轴承处）',math.hypot(m[0],m[1])/(math.pi*30**3/32),'45 钢 350')
    A('带座轴承每个（牛）',math.hypot(m[0],m[1])/94,'UCFL206 静 11300')
    f2=M((b.EX+95,YR,b.PZ));A('前短梁 4080',b8(f2[1],f2[2]),'同上')
    J=(b.BX+50*b.R2+b.JO*b.R2,YR,b.BZ+50*b.R2-b.JO*b.R2);m=M(J);u=np.array([b.R2,0,b.R2]);T=m@u;m-=T*u;A('斜梁 4080（关节旁）',b8(m[1],math.hypot(m[0],m[2])),'同上');A('  斜梁扭矩（牛米）',abs(T)/1000,'靠两侧钢板扛')
    fr=np.array([b.XR,YW,0 if not Fx else 100]);m=np.cross(fr-np.array([b.PX-200,YR,b.PZ]),F);A('后梁 4080（折角板边）',b8(m[1],m[2]),'同上')
    m=np.cross(fr-np.array([b.PX-60,YR,b.PZ]),F);A('折角板两片 5 毫米钢',abs(m[1])/(2*5*76**2/6)+abs(m[2])/(5*76*45),'Q235 235')
    m=np.cross(fr-np.array([b.PX,190,b.PZ]),F);A('主转轴管 48x4 钢',np.linalg.norm(m[[0,2]])/(math.pi*(48**4-40**4)/32/48),'235')
for F,n in(((0,0,170),'平时'),((0,0,1000),'较猛的颠簸'),((0,0,2100),'最狠一下'),((1350,0,300),'正面撞'),((0,900,300),'侧面蹭')): show(F,n)
