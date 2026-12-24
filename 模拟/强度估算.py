"""悬挂各处受力（材料力学手算公式，不是有限元）。力作用在轮子上，看每个断面。单位 N、mm、MPa。"""
import importlib.util,os,math,numpy as np
H=os.path.dirname(os.path.abspath(__file__));s=importlib.util.spec_from_file_location('v',os.path.join(H,'..','整车','整车.py'));v=importlib.util.module_from_spec(s);s.loader.exec_module(v)
TI=(20**4-17**4)/12;JT=2*18.5**2*1.5          # 20x20x1.5 方管
def tube(M,ax):                                # M 力矩向量, ax 管子方向 -> 等效应力（带 4.5 孔）
    ax=np.array(ax)/np.linalg.norm(ax);T=abs(M@ax);B=M-(M@ax)*ax;y=np.array([0,1.,0]);My=abs(B@y);Mz=np.linalg.norm(B-(B@y)*y)
    Inet=TI-2*4.5*1.5*9.25**2;return math.sqrt((My/(TI/10)+Mz/(Inet/10))**2+3*(T/JT)**2)
def report(F,name):
    print(f'\n{name}（单轮 {np.linalg.norm(F):.0f} N）');out=[]
    f=np.array([v.XF,v.YW,0.]);r=np.array([v.XR,v.YW,0.]);F=np.array(F,float)
    if F[0]: f[2]=r[2]=60
    M=lambda at,w:np.cross(w-np.array(at,float),F)
    q=lambda a:v.PX-a
    J=(v.BX+v.JO*v.R2,v.YR,v.BZ-v.JO*v.R2);u=(v.R2,0,v.R2)
    m=M((v.XF,v.YW+v.MY,v.WR+45),f);rows=[('打印的细腿（刚出电机舱，开口那段）',(lambda q:abs(q[0])/((33*41**3-23*33**3)/12/22)+abs(q[1])/((41*33**3-33*23**3)/12/16.5))(M((v.XF,v.YS,v.WR+72),f)),'PETG 顺着层约 40，按 15 用'),
     ('打印的细腿（舵机上面，开口那段）',(lambda q:abs(q[0])/((33*41**3-23.2*35**3)/12/22)+abs(q[1])/((41*33**3-35*23.2**3)/12/16.5))(M((v.XF,v.YS,v.WR+165),f)),'同上'),
     ('斜梁（关节夹座边）',tube(M((J[0]+34*v.R2,v.YR,J[2]+34*v.R2),f),u),'6061 240 / 6063 110'),
     ('后梁（折角板外端螺丝处）',tube(M((q(v.AR[-1]),v.YR,v.PZ),r),(1,0,0)),'6061 240 / 6063 110')]
    m=M((q(v.AR[0]),v.YR,v.PZ),r);hh=2*getattr(v,'EHH',10);W=2*3*(hh**3-4.5**3)/12/(hh/2);rows.append(('折角铝板（内侧螺丝处）',abs(m[1])/W+abs(m[2])/26/(3*hh)*1,'5052 约 190'))
    d=v.AR[-1]-v.AR[0];rows.append(('后梁螺丝孔边挤压',abs(M((q(sum(v.AR)/2),v.YR,v.PZ),r)[1])/d/2/(4*1.5),'6061 约 380 / 6063 约 170'))
    d=v.AF[-1]-v.AF[0];rows.append(('前短梁螺丝孔边挤压',abs(M((v.EX+sum(v.AF)/2,v.YR,v.PZ),f)[1])/d/2/(4*1.5),'6061 约 380 / 6063 约 170'))
    a=np.linalg.norm(np.cross(np.array([0,v.YW-v.YS,0]),F)) if F[2] else np.linalg.norm(F)*200;rows.append(('转向轴 12 毫米',a/(math.pi*12**3/32),'45 钢 约 350'))
    rows.append(('电机出轴 8 毫米',(85 if F[1] else 28.5)*np.linalg.norm(F)/(math.pi*8**3/32),'一般 300 以上；力臂算到新加的小轴承'))
    Mb=np.linalg.norm((lambda q:(q[0],q[1]))(M((v.XF,v.YS,v.WR+195),f)));rows.append(('转向轴承 6901 每个受力（牛）',Mb/32.8,'静止约 1450'));rows.append(('腿上压轴承的地方',Mb/32.8/(24*6),'PETG 约 40，按 15 用'))
    for n,x,l in rows: print(f'  {n:　<16}{x:7.0f}   允许：{l}')
if __name__=='__main__':
    report((0,0,50),'平时');report((0,0,250),'较猛的颠簸');report((0,0,500),'模拟里最狠的一下');report((250,0,0),'正面撞石头');report((0,130,0),'侧向刮蹭')
