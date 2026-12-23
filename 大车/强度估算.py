"""大车各处受力（手算公式）。力取模拟里最狠的：竖直 2100、正面 1350、侧向 900 牛。单位 N mm MPa"""
import numpy as np,math,importlib.util,os
H=os.path.dirname(os.path.abspath(__file__));s=importlib.util.spec_from_file_location('b',os.path.join(H,'大车.py'));b=importlib.util.module_from_spec(s);s.loader.exec_module(b)
def sec(a,op,t,ri,core,w,n=900):
    x=(np.arange(n)+.5)/n*a-a/2;X,Y=np.meshgrid(x,x);p,q=abs(X),abs(Y);h=a/2
    S=((p>h-t)&(q>op/2))|((q>h-t)&(p>op/2))|(abs(p-q)/2**.5<w/2)|(np.maximum(p,q)<core/2);S&=~(np.hypot(X,Y)<ri);da=(a/n)**2
    return S.sum()*da,(Y**2*S).sum()*da/h,S.sum()*da*2.7e-3
S40=sec(45,10,2.2,4,14,2.2);S30=sec(30,8.2,2,3.4,11,2);print('4545 面积 %.0f 抗弯 %.0f 每米 %.2f 公斤'%S40,'| 3030 面积 %.0f 抗弯 %.0f 每米 %.2f'%S30)
W=S40[1];I40=W*22.5;W8=2*(I40+S40[0]*22.5**2)/45;V8=2*W;print('4590 竖向抗弯 %.0f 横向 %.0f 每米 %.2f'%(W8,V8,2*S40[2]));YW,YS,YR,R=b.YW,b.YS,b.YR,b.R
import json
J=json.load(open(os.path.join(H,'结果.json'),encoding='utf8'));FX,FY,FZ=[max(q['F_peak'][i] for q in J if 'F_peak' in q) for i in range(3)];print('模拟最大力 前后 %.0f 侧向 %.0f 竖直 %.0f'%(FX,FY,FZ))
def show(F,n):
    Fx,Fy,Fz=map(float,F);G_=np.array([Fx,Fy,Fz]);z0=0 if not Fx else 100;print('\n'+n);H2=math.hypot
    A=lambda n_,v,l,u:print(f'  {n_:　<16}{v:7.0f}  能扛 {l}  用了 {v/u*100:.0f}%')
    M=lambda p,x=b.XF:np.cross(np.array([x,YW,z0])-np.array(p,float),G_)
    b8=lambda mv,mh:abs(mv)/W8+abs(mh)/V8
    m=M((b.XF,YW-b.W/2,R));A('轮毂电机伸出轴 25',H2(m[0],m[2])/(math.pi*25**3/32*.85),300,300)
    m=M((b.XF,YS,b.PZ+b.SKP[2][1]));A('腿 4545',(abs(m[0])+abs(m[1]))/W,170,170)
    m=M((b.XF,YS,b.PZ+b.ZL));B_=H2(m[0],m[1])/(b.ZU-b.ZL);A('转向轴 30（40Cr 调质）',H2(m[0],m[1])/(math.pi*30**3/32),550,550);A('转向轴承 UCPA206 牛',B_+H2(Fx,Fy),11300,11300)
    m=M((b.XF,YS,b.PZ-294));A('轴座 SK30 每个 牛',H2(m[0],m[1])/80+H2(Fx,Fy)/2,'约 15000',15000)
    # U 形板：完整背面（已取消中间掏空舌头！）+ 两边直折边
    rc=[(b.UM,b.UX1,22.5,b.UY),(b.UM,b.UM+b.UT,b.UY,b.FO),(b.UX1-b.UT,b.UX1,b.UY,b.FO)];ar=[(q[1]-q[0])*(q[3]-q[2]) for q in rc];cx=sum(a*(q[0]+q[1])/2 for a,q in zip(ar,rc))/sum(ar);cy_=sum(a*(q[2]+q[3])/2 for a,q in zip(ar,rc))/sum(ar)
    Ix=sum(a*((q[3]-q[2])**2/12+((q[2]+q[3])/2-cy_)**2) for a,q in zip(ar,rc));Iy=sum(a*((q[1]-q[0])**2/12+((q[0]+q[1])/2-cx)**2) for a,q in zip(ar,rc))
    m=M((b.XF+cx,b.YR+cy_,b.PZ-60));A('U 形板 5052 铝8（无掏空）',abs(m[0])/Ix*max(cy_-22.5,b.FO-cy_)+abs(m[1])/Iy*max(cx-b.UM,b.UX1-cx),190,190)
    A('51206 推力球轴承 轴向 牛',abs(Fz),54000,54000)
    J=(b.BX,YR,b.BZ);m=M((b.BX+40,YR,b.BZ-40));u=np.array([b.R2,0,b.R2]);T=m@u;m=m-T*u;A('斜梁 4590',b8(m[1],H2(m[0],m[2])),170,170)
    m=M(J);B_=H2(m[0],m[2])/(2*(b.G+8+20))+H2(Fx,Fz)/2;A('关节轴承 UCFL206 牛',B_,11300,11300);A('主摇臂板 铝8（关节处）',B_*110/(8*90**2/6),240,240);A('关节座侧板 钢5',(H2(m[0],m[2])/50+H2(Fx,Fz)/2)*50/(5*84**2/6),235,235)
    fr=np.array([b.XR,YW,z0]);m=np.cross(fr-np.array([b.PX-90,YR,b.PZ]),G_);A('后梁 4590',b8(m[1],m[2]),170,170)
    m=np.cross(fr-np.array([b.PX,YR,b.PZ]),G_);A('主转轴轴承 UCFL208 牛',H2(m[0],m[2])/(2*(b.G+8+25))+H2(Fx,Fz)/2,17800,17800)
    m=np.cross(fr-np.array([b.PX,b.BW+3,b.PZ]),G_);A('主转轴 40 空心',H2(m[0],m[2])/(math.pi*(40**4-24**4)/32/40),350,350)
    # 车身座 SK40：侧倾的力矩变成左右两个轴座一上一下、一前一后；往下拉时靠两颗 M8 和槽里的螺母
    q_=2*(b.BW-15);v_=abs(m[0])/q_+abs(Fz)/2;f_=abs(m[2])/q_+abs(Fx)/2;A('SK40 每颗 M8 往下拉 牛',v_/2,5000,5000);A('SK40 上面的 3030 梁',v_*2*b.SKB/4/S30[1],170,170);A('SK40 前后推两边立柱 牛',f_,9000,9000)
    # 每处只有两颗斜对角的 M10 + 外径 16 钢衬套（真实双层外墙承压厚 4.4mm，不再虚算 14mm）
    def two(n_,p,q,x=b.XF):
        c=(np.array(p)+np.array(q))/2;m=np.cross(np.array([x,YW,z0])-np.array([c[0],YR,c[1]]),G_);d=H2(p[0]-q[0],p[1]-q[1]);v=(abs(m[1])/d+H2(Fx,Fz)/2)/(1 if 'U 形' in n_ else 2);A(n_+' 牛/面',v,27000,27000);A('  铝型材孔壁（20 钢套）',v*(1 if 'U 形' in n_ else 2)/(20*4.4),240,240)
    two('后梁和主摇臂 M10×2',(b.PX-190,b.PZ+22.5),(b.PX-90,b.PZ-22.5),b.XR)
    # 夹持式（外侧 U 形板 + 内侧背板 + 梁内 16mm 钢衬套），前后梁均为 3 颗 M10
    for n_,H_,x_ in(('斜梁',b.FBH,b.XF),('后梁',b.RBH,b.XR)):
        s_=1 if x_>0 else -1;pt=[(x_+s_*x,b.PZ+z) for x,z in H_];c=np.mean(pt,0);n__=len(pt);r=[H2(a-c[0],q-c[1]) for a,q in pt];F_=np.array([Fx,Fy,Fz]);m=np.cross(np.array([x_,YW,z0])-np.array([c[0],YR,c[1]]),F_);v=abs(m[1])*max(r)/sum(q*q for q in r)+H2(Fx,Fz)/n__
        A(n_+'和 U 形板 M10 每颗 牛',v,27000,27000);A('  铝型材孔壁（20 钢套）',v/(20*4.4),240,240);A('  U 形板孔壁（可到 2 倍屈服）',v/(10*8),380,380)
        w_=max(x for x,_ in H_)-min(x for x,_ in H_);TT=[max(abs(m[0])*(45-s2*z)/sum((45-s2*q)**2 for _,q in H_) for s2 in(1,-1))+abs(m[2])/w_ for _,z in H_]
        # 螺丝到最近折边的距离，减掉大垫片
        gap=[max(5,min(abs(x+55) if z<20 else 99,abs(55-x),40)-b.BWR(x)) for x,z in H_]
        A(n_+' M10 每颗 牛（拉）',max(TT),35000,35000);A('  螺丝旁边的板 铝8',max(T_*a_/2/((2*a_+2*b.BWR(x))*64/6) for T_,a_,(x,_) in zip(TT,gap,H_)),190,190)
    m=M((b.XF,YS,b.PZ+b.ZL));f=(H2(m[0],m[1])/(b.ZU-b.ZL)+H2(Fx,Fy));A('轴承 M14 每颗 牛（拉）',f*max(.5,42.9/66),60000,60000)
    m=M((b.XF,YS,b.PZ-294));A('腿上长 M8 每颗 牛（拉）',H2(m[0],m[1])/80/2,'21000',21000)
DTMAX=max(q.get('diffT',0) for q in J)
print(f'\n差动平衡杆（最大扭矩 {DTMAX:.1f} Nm，双 UCFL205 跨距 90mm，悬臂 60mm）')
F_rod=DTMAX*1000/b.LY;M_diff=F_rod*(b.EYE-b.Z1);F_b205=M_diff/90+F_rod
print(f'  单侧鱼眼拉杆拉力　　　　 {F_rod:7.0f}  能扛 18000(SI10)  用了 {F_rod/18000*100:.0f}%')
print(f'  双 UCFL205 轴承径向 牛   {F_b205:7.0f}  能扛 7850  用了 {F_b205/7850*100:.0f}%')
print(f'  平衡杆 3030（要 T6）       {F_rod*b.LY/S30[1]:7.0f}  能扛 170  用了 {F_rod*b.LY/S30[1]/170*100:.0f}%')
print(f'  法兰座 M6 每颗 牛（拉）  {2*F_rod*(b.EYE-b.DZ+15)/15/2:7.0f}  能扛 约 5000  用了 {2*F_rod*(b.EYE-b.DZ+15)/15/2/5000*100:.0f}%')
for F,n in(((0,0,FZ),'最狠一下'),((FX,0,300),'正面撞'),((0,FY,300),'侧面蹭'),((FX*.7,FY*.7,FZ*.7),'三向组合(0.7峰值)')): show(F,n)
