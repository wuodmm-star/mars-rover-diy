"""大车各处受力（手算公式）。力取模拟里最狠的：竖直 2100、正面 1350、侧向 900 牛。单位 N mm MPa"""
import numpy as np,math,importlib.util,os
H=os.path.dirname(os.path.abspath(__file__));s=importlib.util.spec_from_file_location('b',os.path.join(H,'大车.py'));b=importlib.util.module_from_spec(s);s.loader.exec_module(b)
def sec(a,op,t,ri,core,w,n=900):
    x=(np.arange(n)+.5)/n*a-a/2;X,Y=np.meshgrid(x,x);p,q=abs(X),abs(Y);h=a/2
    S=((p>h-t)&(q>op/2))|((q>h-t)&(p>op/2))|(abs(p-q)/2**.5<w/2)|(np.maximum(p,q)<core/2);S&=~(np.hypot(X,Y)<ri);da=(a/n)**2
    return S.sum()*da,(Y**2*S).sum()*da/h,S.sum()*da*2.7e-3
S40=sec(45,10,2.2,4,14,2.2);S30=sec(30,8.2,2,3.4,11,2);print('4545 面积 %.0f 抗弯 %.0f 每米 %.2f 公斤'%S40,'| 3030 面积 %.0f 抗弯 %.0f 每米 %.2f'%S30)
W=S40[1];I40=W*22.5;W8=2*(I40+S40[0]*22.5**2)/45;V8=2*W;print('4590 竖向抗弯 %.0f 横向 %.0f 每米 %.2f'%(W8,V8,2*S40[2]));YW,YS,YR,R=b.YW,b.YS,b.YR,b.R
def hole(cells,n=450):
    """4590 真实截面（两格 45+中间空腔）被过线孔切掉以后还剩多少抗弯。cells=[(y0,y1,z0,z1)] 切掉的方块"""
    a=45;x=(np.arange(n)+.5)/n*a-a/2;X,Y=np.meshgrid(x,x);p,q=abs(X),abs(Y);h=a/2
    S=((p>h-2.2)&(q>5))|((q>h-2.2)&(p>5))|(abs(p-q)/2**.5<1.1)|(np.maximum(p,q)<7);S&=~(np.hypot(X,Y)<4);S=S.astype(float);da=(a/n)**2
    Y_=np.concatenate([X,X]);Z_=np.concatenate([Y-22.5,Y+22.5]);S=np.concatenate([S,S])
    for y0,y1,z0,z1 in cells: S[(Y_>y0)&(Y_<y1)&(Z_>z0)&(Z_<z1)]=0
    A_=S.sum()*da;yc=(Y_*S).sum()*da/A_;zc=(Z_*S).sum()*da/A_;Iy=((Z_-zc)**2*S).sum()*da;Iz=((Y_-yc)**2*S).sum()*da
    return Iy/max(45-zc,45+zc),Iz/max(22.5-yc,22.5+yc)
HF=hole([(-2,14,-46,-12)]);HB=hole([(-1,15,-46,-12)]);HT_=hole([(2.5,17.5,12,46)]);HS=hole([(-23,-14,-10,10)])
print('过线孔处还剩的抗弯（竖向,横向） 前梁下面 %.0f %.0f | 后梁下面 %.0f %.0f | 后梁上面 %.0f %.0f | 侧面 20 孔 %.0f %.0f'%(*HF,*HB,*HT_,*HS))
import json
J=json.load(open(os.path.join(H,'结果.json'),encoding='utf8'));FX,FY,FZ=[max(q['F_peak'][i] for q in J if 'F_peak' in q) for i in range(3)];print('模拟最大力 前后 %.0f 侧向 %.0f 竖直 %.0f'%(FX,FY,FZ))
def show(F,n):
    Fx,Fy,Fz=map(float,F);G_=np.array([Fx,Fy,Fz]);z0=0 if not Fx else 100;print('\n'+n);H2=math.hypot
    A=lambda n_,v,l,u:print(f'  {n_:　<16}{v:7.0f}  能扛 {l}  用了 {v/u*100:.0f}%')
    M=lambda p,x=b.XF:np.cross(np.array([x,YW,z0])-np.array(p,float),G_)
    b8=lambda mv,mh:abs(mv)/W8+abs(mh)/V8
    m=M((b.XF,YW-b.W/2-b.PROUD,R));A('轮毂电机伸出轴 25',H2(m[0],m[2])/(math.pi*25**3/32*.85),300,300)
    m=M((b.XF,YS,b.PZ+b.ZL));B_=H2(m[0],m[1])/(b.ZU-b.ZL);A('转向轴 30（40Cr 调质）',H2(m[0],m[1])/(math.pi*30**3/32),550,550);A('转向轴承 UCPA206 牛',B_+H2(Fx,Fy),11300,11300)
    A('  加上竖直力（0.6 径向+0.5 轴向）',max(B_+H2(Fx,Fy),.6*(B_+H2(Fx,Fy))+.5*abs(Fz)),11300,11300)
    # 腿：40x40x5 冷拔无缝方管 Q355。上面套住转向轴，下面穿轮轴
    TW,TT=b.TW,b.TT;I0=(TW**4-(TW-2*TT)**4)/12;Aq=TW**2-(TW-2*TT)**2;W0=I0/(TW/2);Wh=(I0-2*(25.2*TT*(TW/2-TT/2)**2+25.2*TT**3/12))/(TW/2);Wv=(I0-2*TT*25.2**3/12)/(TW/2)
    m=M((b.XF,YS,b.PZ+b.SB));A('方管腿（轴的下端处）',(abs(m[0])+abs(m[1]))/W0+abs(Fz)/Aq,355,355)
    A('方管腿上口管壁（局部弯）',1.5*max(H2(m_[0],m_[1])/(1.0*(b.LT-b.SB)*(TW-2*TT)) for m_ in[M((b.XF,YS,b.PZ+b.LT))])*(TW-2*TT)/4*6/(TT**2)/2,355,355)
    m=M((b.XF,YS,R));A('方管腿（轮轴孔处）',abs(m[0])/Wh+abs(m[1])/Wv+abs(Fz)/(Aq-2*25.2*TT),355,355)
    A('  轮轴孔壁',(H2(m[0],m[2])/(TW-TT)+H2(Fx,Fz)/2)/(25*TT),530,530);A('  键槽侧面（电机最大 96 牛米）',96000/(12.5+1.65)/(2*TT*3.3),530,530)
    m=M((b.XF,YS,0));A('横穿的 M10 受剪 每面 牛',abs(m[2])/30,27800,27800)
    # 转向板：16 厚平板，最弱在上面那排 M14 孔
    z_=b.PZ+b.ZU;P_=b.HEAD;xs=[]
    for p,q in zip(P_,P_[1:]+P_[:1]):
        if (p[1]>b.ZU)!=(q[1]>b.ZU): xs.append(p[0]+(q[0]-p[0])*(b.ZU-p[1])/(q[1]-p[1]))
    w_=max(xs)-min(xs)-30;m=M((b.XF,YR+22.5+b.HT/2,z_));A('转向板 6061 铝16（孔处）',abs(m[0])/(w_*b.HT**2/6)+abs(m[1])/(b.HT*w_**2/6),240,240)
    for n_,H_,pt in(('斜梁下面的进线孔（按全部力矩，偏狠）',HF,(548,YR,b.PZ-20)),('斜梁侧面 20 的出线孔',HS,(b.BX+80,YR,b.BZ-10))):
        m=M(pt);u=np.array([b.R2,0,b.R2]);m=m-(m@u)*u;A(n_,abs(m[1])/H_[0]+H2(m[0],m[2])/H_[1],170,170)
    for n_,H_,x_ in(('后梁下面的进线孔（同上）',HB,-597),('后梁上面的进线孔（同上）',HT_,-517),('后梁侧面 20 的出线孔',HS,b.WRX)):
        m=np.cross(np.array([b.XR,YW,z0])-np.array([x_,YR,b.PZ]),G_);A(n_,abs(m[1])/H_[0]+abs(m[2])/H_[1],170,170)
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
    # 外侧转向板有牙，螺丝从梁里侧穿进来；梁内塞钢套。前 3 颗、后 4 颗 M10
    for n_,H_,x_ in(('斜梁',b.FBH,b.XF),('后梁',b.RBH,b.XR)):
        s_=1 if x_>0 else -1;pt=[(x_+s_*x,b.PZ+z) for x,z in H_];c=np.mean(pt,0);n__=len(pt);r=[H2(a-c[0],q-c[1]) for a,q in pt];F_=np.array([Fx,Fy,Fz]);m=np.cross(np.array([x_,YW,z0])-np.array([c[0],YR,c[1]]),F_);v=abs(m[1])*max(r)/sum(q*q for q in r)+H2(Fx,Fz)/n__
        A(n_+'和转向板 M10 每颗 牛',v,27000,27000);A('  铝型材孔壁（20 钢套）',v/(20*4.4),240,240);A('  转向板牙孔壁',v/(9*b.HT),240,240)
        w_=max(x for x,_ in H_)-min(x for x,_ in H_);TT=[max(abs(m[0])*(45-s2*z)/sum((45-s2*q)**2 for _,q in H_) for s2 in(1,-1))+abs(m[2])/w_ for _,z in H_]
        A(n_+' M10 每颗 牛（拉）',max(TT),35000,35000);A('  转向板里的牙（剪）',max(TT)/(math.pi*10*b.HT*.75),140,140)
    m=M((b.XF,YS,b.PZ+b.ZL));f=(H2(m[0],m[1])/(b.ZU-b.ZL)+H2(Fx,Fy));A('轴承 M14 每颗 牛（拉）',f*max(.5,42.9/66),60000,60000)
DTMAX=max(q.get('diffT',0) for q in J)
print(f'\n差动平衡杆（最大扭矩 {DTMAX:.1f} Nm，双 UCFL205 跨距 90mm，悬臂 60mm）')
F_rod=DTMAX*1000/b.LY;M_diff=F_rod*(b.EYE-b.Z1);F_b205=M_diff/90+F_rod
print(f'  单侧鱼眼拉杆拉力　　　　 {F_rod:7.0f}  能扛 18000(SI10)  用了 {F_rod/18000*100:.0f}%')
print(f'  双 UCFL205 轴承径向 牛   {F_b205:7.0f}  能扛 7850  用了 {F_b205/7850*100:.0f}%')
print(f'  平衡杆 3030（要 T6）       {F_rod*b.LY/S30[1]:7.0f}  能扛 170  用了 {F_rod*b.LY/S30[1]/170*100:.0f}%')
print(f'  法兰座 M6 每颗 牛（拉）  {2*F_rod*(b.EYE-b.DZ+15)/15/2:7.0f}  能扛 约 5000  用了 {2*F_rod*(b.EYE-b.DZ+15)/15/2/5000*100:.0f}%')
for F,n in(((0,0,FZ),'最狠一下'),((FX,0,300),'正面撞'),((0,FY,300),'侧面蹭'),((FX*.7,FY*.7,FZ*.7),'三向组合(0.7峰值)')): show(F,n)
