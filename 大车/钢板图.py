"""大车钢板切割图：DXF（激光切用）+ 一张看尺寸的图。SAMPLE=要等样品量过才能切的板"""
import importlib.util,os,math
from PIL import Image,ImageDraw,ImageFont
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H);s=importlib.util.spec_from_file_location('b',os.path.join(H,'大车.py'));b=importlib.util.module_from_spec(s);s.loader.exec_module(b);os.makedirs('钢板切割',exist_ok=True)
o=b.YS-b.YR
KEY=[(12.6*math.cos(math.radians(a)),12.6*math.sin(math.radians(a))) for a in range(110,431,8)]      # 25 轴孔带 8 毫米键槽
KEY=[p for p in KEY if not(p[1]>0 and abs(p[0])<4.1)]+[(4.1,11.91),(4.1,15.9),(-4.1,15.9),(-4.1,11.91)]
# 名字, 厚, 片数, 外形, 圆孔(x,y,直径), 说明, 要等哪个样品
P=[('大折角板',5,4,b.elbow_out(210,b.AR2),[(x,z,9) for x,z in b.elbow_holes(210,b.AR2)]+[(0,0,89.6)],'大孔穿主转轴轴套，焊牢',''),
('前折角板',5,4,b.elbow_out(141),[(x,z,9) for x,z in b.elbow_holes(141)]+[(0,0,60)],'悬挂前面的拐角，最外一排孔和转向头共用螺栓；大孔只为减重',''),
('关节侧板',5,4,b.FORK,[(x,z,9) for x,z in b.fork_holes()]+[(0,58.5,15),(0,-58.5,15),(0,0,34)],'外面装 UCFL206 轴承；左右两个小孔装限位销',''),
('关节垫板',5,4,b.PACK,[(x,z,9) for x,z in b.fork_holes()[:4]],'垫在大折角板和关节侧板中间，螺栓一起穿',''),
('关节座侧板',5,4,b.SAD,[(x,z,9) for x,z in b.SADH]+[(0,0,42.3)],'夹住斜梁；大孔穿 42×6 钢管，焊牢',''),
('转向头轴承板',5,8,b.HEAD,[(65,o,15),(-65,o,15),(0,o,40)],'装 UCFL207 轴承；每条腿上下各一片。上面那片焊 3 个 M8×24 长螺母，拿电机座板当样板定位',''),
('转向头背板',5,4,[(-60,b.CZ[1]-6),(60,b.CZ[1]-6),(60,42),(-60,42)],[(x,z,9) for x in(-44,44) for z in(22.5,-22.5)]+[(0,-90,70)],'立着，贴在梁的里侧；和两片轴承板焊成一体',''),
('转向头垫片',5,6,b.SPC,[(0,22.5,9),(0,-22.5,9)],'垫在背板和梁中间：前腿各 1 片，后腿各 2 片',''),
('转向电机座板',5,4,b.MSEAT,[(-v,o+u,6.6) for u,v in b.M6]+[(x,y,9) for x,y in b.MPOST]+[(0,o,26)],'电机用 3 颗 M6 从下往上固定；左右翻面通用','转向电机'),
('腿顶板',8,4,b.TOPP,[(0,0,35.3)],'35 轴穿过去，上下两面都焊',''),
('腿顶侧板',6,8,[(-30,0),(30,0),(30,110),(-30,110)],[(0,22,9),(0,88,9)],'焊在腿顶板下面，夹住腿',''),
('轮轴夹板',8,12,b.AXP,[(x,z,9) for x,z in b.AXH],'25 轴孔带键槽；每个轮子两片','轮毂电机'),
('中轮支架贴梁板',6,2,b.MBP,[(b.BOF+w,z,9) for w in(22.5,-22.5) for z in(46,106)],'贴在斜梁外侧',''),
('中轮支架筋板',6,4,[(0,0),(b.YS-30.5-b.YR-28.5,0),(b.YS-30.5-b.YR-28.5,96),(0,96)],[],'焊在贴梁板和里侧轮轴夹板中间',''),
('主转轴座板',6,2,b.PLT,[(x,z,7) for x,z in b.PLH]+[(0,0,40.4)],'装在车身两侧，40 钢轴横穿过去',''),
('平衡杆立臂',10,2,b.LEV,[(0,0,89.6),(0,b.EYE-b.PZ,10.2)],'焊在主转轴轴套上',''),
('平衡杆底板',5,1,[(-65,-80),(65,-80),(65,80),(-65,80)],[(x,y,7) for x in(45,-45) for y in(68,-68)]+[(0,49.5,15),(0,-49.5,15),(0,0,30)],'装在车顶，上面放 UCFL205 轴承',''),
('平衡杆托板',5,1,[(-25,-60),(25,-60),(25,60),(-25,60)],[(0,48,7),(0,-48,7),(0,0,25.2)],'和 25 轴焊牢，平衡杆拧在上面','')]
def dxf(n,O,C,X=()):
    e=[]
    for L in [O,*X]:
        for a,c in zip(L,L[1:]+L[:1]): e+=['0','LINE','8','CUT','10',a[0],'20',a[1],'30',0,'11',c[0],'21',c[1],'31',0]
    for x,y,d in C: e+=['0','CIRCLE','8','CUT','10',x,'20',y,'30',0,'40',d/2]
    open(f'钢板切割/{n}.dxf','w').write('\n'.join(map(str,['0','SECTION','2','HEADER','9','$INSUNITS','70',4,'0','ENDSEC','0','SECTION','2','ENTITIES',*e,'0','ENDSEC','0','EOF']))+'\n')
def seg(p,a,c): d=(c[0]-a[0],c[1]-a[1]);L=d[0]**2+d[1]**2;u=max(0,min(1,((p[0]-a[0])*d[0]+(p[1]-a[1])*d[1])/L));return math.dist(p,(a[0]+u*d[0],a[1]+u*d[1]))
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',n);kg=0;num=0
area=lambda O:abs(sum(a[0]*c[1]-c[0]*a[1] for a,c in zip(O,O[1:]+O[:1])))/2
for q in os.listdir('钢板切割'):
    if q.endswith('.dxf') or q.startswith('钢板图'): os.remove('钢板切割/'+q)      # 都是本脚本生成的
def inside(p,O): return sum((a[1]>p[1])!=(c[1]>p[1]) and p[0]<(c[0]-a[0])*(p[1]-a[1])/(c[1]-a[1])+a[0] for a,c in zip(O,O[1:]+O[:1]))%2==1
def sheet(L,fn,title):
    global kg,num
    im=Image.new('RGB',(1500,6000),'white');d=ImageDraw.Draw(im);d.text((50,25),title,font=f(32),fill='black');y=100;K=1.35
    for n,t,q,O,C,tip,wait in L:
        X=[KEY] if n=='轮轴夹板' else [];H_=C+([(0,0,33)] if X else [])
        m=min([min(seg((x,z),a,c) for a,c in zip(O,O[1:]+O[:1]))-D/2 for x,z,D in H_]+[99]);g=min([math.dist(u[:2],w[:2])-(u[2]+w[2])/2 for i,u in enumerate(H_) for w in H_[:i]]+[99]);dxf(('等样品_' if wait else '')+f'{n}_{t}毫米_切{q}片',O,C,X)
        assert all(inside((x,z),O) for x,z,_ in H_),n+' 有孔在板外'
        w_=(area(O)-sum(math.pi*D*D/4 for _,_,D in C)-sum(map(area,X)))*t*q*7.85e-6;kg+=w_;num+=q
        xs=[p[0] for p in O];zs=[p[1] for p in O];x0,x1,z0,z1=min(xs),max(xs),min(zs),max(zs);w,h=x1-x0,z1-z0;print(n,'%.0fx%.0f'%(w,h),t,'x',q,'%.1f公斤'%w_,'边距 %.1f 孔距 %.1f'%(m,g));assert m>5 and g>5,n
        d.text((50,y),f'{n}   {w:.0f}×{h:.0f}   {t} 毫米厚   切 {q} 片',font=f(27),fill='black')
        if wait: d.text((900,y),f'等{wait}样品量过再切',font=f(25),fill=(210,90,0))
        d.text((50,y+38),tip,font=f(21),fill=(90,90,90));y+=82;Q=lambda p:(100+(p[0]-x0)*K,y+(z1-p[1])*K)
        d.polygon([Q(p) for p in O],fill=(238,241,244));d.line([Q(p) for p in O+O[:1]],fill='black',width=3)
        for k_ in X: d.polygon([Q(p) for p in k_],fill='white');d.line([Q(p) for p in k_+k_[:1]],fill=(200,40,40),width=3)
        for x,z,D in C: c=Q((x,z));R=D/2*K;d.ellipse((c[0]-R,c[1]-R,c[0]+R,c[1]+R),outline=(200,40,40),width=3,fill='white')
        tx=max(100+w*K+50,620);A=[f'{x-x0:.1f}、{z-z0:.1f}、{D:g}' for x,z,D in sorted(C,key=lambda c:(c[2],c[0]))]+([f'{-x0:.1f}、{-z0:.1f}、25.2 带 8.2 键槽，槽底离轴心 15.9'] if X else [])
        if A: d.text((tx,y),'孔（从左下角量：右、上、孔径）',font=f(20),fill=(200,40,40))
        for i,s_ in enumerate(A): d.text((tx+(i//6)*260,y+30+(i%6)*28),s_,font=f(20),fill=(50,50,50))
        y+=int(max(h*K,30+28*min(len(A),6)))+40
    im.crop((0,0,1500,y)).save('钢板切割/'+fn)
sheet(P[:9],'钢板图_1.png','大车钢板切割图 1（毫米，先别切）');sheet(P[9:],'钢板图_2.png','大车钢板切割图 2（毫米，先别切）');print(len(P),'种',num,'片 钢板共 %.1f 公斤'%kg)
