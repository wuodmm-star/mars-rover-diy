"""大车钢板切割图：DXF（激光切用）+ 一张看尺寸的图。SAMPLE=要等样品量过才能切的板"""
import importlib.util,os,math
from PIL import Image,ImageDraw,ImageFont
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H);s=importlib.util.spec_from_file_location('b',os.path.join(H,'大车.py'));b=importlib.util.module_from_spec(s);s.loader.exec_module(b);os.makedirs('钢板切割',exist_ok=True)
o=b.YS-b.YR
KEY=[(12.6*math.cos(math.radians(a)),12.6*math.sin(math.radians(a))) for a in range(110,431,8)]      # 25 轴孔带 8 毫米键槽
KEY=[p for p in KEY if not(p[1]>0 and abs(p[0])<4.1)]+[(4.1,11.91),(4.1,15.9),(-4.1,15.9),(-4.1,11.91)]
# 名字, 厚, 片数, 外形, 圆孔(x,y,直径), 说明, 要等哪个样品
BA=math.pi/2*(8+.44*8)      # U 形板：厚 8、内圆角 8，折 90 度占用的长度
fx=lambda y:BA+y-38.5       # 折边上离梁中心 y 的点，离开折弯起点多远
XR_,XM_=b.UX1-16,b.UM+16
UO=[(XR_+fx(y),z) for y,z in b.FLF]+[(XR_,b.UZ1)]+b.WEB[2:6]+[(XM_,-42),(XM_,-62)]+[(XM_-fx(y),z) for y,z in b.FLB[::-1]]
BENDS=[((XR_+BA/2,b.UZ0),(XR_+BA/2,b.UZ1)),((XM_-BA/2,b.UZ0),(XM_-BA/2,-62))]      # 仅两条外部直线 90 度折弯，无内掏舌头！
# 名字, 厚, 片数, 外形, 圆孔(x,y,直径), 说明, 要等哪个样品, 材料
P=[('外侧主摇臂板',8,2,b.ARM,b.ARMH,'后梁、主转轴轴承、关节轴承都拧在这一块上','','铝'),
('里侧主摇臂板',8,2,b.ARMI,b.ARMIH,'比外侧那块多一截立臂，顶上接鱼眼拉杆','','铝'),
('主摇臂垫板',8,4,b.ARMP,b.ARMPH,'夹在主摇臂板和后梁之间(和其余铝板同为8mm)，取代 4 片平垫叠罗汉','','铝'),
('转向头U形板',8,4,UO,[(x,z,4.2 if d==5.2 else d) for x,z,d in b.UPH],'5052 铝板。仅两条外侧直线折 90 度(内圆角 8)，无中间掏空；两个 4.2 的小孔攻 M5 牙；左前右后、右前左后折向相反','','铝'),
('转向电机座板',8,4,b.MPLT,[(x,z,4.2 if d==5.2 else d) for x,z,d in b.MPLTH],'平板，不折弯。压在梁顶上，电机整个落在上面；两个 9 的孔从上面锪平，放沉头螺丝；两个 4.2 的小孔攻 M5 牙','转向电机','铝'),
('转向头内背板',8,4,b.STBAK,b.STBAKH,'贴在 4590 梁里侧取代散装垫片，配合梁内 16mm 钢衬套防压溃','','铝'),
('腿背板',8,4,[(y,z) for y,z in b.SKP],b.SKH,'四颗长 M10 从轴座穿过来，把腿夹在中间','','铝'),
('主转轴座板',8,2,b.PLT,b.PLH,'装在车身两侧，40 轴横穿过去并由 SK40 轴座锁死','','铝'),
('关节座侧板',5,4,b.SAD,b.SADH,'夹住斜梁，30 轴从上面的孔穿过','','钢'),
('轮轴夹板',8,8,b.AXP,b.AXH,'前后轮，每个轮子两片；先核对样品是 D 型轴还是键槽再切','轮毂电机','钢'),
('中轮轴夹板',8,4,b.MXP,b.MXH,'中间轮子，直接夹在斜梁上；先核对样品是 D 型轴还是键槽再切','轮毂电机','钢')]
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
    for n,t,q,O,C,tip,wait,mt in L:
        X=[KEY] if '轮轴夹板' in n else [];H_=C+([(0,0,33)] if '轮轴' in n else [])
        m=min([min(seg((x,z),a,c) for a,c in zip(O,O[1:]+O[:1]))-D/2 for x,z,D in H_]+[99]);g=min([math.dist(u[:2],w[:2])-(u[2]+w[2])/2 for i,u in enumerate(H_) for w in H_[:i]]+[99]);dxf(('等样品_' if wait else '')+f'{n}_{mt}{t}毫米_切{q}片',O,C,X)
        assert all(inside((x,z),O) for x,z,_ in H_),n+' 有孔在板外'
        w_=(area(O)-sum(math.pi*D*D/4 for _,_,D in C)-sum(map(area,X)))*t*q*(7.85e-6 if mt=='钢' else 2.7e-6);kg+=w_;num+=q
        xs=[p[0] for p in O];zs=[p[1] for p in O];x0,x1,z0,z1=min(xs),max(xs),min(zs),max(zs);w,h=x1-x0,z1-z0;print(n,'%.0fx%.0f'%(w,h),t,'x',q,'%.1f公斤'%w_,'边距 %.1f 孔距 %.1f'%(m,g));assert m>5 and g>5,n
        d.text((50,y),f'{n}   {w:.0f}×{h:.0f}   {("5052 铝板" if "U形板" in n else "6061-T6 铝板") if mt=="铝" else "Q235 钢板"} {t} 毫米   切 {q} 片',font=f(27),fill='black')
        if wait: d.text((1100,y),f'等{wait}样品量过再切',font=f(25),fill=(210,90,0))
        d.text((50,y+38),tip,font=f(21),fill=(90,90,90));y+=82;Q=lambda p:(100+(p[0]-x0)*K,y+(z1-p[1])*K)
        d.polygon([Q(p) for p in O],fill=(238,241,244));d.line([Q(p) for p in O+O[:1]],fill='black',width=3)
        for a_,c_ in(BENDS if 'U形板' in n else []): d.line([Q(a_),Q(c_)],fill=(0,90,200),width=3)      # 折弯线
        for k_ in X: d.polygon([Q(p) for p in k_],fill='white');d.line([Q(p) for p in k_+k_[:1]],fill=(200,40,40),width=3)
        for x,z,D in C: c=Q((x,z));R=D/2*K;d.ellipse((c[0]-R,c[1]-R,c[0]+R,c[1]+R),outline=(200,40,40),width=3,fill='white')
        tx=max(100+w*K+50,620) if w<600 else 1000;A=[f'{x-x0:.1f}、{z-z0:.1f}、{D:g}' for x,z,D in sorted(C,key=lambda c:(c[2],c[0]))]+([f'{-x0:.1f}、{-z0:.1f}、25.2 带 8.2 键槽，槽底离轴心 15.9'] if '轮轴' in n else [])
        if A: d.text((tx,y),'孔（从左下角量：右、上、孔径）',font=f(20),fill=(200,40,40))
        for i,s_ in enumerate(A): d.text((tx+(i//6)*260,y+30+(i%6)*28),s_,font=f(20),fill=(50,50,50))
        y+=int(max(h*K,30+28*min(len(A),6)))+40
    im.crop((0,0,1500,y)).save('钢板切割/'+fn)
sheet(P[:8],'钢板图_1.png','大车铝板切割图（毫米）');sheet(P[8:],'钢板图_2.png','大车钢板切割图（毫米）');print(len(P),'种',num,'片 板子共 %.1f 公斤'%kg)
