"""大车钢板切割图：DXF（激光切用）+ 一张看尺寸的图。只含和轮毂电机、转向电机无关的板"""
import importlib.util,os,math
from PIL import Image,ImageDraw,ImageFont
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H);s=importlib.util.spec_from_file_location('b',os.path.join(H,'大车.py'));b=importlib.util.module_from_spec(s);s.loader.exec_module(b);os.makedirs('钢板切割',exist_ok=True)
o=b.YS-b.YR
P=[('大折角板',5,4,b.elbow_out(210),[(x,z,9) for x,z in b.elbow_holes(210)]+[(0,0,60.6)],'中间大孔穿主转轴管，管子和板焊牢'),
('前折角板',5,4,b.elbow_out(128),[(x,z,9) for x,z in b.elbow_holes(128)]+[(0,0,60)],'悬挂前面的拐角；中间大孔只为减重'),
('关节侧板',5,4,b.FORK,[(x,z,9) for x,z in b.fork_holes()]+[(0,0,20.2)],'中间穿 20 毫米关节轴；左右两个小孔装限位销'),
('转向头轴承板',5,8,b.HEAD,[(65,o,15),(-65,o,15),(0,o,40)],'装 UCFL207 轴承；每条腿上下各一片'),
('转向头背板',5,4,[(-60,b.CZ[1]-6),(60,b.CZ[1]-6),(60,42),(-60,42)],[(x,z,9) for x in(-44,44) for z in(22.5,-22.5)]+[(0,-90,70)],'立着，贴在梁的里侧；和两片轴承板焊成一体')]
def dxf(n,O,C):
    e=[]
    for a,c in zip(O,O[1:]+O[:1]): e+=['0','LINE','8','CUT','10',a[0],'20',a[1],'30',0,'11',c[0],'21',c[1],'31',0]
    for x,y,d in C: e+=['0','CIRCLE','8','CUT','10',x,'20',y,'30',0,'40',d/2]
    open(f'钢板切割/{n}.dxf','w').write('\n'.join(map(str,['0','SECTION','2','HEADER','9','$INSUNITS','70',4,'0','ENDSEC','0','SECTION','2','ENTITIES',*e,'0','ENDSEC','0','EOF']))+'\n')
def seg(p,a,c): d=(c[0]-a[0],c[1]-a[1]);L=d[0]**2+d[1]**2;u=max(0,min(1,((p[0]-a[0])*d[0]+(p[1]-a[1])*d[1])/L));return math.dist(p,(a[0]+u*d[0],a[1]+u*d[1]))
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',n);im=Image.new('RGB',(1500,3000),'white');d=ImageDraw.Draw(im);d.text((50,25),'大车钢板切割图（毫米，还没定稿，先别切）',font=f(34),fill='black');y=100;kg=0
for n,t,q,O,C,tip in P:
    m=min(min(seg((x,z),a,c) for a,c in zip(O,O[1:]+O[:1]))-D/2 for x,z,D in C);g=min([math.dist(u[:2],w[:2])-(u[2]+w[2])/2 for i,u in enumerate(C) for w in C[:i]]);dxf(f'{n}_{t}毫米_切{q}片',O,C)
    A=abs(sum(a[0]*c[1]-c[0]*a[1] for a,c in zip(O,O[1:]+O[:1])))/2-sum(math.pi*D*D/4 for _,_,D in C);kg+=A*t*q*7.85e-6
    X=[p[0] for p in O];Z=[p[1] for p in O];w,h=max(X)-min(X),max(Z)-min(Z);print(n,'%.0fx%.0f'%(w,h),'孔边到板边最小 %.1f 孔间最小 %.1f'%(m,g));assert m>7 and g>7,n
    d.text((50,y),f'{n}   {w:.0f}×{h:.0f}   {t} 毫米厚   切 {q} 片',font=f(28),fill='black');d.text((50,y+40),tip,font=f(22),fill=(90,90,90));y+=95;K=1.75;Q=lambda p:(110+(p[0]-min(X))*K,y+(max(Z)-p[1])*K)
    d.polygon([Q(p) for p in O],outline='black',fill=(238,241,244));d.line([Q(p) for p in O+O[:1]],fill='black',width=3)
    for x,z,D in C: c=Q((x,z));R=D/2*K;d.ellipse((c[0]-R,c[1]-R,c[0]+R,c[1]+R),outline=(200,40,40),width=3,fill='white')
    tx=max(110+w*K+60,620);d.text((tx,y),'孔（从板的左下角量：右、上、孔径）',font=f(21),fill=(200,40,40))
    for i,(x,z,D) in enumerate(sorted(C,key=lambda c:(c[2],c[0]))): d.text((tx+(i//7)*330,y+34+(i%7)*30),f'{x-min(X):.1f}、{z-min(Z):.1f}、{D:g}',font=f(21),fill=(50,50,50))
    y+=int(max(h*K,250))+45
im.crop((0,0,1500,y)).save('钢板切割/钢板图.png');print('钢板共 %.1f 公斤'%kg)
