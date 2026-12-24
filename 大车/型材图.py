"""型材打孔图 + 透明面板裁切图：直接发给店家，切好、钻好、攻好丝再寄来，自己不用加工"""
import importlib.util,os,math
from PIL import Image,ImageDraw,ImageFont
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H);s=importlib.util.spec_from_file_location('b',os.path.join(H,'大车.py'));b=importlib.util.module_from_spec(s);s.loader.exec_module(b);b.parts();C=b.ME.CNC;R2=b.R2
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',n);os.makedirs('钢板切割',exist_ok=True)
W=1700;im=Image.new('RGB',(W,4200),'white');d=ImageDraw.Draw(im);y=30;K=1.5
def txt(x,s_,n=22,c='black'):
    global y
    d.text((x,y),s_,font=f(n),fill=c);y+=int(n*1.55)
def bar(name,sub,L,hh,holes,slant=0,slots=1):
    '''holes=[(离左端, 离下边, 直径)]；slant=右端斜切时下边比上边长多少'''
    global y
    txt(50,name,27);[txt(50,u,20,(90,90,90)) for u in sub.split('\n')];y+=14;X=lambda x:70+x*K;Y=lambda z:y+(hh-z)*K
    P=[(X(0),Y(0)),(X(L),Y(0)),(X(L-slant),Y(hh)),(X(0),Y(hh))];d.polygon(P,fill=(238,241,244));d.line(P+P[:1],fill='black',width=3)
    for i in range(slots):
        z=hh/slots*(i+.5);d.line([(X(0),Y(z)),(X(L-slant*z/hh),Y(z))],fill=(200,205,210),width=int(8*K))
    for i,(x,z,D) in enumerate(holes):
        r=D/2*K;d.ellipse((X(x)-r,Y(z)-r,X(x)+r,Y(z)+r),outline=(200,40,40),width=3,fill='white');d.text((X(x)+r+2,Y(z)-r-16),str(i+1),font=f(18),fill=(200,40,40))
        assert D/2+3<x<L-D/2-3,(name,x)
    y+=int(hh*K)+14;d.text((X(L/2)-60,y),f'总长 {L:.0f}',font=f(21),fill='black');y+=34
    for i in range(0,len(holes),4): txt(70,'    '.join(f'{i+j+1}: 离左端 {x:.1f}，离下边 {z:.1f}，孔 {D:g}' for j,(x,z,D) in enumerate(holes[i:i+4])),19,(170,30,30))
    y+=26
d.text((50,y),'大车型材打孔图（毫米）',font=f(34),fill='black');y+=60
txt(50,'45 系列全要 6063-T6 或 6061-T6。红圈是横着打穿的孔，从侧面看，槽口朝上下和里外。长度公差 0.5，孔位公差 0.3，毛刺去掉。',20,(90,90,90));y+=16
xa,xb,ho=C['后梁'];ho=sorted({(round(x-xa,1),round(z+45,1),21) for x,z in ho});bar('后梁   4590 竖放   2 根','左右一样。孔里要塞外径 20 的钢套。要欧标槽 10 的 4590：槽口 10、里面宽 20、深 14 左右，线走在槽里',xb-xa,90,ho,slots=2)
lo,hi,hs=C['斜梁'];zb=-b.JO;top=(b.PZ+45-b.BZ)/R2;Lt=top-(zb+45)-lo;Lb=top-(zb-45)-lo
hs=sorted({(round(x-lo,1),round(z-zb+45,1),21) for x,z in hs});assert abs(Lb-Lt-90)<.1
bar('斜梁   4590 竖放   2 根','右头锯成 45 度：上边 %.0f，下边 %.0f。左右一样'%(Lt,Lb),Lb,90,hs,slant=90,slots=2)
L=b.LT-b.LB;ax=b.R-b.PZ-b.LB;px=b.PINZ-b.LB
bar('方管腿   冷拔钢方管 40×40，壁厚 5   4 根','左端朝下。等电机到货量过再打孔：轴是 25 的话，孔 1 改成 25.2、槽底 15.9\n孔 1 从左右面打穿，%g 带 8.2 宽键槽，槽底离孔中心 %g，槽朝上；孔 2 转 90 度，从前后面打穿。内孔要能滑进 30 的轴'%(b.AX+.2,b.AX/2+3.4),L,40,[(ax,20,b.AX+.2),(px,20,10.3),(b.PZT-b.LB,20,6.8)],slots=0)
txt(50,'孔 3（6.8，攻 M8 牙）相邻两个面各打一个，只打穿一层壁。右端四个角各切掉 5 毫米高，每边中间留 17.6 宽。材料要 Q355B 冷拔无缝，不要有焊缝的',20,(90,90,90))
txt(50,f'转向轴   40Cr 调质光轴 直径 30   长 {b.ST-b.SB:.0f}   4 根：离一头 {b.PINZ-b.SB:.0f} 处横着打穿 10.3 的孔',22)
X0,X1,xs,crs=C['前后梁'];LL=X1-X0
bar('车身前后梁   3030   4 根','孔 A：竖着打穿（装立柱）。四根都一样。孔 2 和孔 3 等 SK40 轴座到货、量了实际宽度再钻：两孔相距 = 实际宽 + 30，立柱要正好夹住轴座',LL,30,[(round(x-X0,1),15,8.5) for x in sorted(xs)])
lowx=sorted(c[0] for c in crs if c[1]<b.Z0+30);upx=sorted(c[0] for c in crs if abs(c[1]-(b.Z1-15))<1)
bar('其中下面 2 根：再从侧面打穿','孔 B：横着打穿（装左右梁）。孔 2 和孔 3 等防水盒到货再钻：两孔相距 = 盒子自己安装孔的前后距离',LL,30,[(round(x-X0,1),15,8.5) for x in lowx]);bar('其中上面 2 根：再从侧面打穿','孔 B：横着打穿（装左右梁）',LL,30,[(round(x-X0,1),15,8.5) for x in upx])
txt(50,'只切长度、两头端面中心攻 M8 牙深 25：',25)
txt(70,f'3030 立柱  长 {b.Z1-b.Z0-60:.0f}  8 根',21);txt(70,f'3030 左右梁  长 {2*b.BW-60:.0f}  {len(crs)} 根',21)
bar('平衡杆   3030   1 根','要 T6 的。竖着打穿；两头不用攻牙',2*b.LY+30,30,[(15,15,10.4),(2*b.LY+15,15,10.4)])
im.crop((0,0,W,y+20)).save('钢板切割/型材打孔图.png')
# 面板
im=Image.new('RGB',(W,5000),'white');d=ImageDraw.Draw(im);y=30;d.text((50,y),'大车透明面板裁切图（毫米，3 毫米 PC 耐力板）',font=f(34),fill='black');y+=70
BW,Z0,Z1,PX,DX,h=b.BW,b.Z0,b.Z1,b.PX,b.DX,15;K=.62;hz=Z1-Z0-46;wy=2*BW-46;
def pan(name,w,hh,n,holes=(),cuts=(),tip='',arc=None):
    global y
    txt(50,f'{name}   {w:.0f}×{hh:.0f}   {n} 块',25)
    if tip: txt(50,tip,19,(90,90,90))
    X=lambda x:70+x*K;Y=lambda z:y+(hh-z)*K;d.rectangle((X(0),Y(hh),X(w),Y(0)),fill=(225,240,240),outline='black',width=3)
    for x0,x1,z0,z1 in cuts: d.rectangle((X(x0),Y(z1),X(x1),Y(z0)),fill='white',outline=(200,40,40),width=3)
    for x,z,D in holes: d.ellipse((X(x)-D*K/2,Y(z)-D*K/2,X(x)+D*K/2,Y(z)+D*K/2),outline=(200,40,40),width=2,fill='white')
    if arc:
        x,z,r_=arc;a_=[(x+r_*math.cos(t*math.pi/180),z+r_*math.sin(t*math.pi/180)) for t in range(0,361,3)];a_=[(X(min(max(u,0),w)),Y(v)) for u,v in a_];d.polygon(a_,fill='white');d.line(a_,fill=(200,40,40),width=3)
    q=([f'圆弧缺口：半径 {arc[2]:g}，圆心在'+(f'左边线外面 {-arc[0]:.0f}' if arc[0]<0 else f'离左边 {arc[0]:.0f}')+f'、离下边 {arc[1]:.0f}'] if arc else [])+[f'缺口：左右 {a:.0f}～{c:.0f}，上下 {e:.0f}～{g:.0f}' for a,c,e,g in cuts]+[f'孔 {D:g}：离左边 {x:.0f}，离下边 {z:.0f}' for x,z,D in holes];yy=y;x_=max(X(w)+40,620)
    for i,t in enumerate(q): d.text((x_,yy+i*27),t,font=f(19),fill=(170,30,30))
    y=int(max(Y(0),yy+27*len(q)))+36
a0,a1=X0+23,PX-b.SKB-8;pan('侧面后块',a1-a0,hz,2,holes=[(-130-a0,672-Z0-23,22)],tip='圆孔过线');a0,a1=PX+b.SKB+8,X1-23;pan('侧面前块',a1-a0,hz,2,holes=[(92-a0,576-Z0-23,25.6)],tip='圆孔过线')
a0,a1=PX-b.SKB+8,PX+b.SKB-8;w=a1-a0;zz=Z0+23
pan('侧面中块（主转轴下面）',w,b.PZ-38-zz,2,tip='只到轴座下面，上边露出轴座，好拧螺丝。上边缝里贴泡棉')
pan('前面板',wy,hz,1,tip='四个角各切掉 9×8 的小缺口，让开横梁');pan('后面板',wy,hz,1,holes=[(wy/2+120,690-zz,22.5)],tip='从车尾看。四个角各切掉 9×8；孔装急停按钮。总开关和充电口买到后量了再开孔')
yb=BW-h;tw=X1-38-(X0-3);td=2*BW+6
sm=DX+62;u0=sm+1;u1=X0-3;pan('顶盖',X1-24-u0,td,1,holes=[(x-u0,s_*yb+td/2,9) for x in(X1-50,-60) for s_ in(1,-1)],arc=(DX-u0,td/2,71.6),cuts=[(X1-38-u0,X1-24-u0,td/2-54,td/2+54),(X1-50-u0,X1-38-u0,td/2-16,td/2+16)],tip='4 毫米厚；右边搭在前横梁上，中间大缺口让开相机立柱，小缺口过相机线')
pan('顶盖后框',sm-1-u1,td,1,holes=[(X0+h-u1,s_*25+td/2,9) for s_ in(1,-1)],arc=(DX-u1,td/2,67),tip='4 毫米厚；套着平衡杆的轴承，平时不拆')
im.crop((0,0,W,y+20)).save('钢板切割/面板裁切图.png')
print('斜梁上边 %.1f 下边 %.1f'%(Lt,Lb),'后梁 %.1f'%(xb-xa),'方管腿 %.1f'%(b.LT-b.LB),'前后梁 %.0f'%LL,'立柱 %.0f'%(Z1-Z0-60),'左右梁 %.0f'%(2*BW-60),'平衡杆 %.0f'%(2*b.LY+30))
