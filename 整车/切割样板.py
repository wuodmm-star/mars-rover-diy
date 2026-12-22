"""折角板、护板的 1:1 样板 -> 图/钢板切割样板_1比1.pdf（A4，打印时选“实际大小”，剪下来贴在钢板上照着画）"""
import importlib.util
from PIL import Image,ImageDraw,ImageFont
s=importlib.util.spec_from_file_location('c','裁板图.py');c=importlib.util.module_from_spec(s);s.loader.exec_module(c)
D=300;K=D/25.4;f=lambda n:ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',n);pages=[]
def page(title,note,items):
    im=Image.new('RGB',(2480,3508),'white');d=ImageDraw.Draw(im);d.text((180,130),title,font=f(64),fill='black');d.text((180,225),note,font=f(38),fill=(60,60,60))
    x0,y0=180,400;d.line((x0,y0,x0+100*K,y0),fill='black',width=4)
    for i in range(11): d.line((x0+i*10*K,y0-(30 if i%5==0 else 18),x0+i*10*K,y0),fill='black',width=4)
    d.text((x0+100*K+30,y0-40),'这条线必须正好 10 厘米，不对就重新打印',font=f(38),fill=(200,40,40));y=y0+110
    for name,n,bends,txt in items:
        L,C,w,h=c.rd(f'面板切割/{n}.dxf');x=(2480-w*K)/2;X=lambda a:x+a*K;Y=lambda b:y+70+(h-b)*K
        d.text((180,y-10),name,font=f(46),fill='black')
        for a,b in L: d.line((X(a[0]),Y(a[1]),X(b[0]),Y(b[1])),fill='black',width=4)
        for b in bends:
            q=0
            while q<h: d.line((X(b),Y(q),X(b),Y(min(q+4,h))),fill=(20,90,200),width=4);q+=7
        for a,b,r in C:
            R=r/2*K;d.ellipse((X(a)-R,Y(b)-R,X(a)+R,Y(b)+R),outline=(200,40,40),width=3);l=10 if r<10 else 60
            d.line((X(a)-l*3,Y(b),X(a)+l*3,Y(b)),fill=(200,40,40),width=2);d.line((X(a),Y(b)-l*3,X(a),Y(b)+l*3),fill=(200,40,40),width=2)
            if r>10: d.text((X(a),Y(b)+70),f'孔 {r:g}',font=f(34),fill=(200,40,40),anchor='ma')
        d.text((180,y+90+h*K),txt,font=f(36),fill=(60,60,60));y+=h*K+230
    assert y<3500,y;pages.append(im)
A,B='主转轴折角板_3毫米_切4片','前折角板_3毫米_切4片'
page('悬挂折角板   3 毫米钢板或铝板','小红圈都是 4.5 毫米的孔，大孔按图上写的。最好 4 片叠在一起钻，孔位才一致。',[('大折角板，做 4 片',A,(),'大孔穿转轴管：先钻一圈小孔去掉中间，再用锉刀修圆。'),('前折角板，做 4 片',B,(),'中间大孔不穿东西，只为减重；做钢板时可以不开。')])
page('电机护板   1.5 毫米钢板，做 6 片','红圈是 4.5 毫米的孔。先钻孔，再折。',[('护板',"电机护板_钢1.5毫米_切6片",(30,78),'蓝色虚线是折线：两头都往同一边翘起 40 度。翘起的一面朝上，包住电机。')])
pages[0].save('图/钢板切割样板_1比1.pdf',resolution=D,save_all=True,append_images=pages[1:]);print('页',len(pages))
for i,p in enumerate(pages): p.resize((620,877)).save(f'yb{i}.png')
