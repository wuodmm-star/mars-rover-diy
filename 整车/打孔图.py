"""方管打孔图：所有孔都从左端量，孔径 4.5，打穿两面。"""
import importlib.util,os
from PIL import Image,ImageDraw,ImageFont
s=importlib.util.spec_from_file_location('v','整车.py');v=importlib.util.module_from_spec(s);s.loader.exec_module(v);v.groups()
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',n)
K=3;W=1750;im=Image.new('RGB',(W,1700),'white');d=ImageDraw.Draw(im);y=30
d.text((60,y),'悬挂方管打孔图   20×20×1.5 铝方管   孔径 4.5 毫米，打穿两面   尺寸从左端量',font=f(30),fill='black');y+=50
d.text((60,y),'蓝圈 = 从侧面打（横穿）    红圈 = 从上面打（竖穿）    后梁、前短梁、斜梁：左端 = 车尾那头；下折臂左端 = 靠主转轴；立柱左端 = 下端',font=f(24),fill=(90,90,90));y+=80
for n,L,q,hy,hz in v.TUBES:
    d.text((60,y),f'{n}   长 {L} 毫米   切 {q} 根',font=f(28),fill='black');y+=50
    for t,hs,c in(('侧面',hy,(20,90,200)),('上面',hz,(210,40,40))):
        if not hs: continue
        d.text((60,y+14),t,font=f(24),fill=c);d.rectangle((140,y,140+L*K,y+20*K),outline='black',width=3)
        for i,o in enumerate(sorted(hs)):
            p=L/2+o;x=140+p*K;d.ellipse((x-7,y+23,x+7,y+37),outline=c,width=3);dy=26*(i%2);d.line((x,y+60,x,y+70+dy),fill=c,width=2);d.text((x,y+72+dy),f'{round(p,1):g}',font=f(22),fill=c,anchor='ma')
        y+=140
    y+=25
im.crop((0,0,W,y)).save('图/方管打孔图_悬挂.png')
im=Image.new('RGB',(1250,3600),'white');d=ImageDraw.Draw(im);y=30
d.text((60,y),'车身方管打孔图   20×20×1 铝方管   从左端量',font=f(30),fill='black');y+=50
d.text((60,y),'细圈 = 4.5 毫米，打穿两面    粗红圈 = 朝外那面扩到 9 毫米，螺丝头从这里沉进去，里面那面仍是 4.5',font=f(20),fill=(90,90,90));y+=32
d.text((60,y),'左端 = 车尾 / 立柱下端 / 横梁右侧',font=f(20),fill=(90,90,90));y+=60
F={'x':'前后方向','y':'左右方向','z':'上下方向'}
for n,L,q,H in v.BT:
    d.text((60,y),f'{n}   长 {L} 毫米   切 {q} 根'+('' if H else '   不打孔'),font=f(26),fill='black');y+=44
    for t in 'xyz':
        hs=sorted({(h[1],bool(h[2]),*h[3:]) for h in H if h[0]==t})
        if not hs: continue
        d.text((60,y+14),F[t],font=f(17),fill=(20,90,200));d.rectangle((140,y,140+L*K,y+60),outline='black',width=3)
        for i,h in enumerate(hs):
            p=L/2+h[0];x=140+p*K;c=(210,40,40) if h[1] else (20,90,200);r=13 if h[1] else 7;yc=y+30-(h[2]*K if len(h)>2 else 0)
            d.ellipse((x-r,yc-r,x+r,yc+r),outline=c,width=5 if h[1] else 3);dy=0 if i%2==0 else 24;d.line((x,y+60,x,y+70+dy),fill=c,width=2);d.text((x,y+70+dy),f'{p:g}',font=f(20),fill=c,anchor='ma')
        if t=='x' and n=='平衡杆': d.text((150+L*K,y+18),'孔离下边 6',font=f(18),fill=(20,90,200))
        y+=135
    y+=15
im.crop((0,0,1250,y)).save('图/方管打孔图_车身.png');print('ok',y)
