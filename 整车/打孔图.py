"""方管打孔图：所有孔都从左端量，孔径 4.5，打穿两面。"""
import importlib.util,os
from PIL import Image,ImageDraw,ImageFont
s=importlib.util.spec_from_file_location('v','整车.py');v=importlib.util.module_from_spec(s);s.loader.exec_module(v);v.groups()
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',n)
K=3;W=1750;im=Image.new('RGB',(W,1700),'white');d=ImageDraw.Draw(im);y=30
d.text((60,y),'悬挂方管打孔图   20×20×1.5 铝方管   孔径 4.5 毫米，打穿两面   尺寸从左端量',font=f(30),fill='black');y+=50
d.text((60,y),'蓝圈 = 从侧面打（横穿）    红圈 = 从上面打（竖穿）    后梁、前短梁、斜梁：左端 = 车尾那头；下折臂左端 = 靠主转轴',font=f(24),fill=(90,90,90));y+=80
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
print('ok',y)
