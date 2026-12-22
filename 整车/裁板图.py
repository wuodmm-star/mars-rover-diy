"""从 面板切割/*.dxf 画裁板图：整张板怎么排、每个孔离左边和下边多远 -> 图/裁板图.png"""
import os,glob
from PIL import Image,ImageDraw,ImageFont
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',n)
def rd(p):
    t=open(p).read().split('\n');E=[];i=0;cur=None
    for a,b in zip(t[::2],t[1::2]):
        if a=='0':
            cur={'t':b};E.append(cur)
        elif cur is not None and a in('10','20','11','21','40'): cur[a]=float(b)
    L=[((e['10'],e['20']),(e['11'],e['21'])) for e in E if e['t']=='LINE'];C=[(e['10'],e['20'],2*e['40']) for e in E if e['t']=='CIRCLE']
    x=min(q[0] for l in L for q in l);y=min(q[1] for l in L for q in l)
    L=[((a[0]-x,a[1]-y),(b[0]-x,b[1]-y)) for a,b in L];C=[(a-x,b-y,d) for a,b,d in C]
    return L,C,max(q[0] for l in L for q in l),max(q[1] for l in L for q in l)
P={k:rd(f'面板切割/{k}.dxf') for k in('侧板_切2片','前后板_切2片','顶板后_切1片','顶板前盖_切1片','底板_切1片')}
if __name__=='__main__':
    for k,(L,C,w,h) in P.items(): print(k,round(w,1),round(h,1),'4.5孔',sum(c[2]==4.5 for c in C),'其他孔',[c for c in C if c[2]!=4.5])
    COL={4.5:(20,90,200),3.4:(20,150,70)}
    im=Image.new('RGB',(1500,6000),'white');d=ImageDraw.Draw(im);y=30
    d.text((50,y),'车身面板裁板图（PC 耐力板，毫米）',font=f(34),fill='black');y+=54
    d.text((50,y),'图的左边是车尾    蓝圈 4.5 毫米    绿圈 3.4 毫米    红圈是大孔，孔径写在旁边    下面的数字从左边量，左侧的数字从下边量',font=f(21),fill=(90,90,90));y+=60
    # 整板排法
    A,B=700,560;K=1.0;S=[('2 毫米板一张，约 700×560',[('侧板',0,0,'侧板_切2片'),('侧板',335,0,'侧板_切2片'),('前后板',0,0,'前后板_切2片'),('前后板',0,0,'前后板_切2片'),('顶板后',0,0,'顶板后_切1片'),('顶板前盖',0,0,'顶板前盖_切1片')])]
    H1=P['侧板_切2片'][3]+5;w2=P['前后板_切2片'][2]+5;h2=P['前后板_切2片'][3]+5;tw=P['顶板后_切1片'][2]+5;tf=P['顶板前盖_切1片'][2]
    pos=[('侧板',0,0,'侧板_切2片'),('侧板',P['侧板_切2片'][2]+5,0,'侧板_切2片'),('前板',0,H1,'前后板_切2片'),('后板',w2,H1,'前后板_切2片'),('顶板后',0,H1+h2,'顶板后_切1片'),('顶板前盖',tw,H1+h2,'顶板前盖_切1片')]
    mx=max(a+P[k][2] for _,a,b,k in pos);my=max(b+P[k][3] for _,a,b,k in pos);A,B=[int((q+19)//10*10) for q in(mx,my)]
    for i,(n,a,b,k) in enumerate(pos):
        for n2,a2,b2,k2 in pos[i+1:]: assert a+P[k][2]<a2 or a2+P[k2][2]<a or b+P[k][3]<b2 or b2+P[k2][3]<b,(n,n2)
    d.text((50,y),f'先裁大块：2 毫米板至少 {A}×{B}，片和片之间留 5 毫米锯缝',font=f(26),fill='black');y+=50
    d.rectangle((50,y,50+A,y+B),outline=(150,150,150),width=3)
    for n,a,b,k in pos:
        L,C,w,h=P[k];ox,oy=55+a,y+5+b+h
        for p,q in L: d.line((ox+p[0],oy-p[1],ox+q[0],oy-q[1]),fill='black',width=2)
        d.text((ox+w/2,oy-h/2),f'{n}\n{w:g}×{h:g}',font=f(20),fill='black',anchor='mm',align='center')
    d.text((A+90,y+20),f"3 毫米板一张\n至少 {P['底板_切1片'][2]+10:g}×{P['底板_切1片'][3]+10:g}\n只裁底板 1 片",font=f(24),fill='black');y+=B+70
    K=3
    for k,(L,C,w,h) in P.items():
        n,q=k.split('_切');d.text((50,y),f"{n}   {w:g}×{h:g}   裁 {q.replace('片','')} 片   {'3' if n=='底板' else '2'} 毫米厚",font=f(28),fill='black');y+=60
        ox,oy=190,y+h*K
        for p,r in L: d.line((ox+p[0]*K,oy-p[1]*K,ox+r[0]*K,oy-r[1]*K),fill='black',width=3)
        for x,z,D in C:
            c=COL.get(D,(210,40,40));r=max(D/2*K,6);d.ellipse((ox+x*K-r,oy-z*K-r,ox+x*K+r,oy-z*K+r),outline=c,width=3)
            if D>5: d.text((ox+x*K,oy-z*K),f'直径 {D:g}',font=f(20),fill=c,anchor='mm') if D>20 else d.text((ox+x*K,oy-z*K+r+4),f'直径 {D:g}',font=f(18),fill=c,anchor='ma')
        X=sorted({round(c[0],1) for c in C});Z=sorted({round(c[1],1) for c in C});last=[-99]*3
        inn=[l for l in L if all(2<q[0]<w-2 and 2<q[1]<h-2 for q in l)]
        rx=sorted({round(q[0],1) for l in inn for q in l});rz=sorted({round(q[1],1) for l in inn for q in l})
        for V,c,base in((X,(60,60,60),0),(rx,(210,40,40),1)):
            last=[-99]*4
            for v in V:
                lv=next(i for i in range(4) if v*K-last[i]>58);last[lv]=v*K;yy=oy+12+(lv+(3 if base else 0))*26
                d.line((ox+v*K,oy,ox+v*K,yy),fill=(200,200,200));d.text((ox+v*K,yy),f'{v:g}',font=f(19),fill=c,anchor='ma')
        for V,c,base in((Z,(60,60,60),0),(rz,(210,40,40),1)):
            last=[-99]*3
            for v in V:
                lv=next(i for i in range(3) if v*K-last[i]>24);last[lv]=v*K
                xx=(ox-12-lv*50) if not base else ox+w*K+12+lv*50
                d.text((xx,oy-v*K),f'{v:g}',font=f(19),fill=c,anchor='rm' if not base else 'lm')
        if inn: d.text((ox+w*K+12,y-34),'红字 = 开方孔的边',font=f(18),fill=(210,40,40))
        y=int(oy)+12+(6 if inn else 3)*26+50
    im.crop((0,0,1500,y)).save('图/裁板图.png');print(A,B)
