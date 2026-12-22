"""车身面板切割文件（DXF，毫米）。3 毫米厚；冬天用 PC 耐力板，不要用亚克力。"""
import os,importlib.util
s=importlib.util.spec_from_file_location('v','整车.py');v=importlib.util.module_from_spec(s);s.loader.exec_module(v)
os.makedirs('面板切割',exist_ok=True)
x0,x1=v.BC-v.BL/2,v.BC+v.BL/2;W=v.BW
def save(name,outline,holes,cuts=()):
    e=[]
    for poly in [outline,*cuts]:
        for a,b in zip(poly,poly[1:]+poly[:1]): e+=['0','LINE','8','CUT','10',a[0],'20',a[1],'30',0,'11',b[0],'21',b[1],'31',0]
    for x,y,d in holes: e+=['0','CIRCLE','8','CUT','10',x,'20',y,'30',0,'40',d/2]
    t=['0','SECTION','2','HEADER','9','$INSUNITS','70',4,'0','ENDSEC','0','SECTION','2','ENTITIES',*e,'0','ENDSEC','0','EOF']
    open(f'面板切割/{name}.dxf','w').write('\n'.join(map(str,t))+'\n')
    X=[p[0] for p in outline];Y=[p[1] for p in outline]
    for x,y,d in holes: assert min(X)+d/2+2<x<max(X)-d/2-2 and min(Y)+d/2+2<y<max(Y)-d/2-2,(name,x,y)
    print(name,max(X)-min(X),'x',max(Y)-min(Y),len(holes),'孔')
R=lambda a,b,c,d:[(a,b),(c,b),(c,d),(a,d)]
H=v.Z1-v.Z0;e=10
px,pz=v.PX-x0,v.PZ-v.Z0
PXS=(28,75,170,235,290)              # 避开管接头里的螺丝
save('侧板_切2片',R(0,0,v.BL,H),[(x,y,4.5) for x in PXS for y in(e,H-e)]+[(px,pz,36)])
save('前后板_切2片',R(0,0,W+6,H),[(x,y,4.5) for x in(43,115,187) for y in(e,H-e)]+[(115,60,16)])
bt=v.BTX-x0
save('底板_切1片',R(0,0,v.BL,W),[(x,y,4.5) for x in PXS for y in(e,W-e)]+[(e,60,4.5),(e,164,4.5),(v.BL-e,60,4.5),(v.BL-e,164,4.5)]+[(x-x0,y+W/2,3.4) for x,y in v.POST]+[(bt,W/2+s*68,4.5) for s in(1,-1)],
     [R(bt+a*35-2,W/2+s*45-11,bt+a*35+2,W/2+s*45+11) for a in(1,-1) for s in(1,-1)])
sx=v.DX-x0;c=20-x0
save('顶板后_切1片',R(0,0,c-1,W),[(x,y,4.5) for x in(e+15,100,180) for y in(e,W-e)],[R(sx-36,W/2-26,sx+36,W/2+26)])
cx=v.CAMX-x0
n=[(c+1,0),(v.BL,0),(v.BL,W/2-46),(cx-11,W/2-46),(cx-11,W/2+46),(v.BL,W/2+46),(v.BL,W),(c+1,W)]
save('顶板前盖_切1片',n,[(x,y,4.5) for x in(c+25,300) for y in(e,W-e)])

# 后架铝板（3 毫米铝，不是 PC 板）
hx=lambda x,z:(x-v.RX+65,z-v.ZB+10,4.5);hh=v.ZT-v.ZB+20
save('后架内侧板_铝3毫米_切2片',R(0,0,130,hh),[hx(*q) for q in v.RIN_H],[R(26,24,104,hh-24)])
save('后架外侧条_铝3毫米_切4片',R(0,0,26,hh),[(10,z-v.ZB+10,4.5) for z in(v.ZB,v.ZT,v.PZC+23,v.PZC-23)])
