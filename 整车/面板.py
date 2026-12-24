"""车身面板切割文件（DXF，毫米）。底板 3 毫米，其余 2 毫米；冬天用 PC 耐力板，不要用亚克力。"""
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
# 螺丝孔位置（离车尾）：对着型材的槽，用 M4 槽螺母，左右能滑
SU=(61,95,160,235,290);SL=(45,95,160,235,290);BO=(55,103,170,245,281);TR=(103,182);TF=(222,299);CR=58;CT=40
save('侧板_切2片',R(0,0,v.BL,H),[(x,H-e,4.5) for x in SU]+[(x,e,4.5) for x in SL]+[(px,pz,36)])
save('前后板_切2片',R(0,0,W+4,H),[(114+y,z,4.5) for y in(-CR,0,CR) for z in(e,H-e)]+[(114,60,16)])
bt=v.BTX-x0
save('底板_切1片',R(0,0,v.BL,W),[(x,y,4.5) for x in BO for y in(e,W-e)]+[(x,W/2+s*CT,4.5) for x in(e,v.BL-e) for s in(1,-1)]+[(x-x0,y+W/2,3.4) for x,y in v.POST],
     [R(bt+a*35-2,W/2+s*45-11,bt+a*35+2,W/2+s*45+11) for a in(1,-1) for s in(1,-1)])
sx=v.DX-x0;c=20-x0
save('顶板后_切1片',R(0,0,c-1,W),[(x,y,4.5) for x in TR for y in(e,W-e)]+[(e,W/2+s*CT,4.5) for s in(1,-1)],[R(sx-35,W/2-43,sx+35,W/2+43)])
cx=v.CAMX-x0
n=[(c+1,0),(v.BL,0),(v.BL,W/2-46),(cx-11,W/2-46),(cx-11,W/2+46),(v.BL,W/2+46),(v.BL,W),(c+1,W)]
save('顶板前盖_切1片',n,[(x,y,4.5) for x in TF for y in(e,W-e)])
save('多孔板_铝2毫米_切1片',R(0,0,v.MPX[1]-v.MPX[0],2*v.MPY),[(x-v.MPX[0],y+v.MPY,4.5) for x,y in v.MPH])
# 折角铝板（3 毫米铝，不是 PC 板）：主转轴处和前折角各 4 片，翻面就是另一边
for name,H in(('主转轴折角板',v.AR),('前折角板',v.AF)):
    A=max(H)+(9 if H==v.AR else 6)
    o=[(x+A,z+80) for x,z in v.eline(A)]
    save(f'{name}_铝3毫米_切4片',o,[(x+A,z+80,4.5) for x,z in v.eholes(H)]+([(A,80,30.2)] if H==v.AR else []))
