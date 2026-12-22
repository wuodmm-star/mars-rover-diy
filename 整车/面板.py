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
# 铆螺母位置（离车尾）：避开管内接头和螺丝；同一根管两个面上的铆螺母错开 8 毫米以上（下面有检查）
SU=(61,95,160,235,290);SL=(45,95,160,235,290);BO=(55,103,170,245,281);TR=(103,182);TF=(222,299);CR=58;CT=40
save('侧板_切2片',R(0,0,v.BL,H),[(x,H-e,4.5) for x in SU]+[(x,e,4.5) for x in SL]+[(px,pz,36)])
six=[(114+y,z,4.5) for y in(-CR,0,CR) for z in(e,H-e)]
save('前板_切1片',R(0,0,W+4,H),six+[(114,75,16),(114,v.FAZ-v.Z0,38)]+[(114+a*16,v.FAZ-v.Z0+b*16,3.4) for a in(1,-1) for b in(1,-1)])      # 从车前面看
save('后板_切1片',R(0,0,W+4,H),six+[(114,60,16)]+[(114+a,b-v.Z0,3.4) for a in(15.5,86.5) for b in(235.5,330.5)],[R(114+20,237-v.Z0,114+82,327-v.Z0)])   # 从车里往后看
bt=v.BTX-x0
save('底板_切1片',R(0,0,v.BL,W),[(x,y,4.5) for x in BO for y in(e,W-e)]+[(x,W/2+s*CT,4.5) for x in(e,v.BL-e) for s in(1,-1)]+[(x-x0,y+W/2,3.4) for x,y in v.POST]+[(bt,W/2+s*68,4.5) for s in(1,-1)],
     [R(bt+a*35-2,W/2+s*45-11,bt+a*35+2,W/2+s*45+11) for a in(1,-1) for s in(1,-1)])
sx=v.DX-x0;c=20-x0
save('顶板后_切1片',R(0,0,c-1,W),[(x,y,4.5) for x in TR for y in(e,W-e)]+[(e,W/2+s*CT,4.5) for s in(1,-1)],[R(sx-35,W/2-43,sx+35,W/2+43)])
cx=v.CAMX-x0
n=[(c+1,0),(v.BL,0),(v.BL,W/2-46),(cx-11,W/2-46),(cx-11,W/2+46),(v.BL,W/2+46),(v.BL,W),(c+1,W)]
save('顶板前盖_切1片',n,[(x,y,4.5) for x in TF for y in(e,W-e)])
# 检查：长梁里铆螺母(半径 3)和接头、螺丝、彼此不打架
g=v.groups();import re
for beam,rows in(('上',(SU,TR+TF)),('下',(SL,BO))):
    z=v.Z1-10 if beam=='上' else v.Z0+10;o='1_l' if beam=='上' else '-1_l';Z=[]
    for n_,ex,_ in g['body']:
        if n_.startswith(('jk','jt')) and n_.endswith(o) and (o[0]=='-' or not n_.endswith('-1_l')):
            mx=float(re.search(r'move\(([-\d.]+),',ex)[1])-x0
            rot=re.search(r'rot\(0, 0, (\d+)\)',ex);f=rot and rot[1]=='180';Z.append((mx-18,mx+9.5) if f else (mx-9.5,mx+18))
    P=[x for r_ in rows for x in r_]
    for x in P: assert all(x+3<=a or x-3>=b for a,b in Z),(beam,x,sorted(Z))
    P.sort();assert min(b-a for a,b in zip(P,P[1:]))>=8,(beam,P)
    print(beam+'长梁：铆螺母',P,'接头占',[(round(a),round(b)) for a,b in sorted(Z)],'不打架')
assert CR+3<=92-26 and abs(CR-CT)>=8 and abs(CT-36)>=4

# 折角铝板（3 毫米铝，不是 PC 板）：主转轴处和前折角各 4 片，翻面就是另一边
for name,H in(('主转轴折角板',v.AR),('前折角板',v.AF)):
    A=max(H)+(9 if H==v.AR else 6)
    o=[(x+A,z+80) for x,z in v.eline(A)]
    save(f'{name}_3毫米_切4片',o,[(x+A,z+80,4.5) for x,z in v.eholes(H)]+[(A,80,30.2)])
# 电机护板展开图：1.5 毫米钢板，折线离中线 24
save('电机护板_钢1.5毫米_切6片',R(0,0,2*(v.GF+v.GL_),v.GW[1]-v.GW[0]),[(v.GF+v.GL_+a,v.GW[1]-b,4.5) for a in(18,-18) for b in v.GB])
