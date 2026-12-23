"""两侧悬挂、平衡杆、拉杆按真实联动一起转，两两求重叠体积。"""
import re,itertools,concurrent.futures as cf,importlib.util
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
o=load('o','出件.py');v=o.v;H=v.header()
def rot(px,pz,a): return f" | move({-px}, 0, {-pz}) | rot(0, {a}, 0) | move({px}, 0, {pz})" if a else ''
def pose(bog,roc,steer):
    y,ar=v.diff(roc);out=[]
    for side,b,r,st in((0,bog,roc,steer),(1,-bog,ar,-steer)):
        g=v.groups(st)
        for k in g:
            if k=='body' and side: continue
            for n,e,m in g[k]:
                x=e
                if k=='bogie': x+=rot(v.BX,v.BZ,b)
                if k!='body': x+=rot(v.PX,v.PZ,r)
                if side and n[2:] in('housing','tower','servo'): x=re.sub(r'^_(\w+)',r'_\1 | scale(-1, 1, 1)',x)     # 左右通用：右边是转半圈
                if side: x+=" | scale(1, -1, 1)"
                if st and n[:2] in('f_','r_') and (n[2:] in v.STEER+['cap'] or n[2:5]=='leg'): k2=k+'轮'+n[0]
                else: k2=k
                out.append((k2+('右' if side and k!='body' else ''),n,x))
    out+=[('平衡杆' if n.startswith('bar') or n=='dtop' else 'rod'+n[2 if n[0]=='e' else 3:],n,x) for n,x,_ in v.linkage(roc)]
    return out
def job(a):
    name,p=a;P=pose(*p);t=o.ev(name+'b',H+'\n'.join(f"z{i} = {x[2]}" for i,x in enumerate(P))+'\n');B={}
    for m in re.finditer(r'- z(\d+): .*?bbox=\[([^\]]+)\]\.\.\[([^\]]+)\]',t): B[int(m[1])]=[list(map(float,m[2].split(','))),list(map(float,m[3].split(',')))]
    assert len(B)==len(P),(len(B),len(P),t[-500:]);prs=[]
    for i,j in itertools.combinations(range(len(P)),2):
        if name!='静止' and P[i][0]==P[j][0]: continue
        if all(min(B[i][1][k],B[j][1][k])-max(B[i][0][k],B[j][0][k])>.05 for k in range(3)): prs.append((i,j))
    s=H+'\n_mk = box(1, 1, 1, at=(0, 0, 900))\n'
    for n,(i,j) in enumerate(prs): s+=f"_a{n} = {P[j][2]}\n_c{n} = _a{n} | add(_mk)\nq{n} = {P[i][2]} | add(_mk) | intersect(_c{n})\n"
    t=o.ev(name,s) if prs else '';R=[]
    for n,(i,j) in enumerate(prs):
        m=re.search(rf'- q{n}: .*?vol=([-\d.]+)',t)
        if not m: R.append((P[i][1],P[j][1],'读不到 '+t[-200:]))
        elif float(m[1])-1>2: R.append((P[i][0]+':'+P[i][1],P[j][0]+':'+P[j][1],round(float(m[1])-1)))
    return p,len(P),len(prs),R
L=[(0,0,0),(18,0,0),(-18,0,0),(29,0,0),(-29,0,0),(32,0,0),(-32,0,0),(29,20,45),(-29,-20,-45),(29,-20,90),(-29,20,-90),(0,-20,0),(0,21.5,0),(0,6,0),(0,-6,0),(0,12,0),(0,-12,0),(0,16,0),(0,-16,0),(0,20,0),(18,12,0),(-18,-12,0),(18,-12,45),(-18,12,-45),(0,0,90),(0,0,-90),(0,12,90),(0,-12,-90)]
if __name__=='__main__':
    print('联动角',[(a,*[round(x,1) for x in v.diff(a)]) for a in(6,12,16,20)])
    with cf.ThreadPoolExecutor(6) as e:
        for p,a,n,r in e.map(job,[('静止' if not i else f'c{i}',p) for i,p in enumerate(L)]): print('前中梁%g° 左摇臂%g° 转向%g°'%p,a,'件',n,'对',r or '不碰')
