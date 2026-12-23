"""大车：各活动部分整体求重叠体积，和静止时比。单位立方毫米"""
import importlib.util,os,re,sys,math,itertools,concurrent.futures as cf
H=os.path.dirname(os.path.abspath(__file__));os.chdir(os.path.join(H,'..','整车'))
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
o=load('o','出件.py');b=load('b',os.path.join(H,'大车.py'));G=b.groups();q=b.q
def diff(roc):
    A=b.EYE-b.PZ;L=b.PX-b.DX;eye=lambda a:(b.PX+A*math.sin(math.radians(a)),b.PZ+A*math.cos(math.radians(a)))
    def f(a,s,y): r=math.radians(y);e=eye(a);return math.dist((b.DX-s*b.LY*math.sin(r),s*b.LY*math.cos(r),b.EYE),(e[0],s*b.LY,e[1]))-L
    def sol(g,lo,hi):
        a=g(lo)
        for _ in range(60):
            m=(lo+hi)/2
            if (g(m)>0)==(a>0): lo=m
            else: hi=m
        return lo
    y=sol(lambda y:f(roc,1,y),-35,35);return y,sol(lambda a:f(a,-1,y),-45,45)
R=lambda px,pz,a:f" | move({-px}, 0, {-pz}) | rot(0, {a}, 0) | move({px}, 0, {pz})"
def job(p):
    bo,ro,st=p;y,ar=diff(ro);U={}
    un=lambda L:'('+L[0][0]+''.join(f" | add({e})" for e,_ in L[1:])+')'
    U['车身']=un(G['body']+G['pan']);U['平衡杆']=un(G['bar'])+f" | move({-b.DX}, 0, 0) | rot(0, 0, {y}) | move({b.DX}, 0, 0)"
    for s,B,r,t in((1,bo,ro,st),(-1,-bo,ar,-st)):
        m='' if s>0 else ' | scale(1, -1, 1)';n='左' if s>0 else '右';rr=R(b.PX,b.PZ,r);rb=R(b.BX,b.BZ,B)
        S=lambda x,a:f" | move({-x}, {-b.YS}, 0) | rot(0, 0, {a}) | move({x}, {b.YS}, 0)"
        U[n+'后臂']=un(G['rocker'])+rr+m;U[n+'前臂']=un(G['bogie'])+rb+rr+m;U[n+'前轮腿']=un(G['steer_f'])+S(b.XF,t)+rb+rr+m;U[n+'后轮腿']=un(G['steer_r'])+S(b.XR,-t)+rr+m
    K=[k for k in U];I=[(i,j) for i,j in itertools.combinations(range(len(K)),2) if not(K[i][0] in'左右' and K[j][0] in'左右' and K[i][0]!=K[j][0] and abs(ro)<1 and 0)]
    c='\n'.join(f'_u{i} = {U[k]}' for i,k in enumerate(K))+'\n_mk = box(1, 1, 1, at=(0, 0, 3000))\n'+''.join(f'_w{i} = _u{i} | add(_mk)\n' for i in range(len(K)))+''.join(f'r{i}x{j} = _w{i} | intersect(_w{j})\n' for i,j in I)
    t=o.ev('bc'+'_'.join(map(str,p)).replace('-','m').replace('.','d'),c);D={}
    for i,j in I:
        m=re.search(rf'- r{i}x{j}: .*?vol=([-\d.]+)',t);D[K[i]+'-'+K[j]]=round(float(m[1])-1) if m else 'ERR'+t[-150:]
    return p,D
if __name__=='__main__':
    P=eval(sys.argv[1]) if len(sys.argv)>1 else [(0,0,0),(25,0,0),(-25,0,0),(0,18,0),(0,-18,0),(25,18,45),(-25,-18,-45),(25,-18,45),(-25,18,-45),(0,0,55),(0,0,-55),(20,18,-55),(-20,-18,55)]
    with cf.ThreadPoolExecutor(6) as e: L=list(e.map(job,P))
    z=L[0][1];print('静止重叠',{k:v for k,v in z.items() if v})
    for p,D in L[1:]: print(p,{k:v for k,v in D.items() if isinstance(v,str) or v>max(z[k]*1.15,z[k]+300)} or '不碰')
