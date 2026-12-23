"""每个零件单独导出，给“拆开看”网页用 -> 3D查看/拆解数据.js（左右对称的悬挂只导左边，网页里镜像）"""
import json,struct,base64,os,re,sys,concurrent.futures as cf,importlib.util
import numpy as np
s=importlib.util.spec_from_file_location('o','出件.py');o=importlib.util.module_from_spec(s);s.loader.exec_module(o);v=o.v
L=[(k,n,e,m) for k,P in v.groups().items() for n,e,m in v.show(P)]+[('body',n,e,m) for n,e,m in v.linkage(0)]
HD=v.header()
def one(a):
    i,e=a;out=f't_x{i}.stl';r=o.ev(f'x{i}',HD+f'\nall_x = {e}\n','--out',out)
    try: d=open(out,'rb').read()
    except OSError: return i,None,r[:200]
    os.remove(out);n=struct.unpack('<I',d[80:84])[0];assert len(d)==84+50*n
    T=np.frombuffer(d[84:],dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]))['v'].reshape(-1,3)
    c=(T.min(0)+T.max(0))/2;u,ix=np.unique(np.round((T-c)*50).astype(np.int16),axis=0,return_inverse=True)
    b=lambda x:base64.b64encode(x.tobytes()).decode()
    return i,dict(c=[round(float(q),2) for q in c],s=[round(float(q),1) for q in T.max(0)-T.min(0)],p=b(u.astype('<i2')),i=b(ix.reshape(-1).astype('<u2' if len(u)<65536 else '<u4')),w=int(len(u)>=65536)),n
if __name__=='__main__':
    # 螺丝、铆螺母这类只差位置的，先去掉平移再比，形状相同只存一份
    E={};ref=[]
    def split(e):
        m=re.fullmatch(r'(_\w+(?: \| (?:rot|scale)\([^()]*\))*)((?: \| move\([^()]*\))+)',e)
        return (m[1],np.sum([[float(q) for q in re.sub(r'[()]','',z).split(',')] for z in re.findall(r'move(\([^()]*\))',m[2])],0)) if m else (e,np.zeros(3))
    for k,n,e,m in L:
        b,t=split(e);ref.append((E.setdefault(b,len(E)),t))
    print(len(L),'件',len(E),'种形状',flush=True);S=[None]*len(E);tot=0
    with cf.ThreadPoolExecutor(10) as x:
        for i,d,n in x.map(one,[(i,e) for e,i in E.items()]):
            if d is None: print('失败',i,n);sys.exit(1)
            S[i]=d;tot+=n
    P=[]
    for (k,n,e,m),(i,t) in zip(L,ref):
        q=re.match(r'cyl\(([\d.]+), ([\d.]+), axis=(\w)',e);P.append(dict(g=k,n=n,m=m,s=i,t=[round(float(a),2) for a in t],**({'L':[float(q[1]),float(q[2]),q[3]]} if q else {})))
    os.makedirs('3D查看',exist_ok=True);f='3D查看/拆解数据.js'
    open(f,'w',encoding='utf8').write('const SH='+json.dumps(S,separators=(',',':'))+';\nconst PT='+json.dumps(P,separators=(',',':'))+';\n');print(tot,'面',os.path.getsize(f)//1024,'KB')
