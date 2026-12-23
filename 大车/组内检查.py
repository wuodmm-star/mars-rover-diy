"""同一组里的零件两两求重叠（焊接、套在一起的会列出来，人工看）。螺丝没画。单位立方毫米"""
import importlib.util,os,re,sys,itertools,concurrent.futures as cf
H=os.path.dirname(os.path.abspath(__file__));os.chdir(os.path.join(H,'..','整车'))
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
o=load('o','出件.py');b=load('b',os.path.join(H,'大车.py'));G=b.groups()
def job(a):
    k,i=a;L=G[k]+(G['pan'] if k=='body' else []);n=len(L)
    if i>=n-1: return []
    c=f'_a = {L[i][0]} | add(box(1, 1, 1, at=(0, 0, 3000)))\n'+''.join(f'r{j} = _a | intersect(({L[j][0]}) | add(box(1, 1, 1, at=(0, 0, 3000))))\n' for j in range(i+1,n))
    t=o.ev(f'in_{k}_{i}',c);R=[]
    for j in range(i+1,n):
        m=re.search(rf'- r{j}: .*?vol=([-\d.]+)',t);v=float(m[1])-1 if m else -1
        if v>150 or v<-.5: R.append((k,i,L[i][1],j,L[j][1],round(v)))
    return R
if __name__=='__main__':
    J=[(k,i) for k in G if k!='pan' for i in range(len(G[k])+(6 if k=='body' else 0))]
    with cf.ThreadPoolExecutor(8) as e:
        for r in e.map(job,J):
            for x in r: print(*x)
