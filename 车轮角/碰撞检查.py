import subprocess,re,itertools,concurrent.futures as cf
S='node_modules/sculta-3d/bin/sculta.mjs'
base=open('零件.sculta',encoding='utf8').read()+open('对照件.tail',encoding='utf8').read()
base+='\n'.join(f'_{k} = _{k} | move(0, 0, LIFT)' for k in ['legtop','shaft','coupler','horn','brg','housing','tower','servo','rail'])+'\n_leg = box(20, 20, 122, at=(0, SY, 85))\n'
mov=['bracket','legtop','leg','motor','tyre','flange','adapter','shaft','coupler','horn'];fix=['housing','tower','rail','servo','brg']
def run(job):
    k,pairs,a=job
    s=base+'\n_mk = box(1, 1, 1, at=(0, 0, 500))\n'
    for i,(p,q) in enumerate(pairs):
        m=f'_{p}' + (f' | move(0, 65, 0) | rot(0, 0, {a}) | move(0, -65, 0)' if a else '')
        s+=f'_m{i} = {m}\n_n{i} = _{q} | add(_mk)\nq{i} = _m{i} | add(_mk) | intersect(_n{i})\n'
    f=f't_c{k}.sculta';open(f,'w',encoding='utf8').write(s)
    o=subprocess.run(['node',S,'eval','--unit','mm',f],capture_output=True,text=True,encoding='utf8');o=o.stdout+o.stderr
    r=[]
    for i,(p,q) in enumerate(pairs):
        m=re.search(rf'- q{i}: .*?vol=([-\d.]+).*?bbox=(\S+)',o)
        if m is None: r.append((a,p,q,'NO RESULT'))
        elif abs(float(m[1])-1)>1: r.append((a,p,q,float(m[1]),m[2]))
    return r,(o if not re.search(r'- q0',o) else '')
jobs=[(0,list(itertools.combinations(mov,2))+list(itertools.product(mov,fix)),0),(1,list(itertools.combinations(fix,2)),0)]
jobs+=[(i+2,[x for x in itertools.product(mov[:7],fix)],a) for i,a in enumerate((-90,-60,-30,30,60,90))]
seen=set()
with cf.ThreadPoolExecutor(8) as e:
    for r,err in e.map(run,jobs):
        for x in r: print(x)
        if err and err not in seen: seen.add(err);print('ERR',err[:900])
