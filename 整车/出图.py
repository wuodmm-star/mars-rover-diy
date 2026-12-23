import re,concurrent.futures as cf,importlib.util,os
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
o=load('o','出件.py');v=o.v;os.makedirs('图',exist_ok=True)
def rot(px,pz,a): return f" | move({-px}, 0, {-pz}) | rot(0, {a}, 0) | move({px}, 0, {pz})" if a else ''
def scene(b=(0,0),roc=0,st=0,skip=(),nopan=True):
    s=v.header();n=0;y,ar=v.diff(roc);r=(roc,ar)
    for nm,x,m in v.linkage(roc): s+=f"p{n} = {x} | mat(\"{m}\", color={v.MAT[m]})\n";n+=1
    for side,sg in((0,1),(1,-1)):
        g=v.groups(st*sg)
        for k in g:
            if k=='body' and side: continue
            for nm,e,m in g[k]:
                if nm in skip or (nopan and nm.startswith('pan')): continue
                x=e
                if k=='bogie': x+=rot(v.BX,v.BZ,b[side])
                if k!='body': x+=rot(v.PX,v.PZ,r[side])
                if side and nm[2:] in('housing','tower','servo'): x=re.sub(r'^_(\w+)',r'_\1 | scale(-1, 1, 1)',x)
                if side: x+=" | scale(1, -1, 1)"
                s+=f"p{n}_{re.sub(r'\W','_',nm)} = {x} | mat(\"{m}\", color={v.MAT[m]})\n";n+=1
    return s
if __name__=='__main__':
    J=[('整车','iso',scene(nopan=False)),('里面','iso',scene()),('俯视','top',scene()),('侧视','right',scene()),('正面','front',scene()),('左侧抬轮','iso',scene(b=(-18,8),roc=10)),('只看车架悬挂','iso',scene(skip=[x+y for x in('f_','r_','m_') for y in('tyre',)]))]
    with cf.ThreadPoolExecutor(7) as e:
        for r in e.map(lambda j:o.ev('r_'+j[0],j[2],'--scene','--render',f'图/{j[0]}.png','--view',j[1],'--size','1200')[:160],J): print(r.split('\n')[0])
    # 重量
    import json
    t=o.ev('w','\n'.join([open('../车轮角/零件.sculta',encoding='utf8').read()]+[f"_{k} = {x}" for k,x in v.PR.items()]+[f"w_{k} = _{k}" for k in ['housing','tower','coupler']+list(v.PR)]))
    vol={m[1]:float(m[2]) for m in re.finditer(r'- w_(\w+): .*?vol=([\d.]+)',t)}
    q=dict(wleg=4,wmid=2,wlid=6,housing=4,tower=4,coupler=4,bblock=2,fork_out=2,fork_in=2,pclamp=2,bearing=2,dbase=1,dtop=1,cam=1,batt_tray=1,pc_plate=1,post_long=4,post_short=2,plug_a=6,plug_d=4,plug_r=2,plug_f=2,espacer=2,j_k=30,j_e=32)
    pr=sum(vol[k]*q[k] for k in q)*1.27e-6*.75
    L=sum(t[1]*t[2] for t in v.BT)/1000
    A=lambda q:abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(q,q[1:]+q[:1])))/2-716;AL=4*(A(v.eline(80))+A(v.eline(51)))*3*2.7e-6
    W={'打印件':pr,'车身方管':L*111*2.7e-3,'方管':sum(t[1]*t[2]-4.4*0 for t in v.TUBES)/1000*.30,'折角铝板':AL,'轮子':6*.5+.3,'电机':6*.39,'舵机':4*.06,'电脑':.7,'电池':.55,'面板PC':(2*.33*.155+2*.23*.155+.33*.224)*2*1.2+.33*.224*3*1.2,'电路板线材螺丝轴承':1.6,'相机等':.3}
    print({k:round(x,2) for k,x in W.items()},'合计',round(sum(W.values()),1),'公斤')
    print('车身管',[t[:3] for t in v.BT],round(L,2),'米；接头',round(sum(vol[k]*q[k] for k in q if k[:2]=='j_')*1.27e-6*.75,2),'公斤');print('方管',[t[:3] for t in v.TUBES],sum(t[1]*t[2] for t in v.TUBES)/1000,'米；撑块',round(sum(vol[k]*q[k] for k in q if k[:4]=='plug')*1.27e-6*.75,2),'公斤')
