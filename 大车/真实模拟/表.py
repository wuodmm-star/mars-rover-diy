import json,glob,sys,os
tag=sys.argv[1] if len(sys.argv)>1 else ''
for f in sorted(glob.glob('结果_*%s.json'%tag),key=os.path.getmtime):
    if not tag and '#' in f: continue
    d=json.load(open(f,encoding='utf8'));pc=lambda q,n:' '.join('%s %d%%'%(k,v[0]*100) for k,v in list(q.items())[:n]);g={}
    for k,v in d['梁'].items(): k=k.rstrip('LR').rstrip('fr') if k[:2]!='后梁' else '后梁';g[k]=max(g.get(k,0),v[0])
    print('%s | 走 %s 转 %d t %.1f | 轮力 %s 陷 %d | 角 %s 顶 %s | %s | %s'%(d['name'],d['走了'],d['转了'],d['t'],d['最大轮力'],d['陷进沙里毫米'],list(d['最大转角'].values()),{k:v[0] for k,v in d['顶死扭矩牛米'].items()},' '.join('%s%d'%(k,v*100) for k,v in g.items()),pc(d['接头'],5)))
