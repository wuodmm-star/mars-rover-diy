"""一个车轮角：横电机（../../整车）和竖电机并排 -> 图/"""
import importlib.util,re,os,sys,subprocess
def load(d):
    c=os.getcwd();os.chdir(d);s=importlib.util.spec_from_file_location('o'+str(len(d)),'出件.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m);os.chdir(c);return m
def corner(o,cut=False):
    v=o.v;s=v.header();n=0
    for nm,e,m in v.groups()['bogie']:
        if nm[:2]!='f_' and not nm.startswith(('b_fc','b_vf')): continue
        if cut and nm=='f_leg': e+=' | cut(box(100, 300, 600, at=(310, 236, 200)))'
        s+=f"p{n} = {e} | mat(\"{m}\", color={v.MAT[m]})\n";n+=1
    return s
here=os.getcwd();a=load(os.path.join('..','旧版_横电机','整车'));b=load('.')
from concurrent.futures import ThreadPoolExecutor as T
J=[(a,'横电机',corner(a)),(b,'竖电机',corner(b))]
views=('back','iso')
def f(j):
    (o,n,s),w=j;return o.ev(f'k{n}{w}',s,'--scene','--render',f'图/角_{n}_{w}.png','--view',w,'--size','900')[:200]
with T(4) as e:
    for r in e.map(f,[(j,w) for j in J for w in views]): print(r.split('\n')[0])
print(b.ev('all',''.join(__import__('出图').scene(nopan=False)) if False else corner(b))[:60])
