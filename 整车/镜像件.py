import importlib.util,re
from concurrent.futures import ThreadPoolExecutor as T
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
o=load('o','出件.py');src=open('../车轮角/零件.sculta',encoding='utf8').read()
def one(a):
    k,n=a;r=o.ev('mir_'+k,(o.v.header() if k=='wmid' else src)+f"\nprint_x = _{k} | scale(1, -1, 1)\n",'--out',f'打印文件/{n}.stl');m=re.search(r'print_x: (.*)',r);return n,(m[1][:150] if m else r[:400])
if __name__=='__main__':
    for x in T(2).map(one,[('housing','右侧_轴承固定座'),('tower','右侧_舵机架'),('wmid','右侧_中轮腿')]): print(*x)
