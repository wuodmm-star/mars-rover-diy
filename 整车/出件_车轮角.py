import importlib.util,re
s=importlib.util.spec_from_file_location('o','出件.py');o=importlib.util.module_from_spec(s);s.loader.exec_module(o);src=open('../车轮角/零件.sculta',encoding='utf8').read()
for k,n in(('housing','2_轴承固定座'),('tower','3_舵机罩')): print(n,re.search(r'print_x: (.*)',o.ev('co'+k,src+f"\nprint_x = _{k}\n",'--out',f'../车轮角/打印文件/{n}.stl'))[1][:120])
