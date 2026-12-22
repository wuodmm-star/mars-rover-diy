"""把车轮角的打印件重新导出到 打印文件/。"""
import subprocess,re,os
S='node_modules/sculta-3d/bin/sculta.mjs';src=open('零件.sculta',encoding='utf8').read()
for k,n in(('bracket','1_转动支架'),('legtop','1b_腿顶座')):
    f=f't_x{k}.sculta';open(f,'w',encoding='utf8').write(src+f'\nprint_x = _{k}\n')
    r=subprocess.run(['node',S,'eval','--unit','mm','--out',f'打印文件/{n}.stl',f],capture_output=True,text=True,encoding='utf8');os.remove(f);print(n,re.search(r'print_x: (.*)',r.stdout)[1][:150])
