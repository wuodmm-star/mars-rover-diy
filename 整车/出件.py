import subprocess,re,sys,concurrent.futures as cf,importlib.util,os
sp=importlib.util.spec_from_file_location('v','整车.py');v=importlib.util.module_from_spec(sp);sp.loader.exec_module(v)
S='node_modules/sculta-3d/bin/sculta.mjs'
def ev(name,code,*a):
    f=f't_{name}.sculta';open(f,'w',encoding='utf8').write(code)
    r=subprocess.run(['node',S,'eval','--unit','mm',*a,f],capture_output=True,text=True,encoding='utf8');os.remove(f);return r.stdout+r.stderr
CN=dict(fixed='转向固定座',coup='舵机连接套',wleg='整条腿_左前和右后',wmid='中轮腿',wlid='电机舱后盖',slid='舵机舱后盖',bblock='关节轴承座',fork_out='关节侧板_外',fork_in='关节侧板_内',pclamp='主转轴夹座',bearing='车身轴承座',dbase='平衡杆底座',dtop='平衡杆压板',cam='双目相机架',batt_tray='电池座',pc_plate='电脑托板',post_long='电路板支柱_长',post_short='电路板支柱_短',cap='电机防尘罩',plug_a='管内撑块_短',plug_d='管内撑块_折臂',plug_r='管内撑块_后梁前端',plug_f='管内撑块_前短梁',plug_l='管内撑块_立柱',espacer='前折角中间块',j_k='车身接头_撑块',j_e='车身接头_管端')
if __name__=='__main__':
    os.makedirs('打印文件',exist_ok=True)
    PRT={k:x for k,x in v.PR.items() if k not in('fork_in','plug_a','plug_d','plug_r','plug_f','post_short')}     # 内侧板=外侧板转半圈；撑块从长条上锯；短支柱从长支柱上锯
    PRT['wlegm']=v.PR['wleg']+' | scale(-1, 1, 1)';CN['wlegm']='整条腿_右前和左后'
    v.groups();PRT.update(v.jigs());CN.update(jig_a='打孔套1_斜梁车尾那头',jig_b='打孔套2_斜梁前头和下折臂',jig_c='打孔套3_后梁车尾那头',jig_d='打孔套4_后梁前头',jig_e='打孔套5_前短梁')
    PRT['bar_']=v.box(0,215,-v.PW/2,v.PW/2,-v.PW/2,v.PW/2);CN['bar_']='管内撑条_锯着用';CN['fork_out']='关节侧板'
    def one(k):
        o=ev('p_'+k,f"print_x = {PRT[k]}\n",'--out',f'打印文件/{CN[k]}.stl');m=re.search(r'print_x: (.*)',o);return k,(m[1][:190] if m else o[:500])
    with cf.ThreadPoolExecutor(9) as e:
        for k,r in e.map(one,PRT): print(k,r)
