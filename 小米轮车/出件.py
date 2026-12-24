import subprocess,re,sys,concurrent.futures as cf,importlib.util,os
sp=importlib.util.spec_from_file_location('v','整车.py');v=importlib.util.module_from_spec(sp);sp.loader.exec_module(v)
S=os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','node_modules','sculta-3d','bin','sculta.mjs')      # 在仓库最外层先运行 npm install sculta-3d
def ev(name,code,*a):
    f=f't_{name}.sculta';open(f,'w',encoding='utf8').write(code)
    r=subprocess.run(['node',S,'eval','--unit','mm',*a,f],capture_output=True,text=True,encoding='utf8');os.remove(f);return r.stdout+r.stderr
CN=dict(fixed='转向座_左前和右后',coup='舵机接头',wleg='腿',wmid='中轮座_左',wlid='中轮后盖',slid='腿后盖',bblock='关节轴承座',stopb='限位套',pclamp='主转轴夹座',bearing='车身轴承座',dbase='平衡杆底座',dtop='平衡杆压板',cam='双目相机架',post_long='电路板支柱_长',post_short='电路板支柱_短')
if __name__=='__main__':
    os.makedirs('打印文件',exist_ok=True)
    PRT={k:x for k,x in v.PR.items() if k!='post_short'}     # 短支柱从长支柱上锯
    PRT['fixedm']=v.PR['fixed']+' | scale(-1, 1, 1)';CN['fixedm']='转向座_右前和左后';PRT['wmidm']=v.PR['wmid']+' | scale(1, -1, 1)';CN['wmidm']='中轮座_右'
    def one(k):
        o=ev('p_'+k,f"print_x = {PRT[k]}\n",'--out',f'打印文件/{CN[k]}.stl');m=re.search(r'print_x: (.*)',o);return k,(m[1][:190] if m else o[:500])
    with cf.ThreadPoolExecutor(9) as e:
        for k,r in e.map(one,PRT): print(k,r)
