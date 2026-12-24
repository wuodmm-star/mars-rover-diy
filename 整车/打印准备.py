"""把打印件转成适合打印的朝向，按批次、数量分文件夹 -> 打印_直接切片/"""
import struct,os,re,shutil,numpy as np
H=os.path.dirname(os.path.abspath(__file__));A=os.path.join(H,'打印文件');C=os.path.join(H,'..','车轮角','打印文件')
def load(p):
    b=open(p,'rb').read()
    if b[:5]==b'solid' and b'facet' in b[:400]: v=np.array([list(map(float,m)) for m in re.findall(rb'vertex\s+(\S+)\s+(\S+)\s+(\S+)',b)])
    else:
        n=struct.unpack('<I',b[80:84])[0];v=np.frombuffer(b[84:84+50*n],np.dtype([('f','<12f4'),('a','<u2')]))['f'][:,3:].astype(float)
    return v.reshape(-1,3,3)
def cr(T): return np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0])
I=np.eye(3);X=np.array([[1,0,0],[0,0,-1],[0,1,0.]]);Y=np.array([[0,0,1],[0,1,0],[-1,0,0.]])
RS={'原样':I,'X90':X,'X180':X@X,'X270':X@X@X,'Y90':Y,'Y270':Y@Y@Y}
def score(T):
    n=cr(T);a=np.linalg.norm(n,axis=1);z=T[:,:,2];z0=z.min();nz=n[:,2]/np.maximum(a,1e-9)
    bed=(z.max(1)<z0+.05);base=a[bed].sum()/2;ov=a[(nz<-.72)&~bed].sum()/2
    return base,ov,T.reshape(-1,3).max(0)-T.reshape(-1,3).min(0)
def save(p,T):
    q=T.reshape(-1,3);T=T-[(q[:,0].min()+q[:,0].max())/2,(q[:,1].min()+q[:,1].max())/2,q[:,2].min()]
    r=np.zeros(len(T),np.dtype([('f','<12f4'),('a','<u2')]));r['f'][:,3:]=T.reshape(-1,9);n=cr(T);r['f'][:,:3]=n/np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-9)
    open(p,'wb').write(b'\0'*80+struct.pack('<I',len(T))+r.tobytes())
# 批次, 来源, 文件, 数量, 受力大(True=5层壁+25%填充), 指定朝向(None=自动)
L=[(1,A,'整条腿_左前和右后',1,1,'X90'),(1,A,'电机舱后盖',1,0,None),(1,A,'舵机舱后盖',1,0,None),(1,A,'转向固定座',1,1,None),(1,A,'舵机连接套',1,1,None),(1,A,'管内撑条_锯着用',1,1,None),(1,C,'5_轮子转接盘_仅试配',1,0,None),
(2,A,'整条腿_左前和右后',1,1,'X90'),(2,A,'整条腿_右前和左后',2,1,'X90'),(2,A,'电机舱后盖',5,0,None),(2,A,'舵机舱后盖',3,0,None),(2,A,'中轮腿',2,1,'X90'),(2,A,'转向固定座',3,1,None),(2,A,'舵机连接套',3,1,None),(2,A,'管内撑条_锯着用',4,1,None),(2,A,'前折角中间块',2,1,None),*[(2,A,q,1,0,None) for q in('打孔套1_斜梁车尾那头','打孔套2_斜梁前头和下折臂','打孔套3_后梁车尾那头','打孔套4_后梁前头','打孔套5_前短梁')],(2,A,'关节轴承座',2,1,None),(2,A,'关节侧板',4,1,None),(2,A,'主转轴夹座',2,1,None),
(3,A,'车身轴承座',2,1,None),(3,A,'平衡杆底座',1,1,None),(3,A,'平衡杆压板',1,1,None),(3,A,'双目相机架',1,0,'原样'),(3,A,'电路板支柱_长',6,0,None)]
# 重量：外壁按线宽 0.45 x 层数，里面按填充。结实 5 层 + 25%，普通 3 层 + 15%
def grams(T,s,old=False):
    V=abs(np.einsum('ij,ij->i',T[:,0],np.cross(T[:,1],T[:,2])).sum()/6000);A=np.linalg.norm(cr(T),axis=1).sum()/200
    w,f=((.225,.5) if s else (.135,.25)) if old else ((.225,.25) if s else (.135,.15));S=min(V,A*w*.9);return 1.27*(S+(V-S)*f)
B={1:'第1批_先试一个角',2:'第2批_悬挂和其余三个角',3:'第3批_车身'}
if __name__=='__main__':
    O=os.path.join(H,'打印_直接切片')
    if os.path.isdir(O): shutil.rmtree(O)
    tot={1:0,2:0,3:0}
    for b,src,n,q,s,o in L:
        T=load(os.path.join(src,n+'.stl'));vol=abs(np.einsum('ij,ij->i',T[:,0],np.cross(T[:,1],T[:,2])).sum()/6000)
        c={k:score(T@R.T) for k,R in RS.items()}
        k=o or min(c,key=lambda k:c[k][1]-.6*c[k][0]+(1e4 if c[k][0]<30 else 0)+c[k][2][2]*3)
        d=os.path.join(O,B[b]);os.makedirs(d,exist_ok=True)
        save(os.path.join(d,f"{re.sub('^[0-9]b?_','',n)}_打{q}个_{'结实' if s else '普通'}.stl"),T@RS[k].T)
        g=grams(T,s)*q;tot[b]+=g
        print(b,n,'x',q,k,'贴底%.1f 悬空%.1f'%(c[k][0]/100,c[k][1]/100),'高%.0f'%c[k][2][2],np.round(c[k][2][:2]),'%.0f克'%g,'| 其他',{j:(round(v[0]/100,1),round(v[1]/100,1),round(v[2][2])) for j,v in c.items() if j!=k})
    print('同样零件按以前的填充：',round(sum(grams(load(os.path.join(x[1],x[2]+'.stl')),x[4],True)*x[3] for x in L)))
    print({k:round(v) for k,v in tot.items()},'合计克',round(sum(tot.values())))
