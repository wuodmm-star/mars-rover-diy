import os
os.chdir(os.path.dirname(os.path.abspath(__file__)));r=lambda f:open(f,encoding='utf8').read()
open('火星车3D.html','w',encoding='utf8').write(r('页面.html').replace('/*DATA*/',r('模型数据.js')+r('模拟数据.js')))
