import os
os.chdir(os.path.dirname(os.path.abspath(__file__)))
t=open('拆开看_页面.html',encoding='utf8').read();open('火星车拆开看.html','w',encoding='utf8').write(t.replace('/*DATA*/',open('拆解数据.js',encoding='utf8').read()))
