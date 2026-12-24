#!/bin/sh
# 摆放 -> 铜皮 -> 布线 -> 查接地 -> 印字。先跑过 gen_sch.py 并导出网表。会覆盖当前板子！
cd "$(dirname "$0")"; P=/f/kicard/bin/python.exe; mkdir -p ../route
export UR=270 GAP=0.45 UGAP=0.5 SEED=3 EARLY=C8-2,C9-2,R14-2,U3-8,U3-47,R7-2,U3-35,U3-23
$P place.py && $P zones.py && $P ar_dump.py && /d/anconda/python -X utf8 -u ar_route.py 30 && $P ar_write.py && $P stitch.py && $P 丝印.py
