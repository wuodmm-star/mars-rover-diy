P=~/anaconda3/envs/chrono_full/bin/python; rm -f o_*.txt
r(){ n=$1; shift; (env MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 "$@" timeout 55 $P 查.py 2>&1 | tail -3 | head -2 | cut -c1-260 > o_$n.txt) & }
r 真拉杆 ROD=1; r LU ROD=1 SOL=lu; r 距离 ROD=0; r 落地 Z=.002; (MKL_NUM_THREADS=1 timeout 58 $P 验算.py > o_验算.txt 2>&1) & wait
for f in o_*.txt; do echo "== $f"; cut -c1-900 $f; done
