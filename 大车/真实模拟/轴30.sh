cd ~/rover_sim; export MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 DT=5e-4 KN=2e4 AXLE=.030 TAG=#轴30; P=~/anaconda3/envs/chrono_full/bin/python
while [ ! -f log/完成 ]; do sleep 1; done
for q in "掉下20厘米台阶" "碎石地20厘米" "错开的坎" "碎石地15厘米" "横着滑撞石坎 每秒1米"; do echo "timeout 400 $P 跑.py '$q' > 'log/$q轴30.txt' 2>&1"; done | xargs -d '\n' -P 6 -I{} sh -c '{}'
echo > log/完成3
