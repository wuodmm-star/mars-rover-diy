cd ~/rover_sim; export MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 DT=5e-4 KN=2e4; P=~/anaconda3/envs/chrono_full/bin/python
while [ ! -f log/完成3 ]; do sleep 1; done
for q in "掉下20厘米台阶" "碎石地20厘米" "错开的坎" "碎石地15厘米"; do echo "SPD=.6 TAG=#慢 timeout 900 $P 跑.py '$q' > 'log/$q慢.txt' 2>&1"; echo "SPD=.6 AXLE=.030 TAG=#慢轴30 timeout 900 $P 跑.py '$q' > 'log/$q慢30.txt' 2>&1"; done | xargs -d '\n' -P 8 -I{} sh -c '{}'
echo > log/完成4
