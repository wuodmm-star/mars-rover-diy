cd ~/rover_sim; export MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 DT=5e-4; P=~/anaconda3/envs/chrono_full/bin/python; mkdir -p 抗扭改前; mv 结果_*.json 抗扭改前/ 2>/dev/null; rm -f log/*
{ for q in "掉下20厘米台阶" "碎石地20厘米" "错开的坎" "碎石地15厘米"; do echo "KN=2e4 timeout 500 $P 跑.py '$q' > 'log/$q.txt' 2>&1"; echo "KN=2e4 SPD=.6 TAG=#慢 timeout 700 $P 跑.py '$q' > 'log/$q慢.txt' 2>&1"; done
for q in "横着滑撞石坎 每秒0.5米" "横着滑撞石坎 每秒1米" "正面冲20厘米石头 每秒1米" "正面冲20厘米石头 每秒0.5米"; do echo "KN=2e4 timeout 400 $P 跑.py '$q' > 'log/$q.txt' 2>&1"; done
for q in "沿围栏走松沙" "松沙原地转圈" "沙坡20度" "平地松沙"; do echo "DT=1e-3 timeout 500 $P 跑.py '$q' > 'log/$q.txt' 2>&1"; done; } | xargs -d '\n' -P 13 -I{} sh -c '{}'
echo > log/完成
