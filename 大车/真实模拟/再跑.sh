cd ~/rover_sim; export MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 DT=5e-4; P=~/anaconda3/envs/chrono_full/bin/python; rm -f 结果_*.json log/*
(timeout 100 $P 横推.py > log/横推.txt 2>&1) &
for q in "横着滑撞石坎 每秒0.5米" "横着滑撞石坎 每秒1米" "正面冲20厘米石头 每秒1米" "正面冲20厘米石头 每秒0.5米" "掉下20厘米台阶" "碎石地20厘米" "碎石地15厘米" "错开的坎" "原地转圈 轮子顶着石头" "原地转圈 硬地"; do echo "timeout 400 $P 跑.py '$q' > 'log/$q.txt' 2>&1"; done | xargs -d '\n' -P 11 -I{} sh -c '{}'
echo > log/完成
