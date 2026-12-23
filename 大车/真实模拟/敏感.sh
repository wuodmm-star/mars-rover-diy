cd ~/rover_sim; export MKL_NUM_THREADS=1 OMP_NUM_THREADS=1; P=~/anaconda3/envs/chrono_full/bin/python
while [ ! -f log/完成 ]; do sleep 2; done
for q in "横着滑撞石坎 每秒0.5米" "横着滑撞石坎 每秒1米" "正面冲20厘米石头 每秒1米" "正面冲20厘米石头 每秒0.5米"; do for v in "DT=5e-4 TAG=#小步" "KN=2e4 TAG=#软胎" "KN=8e4 TAG=#硬胎" "WALL=3.0 TAG=#厚梁"; do echo "env $v timeout 300 $P 跑.py '$q' > 'log/$q$v.txt' 2>&1"; done; done | xargs -d '\n' -P 12 -I{} sh -c '{}'
echo done > log/完成2
