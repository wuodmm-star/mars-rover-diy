cd ~/rover_sim; export MKL_NUM_THREADS=1 OMP_NUM_THREADS=1; P=~/anaconda3/envs/chrono_full/bin/python; mkdir -p log
$P -c "from 跑 import SC;print('\n'.join(SC))" | xargs -d '\n' -P ${NP:-9} -I{} sh -c 'timeout 1500 '$P' 跑.py "{}" > "log/{}'$TAG'.txt" 2>&1'
echo done > log/完成$TAG
