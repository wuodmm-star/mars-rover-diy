cd ~/rover_sim; export MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 DT=5e-4 KN=2e4; P=~/anaconda3/envs/chrono_full/bin/python; rm -f log/累*
for q in 碎石地15厘米 碎石地20厘米 错开的坎 沿围栏走松沙 平地干沙; do echo "timeout 900 $P 疲劳.py $q > log/累$q.txt 2>&1"; done > /tmp/jobs_$$; sed -i 's/^\(.*沙.*\)$/DT=1e-3 \1/' /tmp/jobs_$$
echo "AXLE=.030 timeout 900 $P 疲劳.py 碎石地15厘米 > log/累轴30.txt 2>&1" >> /tmp/jobs_$$
cat /tmp/jobs_$$ | xargs -d '\n' -P 6 -I{} sh -c '{}'; echo > log/累完
