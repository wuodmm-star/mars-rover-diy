cd ~/rover_sim; export MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 KN=2e4; P=~/anaconda3/envs/chrono_full/bin/python; rm -f log/补* 
for q in "框架 坎" "框架 碎石" "框架 台阶" "框架 石头" "停车 直5" "停车 直10" "停车 直20" "停车 叉10" "停车 叉15" "停车 叉20" "转向 坎" "转向 碎石" "转向 坡"; do echo "timeout 600 $P 补查.py $q > 'log/补$q.txt' 2>&1"; done | xargs -d '\n' -P 13 -I{} sh -c '{}'
echo > log/补完
