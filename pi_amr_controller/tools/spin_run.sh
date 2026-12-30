#!/bin/bash
# usage: spin_run.sh TAG WZ [return]   (WZ 0.3 = CCW c1, -0.3 = CW c2). One 90 deg spin, lidar measures centre drift.
cd ~/tiv_ws/validation
source /opt/ros/humble/setup.bash; source ~/amr_nav/install/setup.bash; source ~/amr_nav_test/install/setup.bash
TAG=$1; WZ=$2; TS=$(date +%Y%m%d_%H%M%S); echo TS=$TS
setsid ros2 launch amr_lidar_bringup sick_tim_5xx.launch.py > lidar_${TAG}_$TS.log 2>&1 & LL=$!; LPG=$(ps -o pgid= $LL | tr -d " ")
setsid ros2 launch pi_amr_controller olayout_ekf_test.launch.py > ${TAG}_launch_$TS.log 2>&1 & LP=$!; PG=$(ps -o pgid= $LP | tr -d " ")
sleep 9
grep -o "rotate_vx_comp_abs=[-0-9.]*\|rotate_vy_comp=[-0-9.]*" ${TAG}_launch_$TS.log | tr "\n" " "; echo
timeout 20 python3 scan_pose.py snap ${TAG}_scan0_$TS.npy || echo "NO SCAN before"
setsid python3 ekf_rec2.py ${TAG}_rec_$TS.csv 17 > /dev/null 2>&1 & RP=$!
setsid bash -c "ros2 topic echo --csv /yaw_rate_loop/debug > ${TAG}_dbg_$TS.csv" & DP=$!
sleep 1
python3 spin_to_angle.py ${TAG}_$TS.csv $WZ 90 8 2>&1 | tail -1
timeout 20 python3 scan_pose.py snap ${TAG}_scan1_$TS.npy || echo "NO SCAN after"
if [ "${3:-}" = "return" ]; then G0=90; [ "${WZ:0:1}" = "-" ] && G0=-90; python3 center_return.py ${TAG}_scan0_$TS.npy $G0 1.5 3 2>&1 | grep -vE "^\[" ; fi
kill -TERM -$(ps -o pgid= $DP | tr -d " ") 2>/dev/null; wait $RP 2>/dev/null
kill -TERM -$PG -$LPG 2>/dev/null; sleep 3; pkill -f "sick_generic_caller.*sick_tim_5xx"
grep -E "telemetry" ${TAG}_launch_$TS.log | tail -1 | sed "s/.*telemetry/telemetry/"
python3 - <<P
import csv
t=[float(r[1]) for r in csv.reader(open("${TAG}_rec_$TS.csv")) if r and r[0]=="wheel"]
g=[b-a for a,b in zip(t,t[1:])]; print("wheel frames",len(t),"max gap %.3f s"%max(g))
P
G=90; [ "${WZ:0:1}" = "-" ] && G=-90
python3 scan_pose.py diff ${TAG}_scan0_$TS.npy ${TAG}_scan1_$TS.npy $G
