#!/bin/bash
W=/home/lab2439/Work/XXL
B=$W/repo/carla-autodrive-validation/ghost_pedestrian_v5c
LOG=/tmp/v5c_launch.log
: > $LOG
while true; do
  free=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1 | tr -d ' ')
  echo "$(date +%H:%M:%S) free=${free}MiB" >> $LOG
  if [ -n "$free" ] && [ "$free" -gt 17000 ]; then break; fi
  sleep 120
done
echo "GPU_FREE $(date)" >> $LOG
bash $B/scripts/run_v5c_batch.sh $B/configs/v5c_vad.csv 3 45 a 0 >> $LOG 2>&1
sleep 10
bash $B/scripts/run_v5c_batch.sh $B/configs/v5c_lead.csv 1 0 b 40 >> $LOG 2>&1
echo "LAUNCHED $(date)" >> $LOG
