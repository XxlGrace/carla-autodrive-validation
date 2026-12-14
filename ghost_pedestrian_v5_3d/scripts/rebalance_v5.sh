#!/bin/bash
B=/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5_3d
pkill -f "shard_a0.csv" 2>/dev/null
pkill -f "shard_a1.csv" 2>/dev/null
sleep 8
python3 $B/scripts/make_left.py
bash $B/scripts/run_v5_batch.sh $B/configs/v5_vad_left.csv 3 45 r 0
