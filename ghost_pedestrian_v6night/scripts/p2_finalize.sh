#!/bin/bash
set -uo pipefail
W=/home/lab2439/Work/XXL
R=$W/repo/carla-autodrive-validation/ghost_pedestrian_v6night
PY=$W/envs/vad/vad-b2d-310/bin/python
# wait until P1 screen workers finish
while screen -ls 2>/dev/null | grep -qE 'p2w[012]'; do sleep 30; done
sleep 5
echo "P2 workers finished $(date -Is)" > $W/v6p2_runs/state/finalize.log
# encode top/side videos for every finished run (20 fps, 640x360 -> mp4)
$PY - <<'PY'
import csv,json,os,subprocess
R="/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v6night"
W="/home/lab2439/Work/XXL/v6p2_runs"
rows=list(csv.DictReader(open(R+"/p2_mirror_audit/manifests/p2_all.csv")))
for m in rows:
    od=m["out_dir"]
    if not os.path.exists(od+"/summary.json"): continue
    try: s=json.load(open(od+"/summary.json"))
    except Exception: continue
    if s.get("status")!="final": continue
    for tag,out in (("top","video_top.mp4"),("side","video_side.mp4")):
        d=os.path.join(od,"frames",tag); mp=os.path.join(od,out)
        if os.path.isdir(d):
            pngs=sorted(f for f in os.listdir(d) if f.endswith(".png"))
            if pngs and (not os.path.exists(mp) or os.path.getsize(mp)==0):
                cmd=["ffmpeg","-y","-loglevel","error","-framerate","20","-pattern_type","glob","-i",d+"/*.png",
                     "-vf","scale=640:360","-c:v","libx264","-preset","veryfast","-crf","29",
                     "-pix_fmt","yuv420p","-movflags","+faststart",mp]
                subprocess.run(cmd,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
                print(m["run_id"],tag,"encoded",os.path.getsize(mp) if os.path.exists(mp) else 0,flush=True)
PY
echo "videos rc=$? $(date -Is)" >> $W/v6p2_runs/state/finalize.log
# restore frozen scenarios in both code trees
cp $W/v6p2_runs/state/vad_orig.py $W/code/bench2drive/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py
cp $W/v6p2_runs/state/lead_orig.py $W/code/lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py
sha256sum $W/code/bench2drive/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py $W/code/lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py > $R/p2_mirror_audit/results/scenario_sha_after.txt
cp $R/scripts/p2_analyze.py $R/p2_mirror_audit/scripts/p2_analyze.py
$PY $R/p2_mirror_audit/scripts/p2_analyze.py > $R/p2_mirror_audit/results/p2_analyze.log 2>&1
echo "analysis rc=$? $(date -Is)" >> $W/v6p2_runs/state/finalize.log
touch $R/p2_mirror_audit/results/P2_DONE
echo "P2 done $(date -Is)" >> $W/v6p2_runs/state/finalize.log
