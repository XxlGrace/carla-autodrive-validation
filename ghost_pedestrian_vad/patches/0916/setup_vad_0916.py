#!/usr/bin/env python3
"""Port the ghost-pedestrian VAD stack to this machine / CARLA 0.9.16.

Idempotent: every edit is guarded by its own marker. Run with any python3.
"""
import io
import os
import shutil

ROOT = "/root/autodl-tmp/third_party"
B2D = os.path.join(ROOT, "bench2drive")
ZOO = os.path.join(ROOT, "bench2drive-zoo")
REPO = "/root/autodl-tmp/carla-autodrive-validation"
SCEN_SRC = os.path.join(REPO, "ghost_pedestrian_v4/scenarios/ghost_pedestrian_v4.py")

EVAL = os.path.join(B2D, "leaderboard/leaderboard/leaderboard_evaluator.py")
AGENT = os.path.join(ZOO, "team_code/vad_b2d_agent.py")
BG = os.path.join(B2D, "scenario_runner/srunner/scenarios/background_activity.py")
SCEN_DST = os.path.join(B2D, "scenario_runner/srunner/scenarios/ghost_pedestrian_v4.py")


def edit(path, marker, old, new, count=1):
    src = io.open(path, encoding="utf-8").read()
    if marker in src:
        print("skip (already patched):", os.path.basename(path), marker)
        return
    if old not in src:
        raise SystemExit("ANCHOR MISSING in %s for %s" % (path, marker))
    src = src.replace(old, new, count)
    io.open(path, "w", encoding="utf-8").write(src)
    print("patched", os.path.basename(path), "->", marker)


# ---------------------------------------------------------------- evaluator
edit(
    EVAL, "VAD_EXTERNAL_CARLA",
    '''        self.carla_path = os.environ["CARLA_ROOT"]
        args.port = find_free_port(args.port)
        cmd1 = f"{os.path.join(self.carla_path, 'CarlaUE4.sh')} -RenderOffScreen -nosound -carla-rpc-port={args.port} -graphicsadapter={args.gpu_rank}"
        self.server = subprocess.Popen(cmd1, shell=True, preexec_fn=os.setsid)
        print(cmd1, self.server.returncode, flush=True)
        atexit.register(os.killpg, self.server.pid, signal.SIGKILL)
        time.sleep(30)
''',
    '''        self.carla_path = os.environ["CARLA_ROOT"]
        if os.environ.get("VAD_EXTERNAL_CARLA"):  # VAD_EXTERNAL_CARLA
            print("VAD_EXTERNAL_CARLA: reusing CARLA on port %s" % args.port, flush=True)
            self.server = None
            time.sleep(3)
        else:
            args.port = find_free_port(args.port)
            cmd1 = f"{os.path.join(self.carla_path, 'CarlaUE4.sh')} -RenderOffScreen -nosound -carla-rpc-port={args.port} -graphicsadapter={args.gpu_rank}"
            self.server = subprocess.Popen(cmd1, shell=True, preexec_fn=os.setsid)
            print(cmd1, self.server.returncode, flush=True)
            atexit.register(os.killpg, self.server.pid, signal.SIGKILL)
            time.sleep(30)
''')

edit(
    EVAL, "VAD_EXTERNAL_CARLA",
    '''        if crashed:
            cmd2 = "ps -ef | grep '-graphicsadapter="+ str(args.gpu_rank) + "' | grep -v grep | awk '{print $2}' | xargs -r kill -9"
''',
    '''        if crashed and not os.environ.get("VAD_EXTERNAL_CARLA"):  # VAD_EXTERNAL_CARLA
            cmd2 = "ps -ef | grep '-graphicsadapter="+ str(args.gpu_rank) + "' | grep -v grep | awk '{print $2}' | xargs -r kill -9"
''')

# ------------------------------------------------------------------- agent
edit(
    AGENT, "VAD_SAVENAME",
    """        if IS_BENCH2DRIVE:
            self.save_name = path_to_conf_file.split('+')[-1]
        else:
            self.save_name = '_'.join(map(lambda x: '%02d' % x, (now.month, now.day, now.hour, now.minute, now.second)))
""",
    """        # VAD_SAVENAME: `now` is undefined on the non-Bench2Drive path
        self.save_name = path_to_conf_file.split('+')[-1]
""")

edit(
    AGENT, "VAD_USE_BEV",
    """        if IS_BENCH2DRIVE:
            sensors += [
""",
    """        if IS_BENCH2DRIVE and os.environ.get("VAD_USE_BEV", "") == "1":  # VAD_USE_BEV
            sensors += [
""")

edit(
    AGENT, "VAD_BEV_OPTIONAL",
    """        bev = cv2.cvtColor(input_data['bev'][1][:, :, :3], cv2.COLOR_BGR2RGB)
""",
    """        if 'bev' in input_data:  # VAD_BEV_OPTIONAL
            bev = cv2.cvtColor(input_data['bev'][1][:, :, :3], cv2.COLOR_BGR2RGB)
        else:
            bev = np.zeros((512, 512, 3), dtype=np.uint8)
""")

edit(
    AGENT, "VAD_ROADOPTION",
    """        command = tick_data['command_near']
        if command < 0:
""",
    """        command = tick_data['command_near']
        if hasattr(command, 'value'):  # VAD_ROADOPTION
            command = int(command.value)
        if command < 0:
""")

edit(
    AGENT, "VAD_TRACE_JSONL",
    """        self.prev_control = control
        
        if len(self.prev_control_cache)==10:
""",
    '''        _trace = os.environ.get("VAD_TRACE_JSONL")  # VAD_TRACE_JSONL
        if _trace:
            try:
                with open(_trace, "a") as _f:
                    _f.write(json.dumps({
                        "step": int(self.step),
                        "t": round(self.step / 20.0, 3),
                        "speed": round(float(tick_data["speed"]), 3),
                        "desired_speed": round(float(self.pid_metadata.get("desired_speed", -1.0)), 3),
                        "steer": round(float(control.steer), 3),
                        "throttle": round(float(control.throttle), 3),
                        "brake": round(float(control.brake), 3),
                        "plan_end": [round(float(v), 2) for v in out_truck[-1]],
                    }) + "\\n")
            except Exception:
                pass
        self.prev_control = control
        
        if len(self.prev_control_cache)==10:
''')

# ------------------------------------------- traffic manager 0.9.13 guards
src = io.open(BG, encoding="utf-8").read()
if "CARLA_TM_GUARD" not in src:
    import re
    pat = re.compile(r"^(\s*)self\._tm\.(\w+)\((.*)\)\s*$", re.M)

    def repl(m):
        indent, meth, args = m.group(1), m.group(2), m.group(3)
        return ("%sif hasattr(self._tm, \"%s\"):  # CARLA_TM_GUARD\n"
                "%s    self._tm.%s(%s)" % (indent, meth, indent, meth, args))

    new, n = pat.subn(repl, src)
    io.open(BG, "w", encoding="utf-8").write(new)
    print("patched TM calls:", n)

# --------------------------------------------------------------- scenario
shutil.copyfile(SCEN_SRC, SCEN_DST)
print("scenario copied ->", SCEN_DST)

os.makedirs("/root/autodl-tmp/vad_runs", exist_ok=True)
print("done")
