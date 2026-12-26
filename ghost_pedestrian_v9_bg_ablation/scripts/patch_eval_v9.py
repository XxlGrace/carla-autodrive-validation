#!/usr/bin/env python3
"""Apply the V9 --background-mode switch to an independent evaluator copy.

Reads pristine evaluator files from /home/breddy/v9work/orig and writes patched
files to /home/breddy/v9work/patched preserving the relative layout expected by
the server deployment. Default mode keeps original behaviour.
"""
import os, shutil, sys

SRC = "/home/breddy/v9work/orig"
DST = "/home/breddy/v9work/patched"

HELPER_BG = '''
def _v9_bg_mode():
    """Return the V9 background vehicle mode for this process."""
    return os.environ.get("V9_BACKGROUND_MODE", "default").strip().lower() or "default"


def _v9_audit_event(event, **fields):
    """Append one JSON audit event when V9_AUDIT_DIR is set (never changes simulation)."""
    audit_dir = os.environ.get("V9_AUDIT_DIR", "")
    if not audit_dir:
        return
    try:
        os.makedirs(audit_dir, exist_ok=True)
        rec = {"event": event}
        rec.update(fields)
        with open(os.path.join(audit_dir, "v9_bg_events.jsonl"), "a") as fh:
            fh.write(json.dumps(rec, sort_keys=True) + "\\n")
    except Exception:
        pass
'''

HELPER_EVAL = '''
def _v9_write_eval_meta(arguments, phase="start"):
    """Record the switch argument and absolute loaded module paths for V9 audit."""
    import json as _json
    import sys as _sys
    audit_dir = os.environ.get("V9_AUDIT_DIR", "")
    if not audit_dir:
        return
    try:
        os.makedirs(audit_dir, exist_ok=True)
        mods = {}
        for _name in ("leaderboard.scenarios.route_scenario",
                      "leaderboard.scenarios.scenario_manager",
                      "srunner.scenarios.background_activity",
                      "srunner.scenarios.ghost_pedestrian_v12"):
            _m = _sys.modules.get(_name)
            mods[_name] = getattr(_m, "__file__", None)
        rec = {
            "phase": phase,
            "background_mode_arg": getattr(arguments, "background_mode", None),
            "background_mode_env": os.environ.get("V9_BACKGROUND_MODE"),
            "python": _sys.executable,
            "cwd": os.getcwd(),
            "evaluator_script": os.path.abspath(__file__),
            "modules": mods,
            "routes": getattr(arguments, "routes", None),
            "port": getattr(arguments, "port", None),
            "traffic_manager_port": getattr(arguments, "traffic_manager_port", None),
            "traffic_manager_seed": getattr(arguments, "traffic_manager_seed", None),
            "checkpoint": getattr(arguments, "checkpoint", None),
        }
        with open(os.path.join(audit_dir, "v9_eval_meta.json"), "w") as fh:
            _json.dump(rec, fh, indent=2)
    except Exception:
        pass
'''


def patch_evaluator(text, lead=False):
    # add CLI switch
    if lead:
        anchor = "    parser.add_argument(\n        '--routes', required=True,\n"
    else:
        anchor = "    parser.add_argument('--routes', required=True,\n"
    assert anchor in text, "evaluator anchor missing"
    arg = ("    parser.add_argument('--background-mode', choices=['default', 'off'], default='default',\n"
           "                        help='V9 background vehicle switch: default or off')\n")
    text = text.replace(anchor, arg + anchor, 1)
    # insert helper before main
    anchor_main = "\ndef main():\n"
    assert anchor_main in text
    text = text.replace(anchor_main, HELPER_EVAL + anchor_main, 1)
    # set env + write meta after parse_args
    anchor_parse = "    arguments = parser.parse_args()\n"
    assert anchor_parse in text
    repl = (anchor_parse +
            "    os.environ['V9_BACKGROUND_MODE'] = arguments.background_mode\n"
            "    _v9_write_eval_meta(arguments, 'start')\n")
    text = text.replace(anchor_parse, repl, 1)
    return text


def patch_route_scenario(text):
    # helper import + definitions
    anchor_imp = "import leaderboard.utils.parked_vehicles as parked_vehicles\n"
    assert anchor_imp in text
    if "\nimport json\n" not in text:
        text = text.replace("import os\n", "import json\nimport os\n", 1)
    text = text.replace(anchor_imp, anchor_imp + HELPER_BG, 1)
    # create_behavior conditional
    old_line = "        behavior.add_child(BackgroundBehavior(self.ego_vehicles[0], self.route, name=\"BackgroundActivity\"))\n"
    assert text.count(old_line) == 1, "background child line count %d" % text.count(old_line)
    new_block = (
        "        # V9 background switch: off skips the entire dynamic vehicle generator, not autopilot only.\n"
        "        _v9_mode = _v9_bg_mode()\n"
        "        _v9_audit_event(\n"
        "            \"route_create_behavior\", background_mode=_v9_mode,\n"
        "            route_scenario_module=os.path.abspath(__file__),\n"
        "            background_activity_module=getattr(\n"
        "                sys.modules.get(\"srunner.scenarios.background_activity\"), \"__file__\", None))\n"
        "        if _v9_mode != \"off\":\n"
        "            behavior.add_child(BackgroundBehavior(self.ego_vehicles[0], self.route, name=\"BackgroundActivity\"))\n"
        "            _v9_audit_event(\"background_behavior_added\", background_mode=_v9_mode)\n"
        "        else:\n"
        "            _v9_audit_event(\"background_behavior_skipped\", background_mode=_v9_mode)\n"
    )
    text = text.replace(old_line, new_block, 1)
    # spawn_parked_vehicles guard after docstring
    anchor_spawn = "    def spawn_parked_vehicles(self, ego_vehicle, max_scenario_distance=10):\n        \"\"\"Spawn parked vehicles.\"\"\"\n"
    assert text.count(anchor_spawn) == 1, text.count(anchor_spawn)
    guard = (
        "        if _v9_bg_mode() == \"off\":\n"
        "            if not getattr(self, \"_v9_parked_off_logged\", False):\n"
        "                self._v9_parked_off_logged = True\n"
        "                _v9_audit_event(\"parked_spawn_skipped\", background_mode=\"off\",\n"
        "                                route_scenario_module=os.path.abspath(__file__))\n"
        "            return\n"
        "        if not getattr(self, \"_v9_parked_on_logged\", False):\n"
        "            self._v9_parked_on_logged = True\n"
        "            _v9_audit_event(\"parked_spawn_call_default\", background_mode=\"default\",\n"
        "                            available_slots=len(self.available_parking_locations),\n"
        "                            route_scenario_module=os.path.abspath(__file__))\n"
    )
    text = text.replace(anchor_spawn, anchor_spawn + guard, 1)
    # log parked spawn outcomes
    anchor_append = (
        "        # Add the actors to _parked_ids\n"
        "        for response in CarlaDataProvider.get_client().apply_batch_sync(new_parked_vehicles):\n"
        "            if not response.error:\n"
        "                self._parked_ids.append(response.actor_id)\n"
    )
    assert anchor_append in text
    repl_append = (
        "        # Add the actors to _parked_ids\n"
        "        _v9_before_parked = len(self._parked_ids)\n"
        "        for response in CarlaDataProvider.get_client().apply_batch_sync(new_parked_vehicles):\n"
        "            if not response.error:\n"
        "                self._parked_ids.append(response.actor_id)\n"
        "        _v9_new_ids = self._parked_ids[_v9_before_parked:]\n"
        "        if _v9_new_ids:\n"
        "            _v9_audit_event(\"parked_spawned\", background_mode=\"default\",\n"
        "                            requested=len(new_parked_vehicles), spawned=len(_v9_new_ids),\n"
        "                            new_ids=_v9_new_ids, total_parked=len(self._parked_ids),\n"
        "                            route_scenario_module=os.path.abspath(__file__))\n"
        "        elif new_parked_vehicles:\n"
        "            _v9_audit_event(\"parked_spawn_failed\", background_mode=\"default\",\n"
        "                            requested=len(new_parked_vehicles), spawned=0,\n"
        "                            route_scenario_module=os.path.abspath(__file__))\n"
    )
    text = text.replace(anchor_append, repl_append, 1)
    return text


def patch_scenario_manager(text):
    if "\nimport json\n" not in text:
        text = text.replace("import sys\n", "import json\nimport os\nimport sys\n", 1)
    elif "\nimport os\n" not in text:
        text = text.replace("import json\n", "import json\nimport os\n", 1)
    anchor = "from leaderboard.utils.result_writer import ResultOutputProvider\n"
    assert anchor in text
    text = text.replace(anchor, anchor + HELPER_BG, 1)
    old_loop = (
        "        while self._running:\n"
        "            self.scenario.build_scenarios(self.ego_vehicles[0], debug=debug)\n"
        "            self.scenario.spawn_parked_vehicles(self.ego_vehicles[0])\n"
        "            time.sleep(1)\n"
    )
    assert old_loop in text
    new_loop = (
        "        while self._running:\n"
        "            self.scenario.build_scenarios(self.ego_vehicles[0], debug=debug)\n"
        "            if _v9_bg_mode() != \"off\":\n"
        "                self.scenario.spawn_parked_vehicles(self.ego_vehicles[0])\n"
        "            else:\n"
        "                if not getattr(self, \"_v9_parked_loop_off_logged\", False):\n"
        "                    self._v9_parked_loop_off_logged = True\n"
        "                    _v9_audit_event(\"parked_spawn_loop_skipped\", background_mode=\"off\",\n"
        "                                    scenario_manager_module=os.path.abspath(__file__))\n"
        "            time.sleep(1)\n"
    )
    text = text.replace(old_loop, new_loop, 1)
    return text


def patch_background_activity(text):
    if "\nimport json\n" not in text:
        text = text.replace("import carla\n", "import json\nimport os\nimport carla\n", 1)
    anchor = "JUNCTION_ENTRY = 'entry'\n"
    assert anchor in text
    text = text.replace(anchor, HELPER_BG + "\n" + anchor, 1)
    # guard initialise
    old_init = "    def initialise(self):\n        \"\"\"Creates the background activity actors. Pressuposes that the ego is at a road\"\"\"\n"
    assert text.count(old_init) == 1
    new_init = old_init + (
        "        if _v9_bg_mode() == \"off\":\n"
        "            _v9_audit_event(\"background_initialise_blocked\", background_mode=\"off\",\n"
        "                            module=os.path.abspath(__file__))\n"
        "            return\n"
    )
    text = text.replace(old_init, new_init, 1)
    # guard update
    old_update = "    def update(self):\n        prev_ego_index = self._route_index\n"
    assert text.count(old_update) == 1
    new_update = (
        "    def update(self):\n"
        "        if _v9_bg_mode() == \"off\":\n"
        "            if not getattr(self, \"_v9_update_blocked_logged\", False):\n"
        "                self._v9_update_blocked_logged = True\n"
        "                _v9_audit_event(\"background_update_blocked\", background_mode=\"off\",\n"
        "                                module=os.path.abspath(__file__))\n"
        "            return py_trees.common.Status.RUNNING\n"
        "        prev_ego_index = self._route_index\n"
    )
    text = text.replace(old_update, new_update, 1)
    # guard spawn methods
    old_spawn_actor = "    def _spawn_actor(self, spawn_wp, ego_dist=0):\n        \"\"\"Spawns an actor\"\"\"\n"
    assert text.count(old_spawn_actor) == 1
    text = text.replace(old_spawn_actor, old_spawn_actor + (
        "        if _v9_bg_mode() == \"off\":\n"
        "            _v9_audit_event(\"background_spawn_blocked\", method=\"_spawn_actor\",\n"
        "                            module=os.path.abspath(__file__))\n"
        "            return None\n"
    ), 1)
    old_spawn_actors = "    def _spawn_actors(self, spawn_wps, ego_dist=0):\n        \"\"\"Spawns several actors in batch\"\"\"\n"
    assert text.count(old_spawn_actors) == 1
    text = text.replace(old_spawn_actors, old_spawn_actors + (
        "        if _v9_bg_mode() == \"off\":\n"
        "            _v9_audit_event(\"background_spawn_blocked\", method=\"_spawn_actors\",\n"
        "                            module=os.path.abspath(__file__))\n"
        "            return []\n"
    ), 1)
    old_spawn_source = "    def _spawn_source_actor(self, source, ego_dist=20):\n        \"\"\"Given a source, spawns an actor at that source\"\"\"\n"
    assert text.count(old_spawn_source) == 1
    text = text.replace(old_spawn_source, old_spawn_source + (
        "        if _v9_bg_mode() == \"off\":\n"
        "            _v9_audit_event(\"background_spawn_blocked\", method=\"_spawn_source_actor\",\n"
        "                            module=os.path.abspath(__file__))\n"
        "            return None\n"
    ), 1)
    # log successful spawns in _spawn_actor
    old_actor_ret = (
        "        if not actor:\n"
        "            return actor\n"
        "        self._initialise_actor(actor)\n"
        "        return actor\n\n"
        "    def _spawn_actors"
    )
    assert text.count(old_actor_ret) == 1
    new_actor_ret = (
        "        if not actor:\n"
        "            return actor\n"
        "        self._initialise_actor(actor)\n"
        "        _v9_audit_event(\"background_dynamic_spawn\", method=\"_spawn_actor\",\n"
        "                        count=1, ids=[actor.id], module=os.path.abspath(__file__))\n"
        "        return actor\n\n"
        "    def _spawn_actors"
    )
    text = text.replace(old_actor_ret, new_actor_ret, 1)
    # log batch spawns
    old_batch_ret = (
        "        if not actors:\n"
        "            return actors\n\n"
        "        for actor in actors:\n"
        "            self._initialise_actor(actor)\n\n"
        "        return actors\n"
    )
    assert text.count(old_batch_ret) == 1
    new_batch_ret = (
        "        if not actors:\n"
        "            return actors\n\n"
        "        for actor in actors:\n"
        "            self._initialise_actor(actor)\n"
        "        _v9_audit_event(\"background_dynamic_spawn\", method=\"_spawn_actors\",\n"
        "                        count=len(actors), ids=[actor.id for actor in actors],\n"
        "                        module=os.path.abspath(__file__))\n\n"
        "        return actors\n"
    )
    text = text.replace(old_batch_ret, new_batch_ret, 1)
    # log source spawn
    old_source_ret = (
        "        if not actor:\n"
        "            return actor\n\n"
        "        self._initialise_actor(actor)\n"
        "        return actor\n"
    )
    assert text.count(old_source_ret) == 1, text.count(old_source_ret)
    new_source_ret = (
        "        if not actor:\n"
        "            return actor\n\n"
        "        self._initialise_actor(actor)\n"
        "        _v9_audit_event(\"background_dynamic_spawn\", method=\"_spawn_source_actor\",\n"
        "                        count=1, ids=[actor.id], module=os.path.abspath(__file__))\n"
        "        return actor\n"
    )
    text = text.replace(old_source_ret, new_source_ret, 1)
    return text


def patch_lead_main(text):
    anchor = "    # CARLA settings\n    parser.add_argument(\"--port\", type=int, default=2000, help=\"CARLA server port\")\n"
    assert anchor in text
    arg = (
        "    parser.add_argument(\n"
        "        \"--background-mode\",\n"
        "        type=str,\n"
        "        choices=[\"default\", \"off\"],\n"
        "        default=\"default\",\n"
        "        help=\"V9 background vehicle switch passed to the evaluator\",\n"
        "    )\n"
    )
    text = text.replace(anchor, arg + anchor, 1)
    old_cmd = "            \"--timeout\",\n            str(self.args.timeout),\n        ]\n"
    assert old_cmd in text
    new_cmd = (
        "            \"--timeout\",\n"
        "            str(self.args.timeout),\n"
        "            \"--background-mode\",\n"
        "            str(self.args.background_mode),\n"
        "        ]\n"
    )
    text = text.replace(old_cmd, new_cmd, 1)
    return text


FILES = [
    ("vad_leaderboard/leaderboard_evaluator.py", lambda t: patch_evaluator(t, lead=False)),
    ("vad_leaderboard/route_scenario.py", patch_route_scenario),
    ("vad_leaderboard/scenario_manager.py", patch_scenario_manager),
    ("vad_scenario_runner/background_activity.py", patch_background_activity),
    ("lead_leaderboard/leaderboard_evaluator.py", lambda t: patch_evaluator(t, lead=True)),
    ("lead_leaderboard/route_scenario.py", patch_route_scenario),
    ("lead_leaderboard/scenario_manager.py", patch_scenario_manager),
    ("lead_scenario_runner/background_activity.py", patch_background_activity),
    ("lead_src/__main__.py", patch_lead_main),
]

if __name__ == "__main__":
    if os.path.exists(DST):
        shutil.rmtree(DST)
    for rel, fn in FILES:
        src = os.path.join(SRC, rel)
        dst = os.path.join(DST, rel)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(src) as f:
            text = f.read()
        out = fn(text)
        with open(dst, "w") as f:
            f.write(out)
        print("patched", rel, len(text), "->", len(out))
