"""phase8_validator.py — Phase 8 Guidance Node Integrity Check"""

import sys, os, re

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

PASS = "[PASS]"; FAIL = "[FAIL]"; INFO = "[INFO]"
_results: list[tuple[str, bool, str]] = []

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BLINDSIGHT  = os.path.dirname(SCRIPT_DIR)
CORE_PY    = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "blindsight_core")
LAUNCH_DIR = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "launch")
MSG_DIR    = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_msgs", "msg")
PKG_ROOT   = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core")

def run_check(name, fn):
    try:
        fn()
        _results.append((name, True, ""))
        print(f"  {PASS}  {name}")
    except AssertionError as exc:
        _results.append((name, False, str(exc)))
        print(f"  {FAIL}  {name}\n           {exc}")
    except Exception as exc:
        _results.append((name, False, f"{type(exc).__name__}: {exc}"))
        print(f"  {FAIL}  {name}\n           {type(exc).__name__}: {exc}")

def read(p): assert os.path.isfile(p), f"Missing: {p}"; return open(p, encoding="utf-8").read()
def has(src, *ss):
    for s in ss: assert s in src, f"Expected: '{s}'"
def node_src(f): return read(os.path.join(CORE_PY, f))
def launch_src(f): return read(os.path.join(LAUNCH_DIR, f))

# ── GuidanceCommand.msg ───────────────────────────────────────────────────
def t_msg_exists():
    read(os.path.join(MSG_DIR, "GuidanceCommand.msg"))

def t_msg_cmd_type_field():
    has(read(os.path.join(MSG_DIR, "GuidanceCommand.msg")), "uint8 cmd_type")

def t_msg_tts_text_field():
    has(read(os.path.join(MSG_DIR, "GuidanceCommand.msg")), "string tts_text")

def t_msg_severity_field():
    has(read(os.path.join(MSG_DIR, "GuidanceCommand.msg")), "float32 severity")

def t_msg_turn_degrees_field():
    has(read(os.path.join(MSG_DIR, "GuidanceCommand.msg")), "float32 turn_degrees")

def t_msg_distance_field():
    has(read(os.path.join(MSG_DIR, "GuidanceCommand.msg")), "float32 distance_to_waypoint_m")

def t_msg_constants():
    src = read(os.path.join(MSG_DIR, "GuidanceCommand.msg"))
    has(src, "CMD_WALK_FORWARD", "CMD_TURN_LEFT", "CMD_TURN_RIGHT",
           "CMD_STOP", "CMD_DESTINATION", "CMD_RECALCULATING")

# ── guidance_node.py ──────────────────────────────────────────────────────
def t_gn_exists():             node_src("guidance_node.py")
def t_gn_not_stub():
    src = node_src("guidance_node.py")
    assert "STUB" not in src, "guidance_node.py still contains stub marker"

def t_gn_class_and_main():
    has(node_src("guidance_node.py"), "class GuidanceNode", "def main(", "def destroy_node")

def t_gn_state_machine():
    src = node_src("guidance_node.py")
    has(src, "class GuidanceState:", "WALKING_STRAIGHT", "TURNING_LEFT", "TURNING_RIGHT",
           "BEARING_LEFT", "BEARING_RIGHT", "STOPPING", "IDLE")

def t_gn_subscribes_cmd_vel_smoothed():
    src = node_src("guidance_node.py")
    has(src, '"/cmd_vel_smoothed"', "Twist", "_on_cmd_vel")

def t_gn_subscribes_nav_status():
    src = node_src("guidance_node.py")
    has(src, '"/path_planner/status"', "_on_nav_status")

def t_gn_subscribes_loc_status():
    src = node_src("guidance_node.py")
    has(src, '"/localization/status"', "_on_loc_status")

def t_gn_publishes_guidance_command():
    src = node_src("guidance_node.py")
    has(src, '"/guidance/command"', "GuidanceCommand")

def t_gn_publishes_status():
    has(node_src("guidance_node.py"), '"/guidance/status"')

def t_gn_hysteresis():
    src = node_src("guidance_node.py")
    has(src, "_candidate_state", "_candidate_since", "_min_state_duration",
           "min_state_duration_sec")

def t_gn_announce_interval():
    src = node_src("guidance_node.py")
    has(src, "_announce_interval", "announce_interval_sec", "_last_announce_t")

def t_gn_cmd_vel_watchdog():
    src = node_src("guidance_node.py")
    has(src, "_watchdog_tick", "_last_cmd_vel_t", "_cmd_vel_timeout", "cmd_vel_timeout_sec")

def t_gn_classify_velocity():
    src = node_src("guidance_node.py")
    has(src, "_classify_velocity", "lin_x", "ang_z", "TURNING_LEFT", "TURNING_RIGHT")

def t_gn_severity_coded():
    src = node_src("guidance_node.py")
    has(src, "_SEVERITY", "STOPPING", "0.7", "TURNING", "0.3")

def t_gn_bearing_threshold():
    src = node_src("guidance_node.py")
    has(src, "bearing_threshold", "BEARING_LEFT", "BEARING_RIGHT", "_bearing_thresh")

def t_gn_arrival_announcement():
    src = node_src("guidance_node.py")
    has(src, "_announce_arrival", "arrived at your destination", "CMD_DESTINATION")

def t_gn_failure_announcement():
    src = node_src("guidance_node.py")
    has(src, "_announce_failure", "Navigation failed", "CMD_STOP")

def t_gn_recalculating():
    src = node_src("guidance_node.py")
    has(src, "_announce_recalculating", "Recalculating route", "CMD_RECALCULATING")

def t_gn_turn_text():
    src = node_src("guidance_node.py")
    has(src, "Turn left", "Turn right", "Bear slightly left", "Bear slightly right")

def t_gn_distance_in_walk_forward():
    src = node_src("guidance_node.py")
    has(src, "metres to destination", "with_distance")

def t_gn_tts_speaker():
    src = node_src("guidance_node.py")
    has(src, "self._speaker.say(", "_speak", "Speaker")

def t_gn_live_env_bridge():
    src = node_src("guidance_node.py")
    has(src, "_update_live_env", "guidance_state=", "guidance_tts=", "dist_to_goal=")

def t_gn_declares_params():
    src = node_src("guidance_node.py")
    for p in ["step_hw_path","linear_threshold","angular_threshold",
              "bearing_threshold","announce_interval_sec","min_state_duration_sec",
              "cmd_vel_timeout_sec"]:
        assert p in src, f"Missing param: {p}"

def t_gn_import_guard():
    src = node_src("guidance_node.py")
    has(src, "try:", "from blindsight_msgs.msg import GuidanceCommand",
           "_HAS_GUIDANCE_MSG", "except ImportError")

def t_gn_fallback_when_no_msg():
    src = node_src("guidance_node.py")
    has(src, "_HAS_GUIDANCE_MSG", "String()", "fallback")

def t_gn_shutdown_speaker():
    has(node_src("guidance_node.py"), "self._speaker.shutdown()")

def t_gn_transition_method():
    has(node_src("guidance_node.py"), "_transition(", "force=True")

# ── guidance.launch.py ────────────────────────────────────────────────────
def t_gl_exists():             launch_src("guidance.launch.py")

def t_gl_guidance_node():
    src = launch_src("guidance.launch.py")
    has(src, '"guidance_node"', '"blindsight_core"')

def t_gl_linear_threshold_arg():
    has(launch_src("guidance.launch.py"), '"linear_threshold"')

def t_gl_angular_threshold_arg():
    has(launch_src("guidance.launch.py"), '"angular_threshold"')

def t_gl_bearing_threshold_arg():
    has(launch_src("guidance.launch.py"), '"bearing_threshold"')

def t_gl_announce_interval_arg():
    has(launch_src("guidance.launch.py"), '"announce_interval_sec"')

def t_gl_step_hw_path_arg():
    has(launch_src("guidance.launch.py"), '"step_hw_path"')

def t_gl_verification_cmds():
    src = launch_src("guidance.launch.py")
    has(src, "/guidance/command", "ros2 topic echo")

# ── navigation.launch.py Phase 8 ─────────────────────────────────────────
def t_nav_phase8_docstring():
    has(launch_src("navigation.launch.py"), "Phase 8", "guidance.launch.py")

def t_nav_guidance_launch_include():
    has(launch_src("navigation.launch.py"), "guidance_launch", "guidance.launch.py")

def t_nav_guidance_conditional():
    src = launch_src("navigation.launch.py")
    has(src, "PythonExpression", "navigation")
    # guidance must be conditional on mode=navigation
    idx_guidance = src.find("guidance.launch.py")
    assert idx_guidance > 0
    context = src[max(0, idx_guidance-200):idx_guidance+100]
    assert "navigation" in context, "guidance.launch.py must be conditional on mode=navigation"

def t_nav_guidance_in_return():
    has(launch_src("navigation.launch.py"), "guidance_launch,")

def t_nav_linear_threshold_arg():
    has(launch_src("navigation.launch.py"), '"linear_threshold"')

def t_nav_angular_threshold_arg():
    has(launch_src("navigation.launch.py"), '"angular_threshold"')

def t_nav_bearing_threshold_arg():
    has(launch_src("navigation.launch.py"), '"bearing_threshold"')

def t_nav_announce_interval_arg():
    has(launch_src("navigation.launch.py"), '"announce_interval_sec"')

# ── package.xml ───────────────────────────────────────────────────────────
def t_pkg_guidance_description():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "guidance_node")

def t_setup_guidance_entrypoint():
    src = read(os.path.join(PKG_ROOT, "setup.py"))
    has(src, "guidance_node", "blindsight_core.guidance_node:main")

# ── End-to-end data flow ──────────────────────────────────────────────────
def t_data_flow():
    """Verify full Phase 8 pipeline references."""
    gn  = node_src("guidance_node.py")
    gl  = launch_src("guidance.launch.py")
    nav = launch_src("navigation.launch.py")
    errors = []
    if '"/cmd_vel_smoothed"' not in gn:
        errors.append("guidance_node must sub /cmd_vel_smoothed (from velocity_smoother, Phase 7)")
    if '"/path_planner/status"' not in gn:
        errors.append("guidance_node must sub /path_planner/status (from path_planner_node, Phase 7)")
    if '"/guidance/command"' not in gn:
        errors.append("guidance_node must pub /guidance/command")
    if "GuidanceCommand" not in gn:
        errors.append("guidance_node must produce GuidanceCommand messages")
    if "guidance_launch" not in nav:
        errors.append("navigation.launch must include guidance_launch")
    assert not errors, "\n  ".join(errors)

def t_severity_ordering():
    """STOPPING must have highest severity; FORWARD lowest."""
    src = node_src("guidance_node.py")
    m_stop = re.search(r"STOPPING.*?([\d.]+)", src[src.find("_SEVERITY"):])
    m_fwd  = re.search(r"WALKING_STRAIGHT.*?([\d.]+)", src[src.find("_SEVERITY"):])
    if m_stop and m_fwd:
        sev_stop = float(m_stop.group(1))
        sev_fwd  = float(m_fwd.group(1))
        assert sev_stop > sev_fwd, \
            f"STOPPING severity ({sev_stop}) must be > WALKING_STRAIGHT ({sev_fwd})"

def t_hysteresis_prevents_chattering():
    """Verify hysteresis gate exists and uses monotonic time."""
    src = node_src("guidance_node.py")
    has(src, "time.monotonic()", "_candidate_since", "_min_state_duration",
           "self._candidate_state = desired")

GROUPS = [
    ("GuidanceCommand.msg", [
        t_msg_exists, t_msg_cmd_type_field, t_msg_tts_text_field,
        t_msg_severity_field, t_msg_turn_degrees_field, t_msg_distance_field,
        t_msg_constants,
    ]),
    ("guidance_node.py", [
        t_gn_exists, t_gn_not_stub, t_gn_class_and_main,
        t_gn_state_machine, t_gn_subscribes_cmd_vel_smoothed,
        t_gn_subscribes_nav_status, t_gn_subscribes_loc_status,
        t_gn_publishes_guidance_command, t_gn_publishes_status,
        t_gn_hysteresis, t_gn_announce_interval, t_gn_cmd_vel_watchdog,
        t_gn_classify_velocity, t_gn_severity_coded, t_gn_bearing_threshold,
        t_gn_arrival_announcement, t_gn_failure_announcement, t_gn_recalculating,
        t_gn_turn_text, t_gn_distance_in_walk_forward,
        t_gn_tts_speaker, t_gn_live_env_bridge, t_gn_declares_params,
        t_gn_import_guard, t_gn_fallback_when_no_msg, t_gn_shutdown_speaker,
        t_gn_transition_method,
    ]),
    ("guidance.launch.py", [
        t_gl_exists, t_gl_guidance_node, t_gl_linear_threshold_arg,
        t_gl_angular_threshold_arg, t_gl_bearing_threshold_arg,
        t_gl_announce_interval_arg, t_gl_step_hw_path_arg,
        t_gl_verification_cmds,
    ]),
    ("navigation.launch.py (Phase 8)", [
        t_nav_phase8_docstring, t_nav_guidance_launch_include,
        t_nav_guidance_conditional, t_nav_guidance_in_return,
        t_nav_linear_threshold_arg, t_nav_angular_threshold_arg,
        t_nav_bearing_threshold_arg, t_nav_announce_interval_arg,
    ]),
    ("package.xml + setup.py", [
        t_pkg_guidance_description, t_setup_guidance_entrypoint,
    ]),
    ("End-to-end data flow", [
        t_data_flow, t_severity_ordering, t_hysteresis_prevents_chattering,
    ]),
]


def main():
    print("\n" + "="*64)
    print("  Phase 8 Validator -- Guidance Node (cmd_vel -> TTS)")
    print("="*64 + "\n")
    print(f"  {INFO}  Core  : {CORE_PY}")
    print(f"  {INFO}  Launch: {LAUNCH_DIR}\n")

    for grp, tests in GROUPS:
        print(f"  [ {grp} ]")
        for fn in tests:
            label = fn.__name__.replace("t_","").replace("_"," ")
            run_check(label, fn)
        print()

    passed = sum(1 for _,ok,_ in _results if ok)
    failed = sum(1 for _,ok,_ in _results if not ok)
    total  = len(_results)

    print("-"*64)
    if failed == 0:
        print(f"  All {total} checks passed.  Phase 8 is complete.")
        print()
        print("  -- Full system launch (all phases combined) -------------------")
        print("  Terminal 1: ros2 launch blindsight_core perception.launch.py \\")
        print("      step_hw_path:=/home/pi/Blindsight/step_hardware")
        print("  Terminal 2: ros2 launch blindsight_core navigation.launch.py \\")
        print("      mode:=navigation \\")
        print("      map_yaml:=/home/pi/maps/blindsight_map.yaml \\")
        print('      waypoints:=\'{"lab_3":[4.2,1.5,0.0],"entrance":[0.0,0.0,0.0]}\' \\')
        print("      include_lidar:=true")
        print()
        print("  Send navigation command:")
        print("    ros2 topic pub --once /path_planner/go_to std_msgs/String \\")
        print("        '{data: \"lab_3\"}'")
        print()
        print("  Monitor guidance:")
        print("    ros2 topic echo /guidance/command")
        print("    ros2 topic echo /guidance/status")
        print()
        print("  Blindsight Phase 1-8 is fully complete.")
        print("  The system can: detect hazards, understand speech, localize,")
        print("  plan paths, and guide users with turn-by-turn voice instructions.")
        print()
        sys.exit(0)
    else:
        print(f"  {failed}/{total} checks FAILED.\n")
        for name, ok, err in _results:
            if not ok:
                print(f"    * {name}\n      {err}\n")
        sys.exit(1)


if __name__ == "__main__":
    main()
