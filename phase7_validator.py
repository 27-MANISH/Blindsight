"""phase7_validator.py — Phase 7 Nav2 Path Planning Integrity Check"""

import sys, os, re

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

PASS = "[PASS]"; FAIL = "[FAIL]"; INFO = "[INFO]"
_results: list[tuple[str, bool, str]] = []

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BLINDSIGHT  = os.path.dirname(SCRIPT_DIR)
CORE_PY    = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "blindsight_core")
LAUNCH_DIR = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "launch")
CONFIG_DIR = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "config")
PKG_ROOT   = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core")
WS_ROOT    = os.path.join(BLINDSIGHT, "ros2_ws")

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
def config_src(f): return read(os.path.join(CONFIG_DIR, f))

# ── nav2_params.yaml ──────────────────────────────────────────────────────
def t_nav2_params_exists():        config_src("nav2_params.yaml")
def t_nav2_controller_server():    has(config_src("nav2_params.yaml"), "controller_server:", "ros__parameters:")
def t_nav2_controller_freq():      has(config_src("nav2_params.yaml"), "controller_frequency:", "5.0")
def t_nav2_planner_server():       has(config_src("nav2_params.yaml"), "planner_server:", "NavfnPlanner")
def t_nav2_bt_navigator():         has(config_src("nav2_params.yaml"), "bt_navigator:", "navigate_to_pose")
def t_nav2_behavior_server():      has(config_src("nav2_params.yaml"), "behavior_server:", "nav2_behaviors::Spin")
def t_nav2_velocity_smoother():    has(config_src("nav2_params.yaml"), "velocity_smoother:", "smoothing_frequency:")
def t_nav2_global_costmap():
    src = config_src("nav2_params.yaml")
    has(src, "global_costmap:", "static_layer", "obstacle_layer", "inflation_layer")
def t_nav2_local_costmap():
    src = config_src("nav2_params.yaml")
    has(src, "local_costmap:", "rolling_window: true", "obstacle_layer", "inflation_layer")
def t_nav2_robot_radius():
    src = config_src("nav2_params.yaml")
    m = re.search(r"robot_radius:\s*([\d.]+)", src)
    assert m, "robot_radius not found"
    assert float(m.group(1)) <= 0.35, f"robot_radius={m.group(1)} — should be ~0.30 m for pedestrian"
def t_nav2_max_vel_x():
    src = config_src("nav2_params.yaml")
    m = re.search(r"max_vel_x:\s*([\d.]+)", src)
    assert m, "max_vel_x not found"
    assert 0.8 <= float(m.group(1)) <= 1.5, f"max_vel_x={m.group(1)} — walking speed 0.8–1.5 m/s"
def t_nav2_inflation_radius():     has(config_src("nav2_params.yaml"), "inflation_radius:", "0.55")
def t_nav2_scan_topic_in_costmap(): has(config_src("nav2_params.yaml"), "topic: /scan", "laser_frame")
def t_nav2_dwb_critics():          has(config_src("nav2_params.yaml"), "PathAlign", "GoalAlign", "BaseObstacle")
def t_nav2_goal_checker():
    src = config_src("nav2_params.yaml")
    has(src, "goal_checker_plugins:", "xy_goal_tolerance:", "yaw_goal_tolerance:")
def t_nav2_pedestrian_comment():   has(config_src("nav2_params.yaml"), "pedestrian", "walking")

# ── path_planner_node.py ──────────────────────────────────────────────────
def t_ppn_exists():                node_src("path_planner_node.py")
def t_ppn_class_and_main():
    src = node_src("path_planner_node.py")
    has(src, "class PathPlannerNode", "def main(", "def destroy_node")
def t_ppn_nav_state_machine():
    src = node_src("path_planner_node.py")
    has(src, "class NavState:", "IDLE", "NAVIGATING", "ARRIVED", "FAILED", "CANCELLED")
def t_ppn_waypoint_registry():
    src = node_src("path_planner_node.py")
    has(src, "self._waypoints", "json.loads", "waypoints_json")
def t_ppn_subscribes_go_to():
    src = node_src("path_planner_node.py")
    has(src, '"/path_planner/go_to"', "String", "_on_go_to")
def t_ppn_subscribes_amcl_pose():
    src = node_src("path_planner_node.py")
    has(src, '"/amcl_pose"', "_on_amcl_pose")
def t_ppn_subscribes_plan():
    src = node_src("path_planner_node.py")
    has(src, '"/plan"', "_on_plan", "Path")
def t_ppn_publishes_status():
    has(node_src("path_planner_node.py"), '"/path_planner/status"')
def t_ppn_publishes_goal():
    has(node_src("path_planner_node.py"), '"/path_planner/goal"', "PoseStamped")
def t_ppn_navigate_to_pose_action():
    src = node_src("path_planner_node.py")
    has(src, "NavigateToPose", "ActionClient", "navigate_to_pose")
def t_ppn_cancel_support():
    src = node_src("path_planner_node.py")
    has(src, '"cancel"', "_cancel_navigation", "cancel_goal_async")
def t_ppn_turn_by_turn_tts():
    src = node_src("path_planner_node.py")
    has(src, "_announce_tick", "turn left", "turn right", "straight ahead")
def t_ppn_arrival_tts():
    src = node_src("path_planner_node.py")
    has(src, "GoalStatus.STATUS_SUCCEEDED", "Arrived at")
def t_ppn_nav_timeout():
    src = node_src("path_planner_node.py")
    has(src, "_nav_timeout", "_check_timeout", "nav_timeout_sec")
def t_ppn_live_env_bridge():
    src = node_src("path_planner_node.py")
    has(src, "_update_live_env", "navigation_state=", "navigation_goal=", "dist_to_goal=")
def t_ppn_path_length_from_plan():
    src = node_src("path_planner_node.py")
    has(src, "_path_length", "math.hypot", "_on_plan")
def t_ppn_declares_params():
    src = node_src("path_planner_node.py")
    for p in ["step_hw_path","announce_hz","goal_tolerance","nav_timeout_sec","map_frame","base_frame","waypoints"]:
        assert p in src, f"Missing param: {p}"
def t_ppn_quat_helpers():
    src = node_src("path_planner_node.py")
    has(src, "_quat_to_yaw", "_yaw_to_quat", "_angle_diff")
def t_ppn_thread_safe_nav_lock():
    has(node_src("path_planner_node.py"), "_nav_lock", "threading.Lock()", "with self._nav_lock:")
def t_ppn_step_hw_import_guard():
    src = node_src("path_planner_node.py")
    has(src, "try:", "from env_snapshot import live_env", "except ImportError")
def t_ppn_unknown_waypoint_speaks():
    has(node_src("path_planner_node.py"), "Unknown waypoint", "_speak")
def t_ppn_shutdown_cancels():
    has(node_src("path_planner_node.py"), "def destroy_node", "NAVIGATING", "_cancel_navigation")

# ── path_planning.launch.py ───────────────────────────────────────────────
def t_pp_launch_exists():          launch_src("path_planning.launch.py")
def t_pp_launch_controller():
    src = launch_src("path_planning.launch.py")
    has(src, '"nav2_controller"', '"controller_server"')
def t_pp_launch_planner():
    src = launch_src("path_planning.launch.py")
    has(src, '"nav2_planner"', '"planner_server"')
def t_pp_launch_behaviors():
    src = launch_src("path_planning.launch.py")
    has(src, '"nav2_behaviors"', '"behavior_server"')
def t_pp_launch_bt_navigator():
    src = launch_src("path_planning.launch.py")
    has(src, '"nav2_bt_navigator"', '"bt_navigator"')
def t_pp_launch_velocity_smoother():
    src = launch_src("path_planning.launch.py")
    has(src, '"nav2_velocity_smoother"', '"velocity_smoother"')
def t_pp_launch_lifecycle_manager():
    src = launch_src("path_planning.launch.py")
    has(src, '"nav2_lifecycle_manager"', '"lifecycle_manager_navigation"', "autostart")
def t_pp_launch_lifecycle_order():
    """planner_server must appear before bt_navigator in node_names."""
    src = launch_src("path_planning.launch.py")
    pi = src.find('"planner_server"')
    bi = src.find('"bt_navigator"')
    assert pi < bi, "planner_server must be listed before bt_navigator in lifecycle node_names"
def t_pp_launch_path_planner_node():
    src = launch_src("path_planning.launch.py")
    has(src, '"path_planner_node"', '"blindsight_core"')
def t_pp_launch_nav2_params_file():
    has(launch_src("path_planning.launch.py"), "nav2_params.yaml", "FindPackageShare")
def t_pp_launch_waypoints_arg():
    has(launch_src("path_planning.launch.py"), '"waypoints"')
def t_pp_launch_announce_hz_arg():
    has(launch_src("path_planning.launch.py"), '"announce_hz"')
def t_pp_launch_nav_timeout_arg():
    has(launch_src("path_planning.launch.py"), '"nav_timeout_sec"')
def t_pp_launch_cmd_vel_smoothed():
    has(launch_src("path_planning.launch.py"), "cmd_vel_smoothed")
def t_pp_launch_verification_cmds():
    src = launch_src("path_planning.launch.py")
    has(src, "/path_planner/go_to", "ros2 action list")

# ── navigation.launch.py Phase 7 ─────────────────────────────────────────
def t_nav_mode_navigation_choice():
    has(launch_src("navigation.launch.py"), "'navigation'", "mode:=navigation")
def t_nav_includes_path_planning():
    has(launch_src("navigation.launch.py"), "path_planning.launch.py", "path_planning_launch")
def t_nav_path_planning_in_return():
    has(launch_src("navigation.launch.py"), "path_planning_launch,")
def t_nav_localization_for_navigation():
    """localization must also run when mode=navigation."""
    src = launch_src("navigation.launch.py")
    has(src, "'localization', 'navigation'")
def t_nav_waypoints_arg():
    has(launch_src("navigation.launch.py"), '"waypoints"')
def t_nav_announce_hz_arg():
    has(launch_src("navigation.launch.py"), '"announce_hz"')
def t_nav_nav_timeout_arg():
    has(launch_src("navigation.launch.py"), '"nav_timeout_sec"')
def t_nav_phase7_in_docstring():
    has(launch_src("navigation.launch.py"), "Phase 7", "path_planning.launch.py")

# ── package.xml + setup.py ────────────────────────────────────────────────
def t_pkg_nav2_controller():  has(read(os.path.join(PKG_ROOT,"package.xml")), "nav2_controller")
def t_pkg_nav2_planner():     has(read(os.path.join(PKG_ROOT,"package.xml")), "nav2_planner")
def t_pkg_nav2_bt():          has(read(os.path.join(PKG_ROOT,"package.xml")), "nav2_bt_navigator")
def t_pkg_nav2_behaviors():   has(read(os.path.join(PKG_ROOT,"package.xml")), "nav2_behaviors")
def t_pkg_nav2_vsmoother():   has(read(os.path.join(PKG_ROOT,"package.xml")), "nav2_velocity_smoother")
def t_pkg_path_planner_desc():has(read(os.path.join(PKG_ROOT,"package.xml")), "path_planner_node")
def t_setup_path_planner():
    src = read(os.path.join(PKG_ROOT,"setup.py"))
    has(src, "path_planner_node", "blindsight_core.path_planner_node:main")

# ── build.sh ─────────────────────────────────────────────────────────────
def t_build_nav2_controller():  has(read(os.path.join(WS_ROOT,"build.sh")), "nav2_controller")
def t_build_nav2_planner():     has(read(os.path.join(WS_ROOT,"build.sh")), "nav2_planner")
def t_build_nav2_bt():          has(read(os.path.join(WS_ROOT,"build.sh")), "nav2_bt_navigator")
def t_build_phase7_comment():   has(read(os.path.join(WS_ROOT,"build.sh")), "Phase 7")

# ── End-to-end data flow ──────────────────────────────────────────────────
def t_data_flow():
    """Verify complete Phase 7 data flow references."""
    ppn = node_src("path_planner_node.py")
    ppl = launch_src("path_planning.launch.py")
    nav = launch_src("navigation.launch.py")
    errors = []
    if '"/path_planner/go_to"' not in ppn: errors.append("path_planner_node must sub /path_planner/go_to")
    if '"/amcl_pose"' not in ppn:          errors.append("path_planner_node must sub /amcl_pose")
    if "navigate_to_pose" not in ppn:      errors.append("path_planner_node must use NavigateToPose")
    if "nav2_controller" not in ppl:       errors.append("launch must start nav2_controller")
    if "nav2_bt_navigator" not in ppl:     errors.append("launch must start nav2_bt_navigator")
    if "path_planning_launch" not in nav:  errors.append("navigation.launch must include path_planning")
    assert not errors, "\n  ".join(errors)

def t_costmap_laser_frame_consistent():
    """laser_frame in costmaps must match TF tree from Phase 4."""
    nav2 = config_src("nav2_params.yaml")
    lidar = launch_src("lidar.launch.py")
    assert "laser_frame" in nav2,  "nav2_params must reference laser_frame"
    assert "laser_frame" in lidar, "lidar.launch must define laser_frame TF"

GROUPS = [
    ("nav2_params.yaml", [
        t_nav2_params_exists, t_nav2_controller_server, t_nav2_controller_freq,
        t_nav2_planner_server, t_nav2_bt_navigator, t_nav2_behavior_server,
        t_nav2_velocity_smoother, t_nav2_global_costmap, t_nav2_local_costmap,
        t_nav2_robot_radius, t_nav2_max_vel_x, t_nav2_inflation_radius,
        t_nav2_scan_topic_in_costmap, t_nav2_dwb_critics, t_nav2_goal_checker,
        t_nav2_pedestrian_comment,
    ]),
    ("path_planner_node.py", [
        t_ppn_exists, t_ppn_class_and_main, t_ppn_nav_state_machine,
        t_ppn_waypoint_registry, t_ppn_subscribes_go_to, t_ppn_subscribes_amcl_pose,
        t_ppn_subscribes_plan, t_ppn_publishes_status, t_ppn_publishes_goal,
        t_ppn_navigate_to_pose_action, t_ppn_cancel_support, t_ppn_turn_by_turn_tts,
        t_ppn_arrival_tts, t_ppn_nav_timeout, t_ppn_live_env_bridge,
        t_ppn_path_length_from_plan, t_ppn_declares_params, t_ppn_quat_helpers,
        t_ppn_thread_safe_nav_lock, t_ppn_step_hw_import_guard,
        t_ppn_unknown_waypoint_speaks, t_ppn_shutdown_cancels,
    ]),
    ("path_planning.launch.py", [
        t_pp_launch_exists, t_pp_launch_controller, t_pp_launch_planner,
        t_pp_launch_behaviors, t_pp_launch_bt_navigator, t_pp_launch_velocity_smoother,
        t_pp_launch_lifecycle_manager, t_pp_launch_lifecycle_order,
        t_pp_launch_path_planner_node, t_pp_launch_nav2_params_file,
        t_pp_launch_waypoints_arg, t_pp_launch_announce_hz_arg, t_pp_launch_nav_timeout_arg,
        t_pp_launch_cmd_vel_smoothed, t_pp_launch_verification_cmds,
    ]),
    ("navigation.launch.py (Phase 7)", [
        t_nav_mode_navigation_choice, t_nav_includes_path_planning,
        t_nav_path_planning_in_return, t_nav_localization_for_navigation,
        t_nav_waypoints_arg, t_nav_announce_hz_arg, t_nav_nav_timeout_arg,
        t_nav_phase7_in_docstring,
    ]),
    ("package.xml + setup.py", [
        t_pkg_nav2_controller, t_pkg_nav2_planner, t_pkg_nav2_bt,
        t_pkg_nav2_behaviors, t_pkg_nav2_vsmoother, t_pkg_path_planner_desc,
        t_setup_path_planner,
    ]),
    ("build.sh (Phase 7)", [
        t_build_nav2_controller, t_build_nav2_planner,
        t_build_nav2_bt, t_build_phase7_comment,
    ]),
    ("End-to-end data flow", [
        t_data_flow, t_costmap_laser_frame_consistent,
    ]),
]

def main():
    print("\n" + "="*64)
    print("  Phase 7 Validator -- Nav2 Path Planning Stack")
    print("="*64 + "\n")
    print(f"  {INFO}  Core  : {CORE_PY}")
    print(f"  {INFO}  Config: {CONFIG_DIR}")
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
        print(f"  All {total} checks passed.  Phase 7 is complete.")
        print()
        print("  -- Pi deployment steps ----------------------------------------")
        print("  1. Ensure Phase 5 map + Phase 6 localization are working.")
        print("  2. ./ros2_ws/build.sh   (installs Nav2 planner/controller/BT)")
        print("  3. source install/setup.bash")
        print()
        print("  4. Terminal 1-3: perception + lidar + localization (as before)")
        print("  5. Terminal 4:  ros2 launch blindsight_core path_planning.launch.py \\")
        print("         step_hw_path:=/home/pi/Blindsight/step_hardware \\")
        print('         waypoints:=\'{"lab_3":[4.2,1.5,0.0],"entrance":[0.0,0.0,0.0]}\'')
        print()
        print("  6. Send a navigation command:")
        print("       ros2 topic pub --once /path_planner/go_to std_msgs/String \\")
        print("           '{data: \"lab_3\"}'")
        print("  7. Watch: ros2 topic echo /path_planner/status")
        print("            ros2 topic echo /cmd_vel_smoothed")
        print()
        print("  Or combined: ros2 launch blindsight_core navigation.launch.py \\")
        print("       mode:=navigation map_yaml:=/home/pi/maps/blindsight_map.yaml \\")
        print('       waypoints:=\'{"lab_3":[4.2,1.5,0.0]}\' include_lidar:=true')
        print()
        print("  Ready for Phase 8 (guidance_node: cmd_vel -> TTS).")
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
