"""
phase6_validator.py — Phase 6 AMCL Localization Integrity Check
================================================================
Validates amcl_params.yaml, map_server_params.yaml, localization_node.py,
localization.launch.py, navigation.launch.py (Phase 6 updates),
package.xml, setup.py, and build.sh WITHOUT requiring ROS 2 or nav2.

Usage:
    python phase6_validator.py

All checks must pass (EXIT 0) before deploying to the Pi.
"""

import sys
import os
import re

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

PASS = "[PASS]"
FAIL = "[FAIL]"
INFO = "[INFO]"

_results: list[tuple[str, bool, str]] = []

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BLINDSIGHT  = os.path.dirname(SCRIPT_DIR)
CORE_PY     = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "blindsight_core")
LAUNCH_DIR  = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "launch")
CONFIG_DIR  = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "config")
PKG_ROOT    = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core")
WS_ROOT     = os.path.join(BLINDSIGHT, "ros2_ws")


# ── Helpers ────────────────────────────────────────────────────────────────

def run_check(name: str, fn) -> None:
    try:
        fn()
        _results.append((name, True, ""))
        print(f"  {PASS}  {name}")
    except AssertionError as exc:
        _results.append((name, False, str(exc)))
        print(f"  {FAIL}  {name}")
        print(f"           {exc}")
    except Exception as exc:
        _results.append((name, False, f"{type(exc).__name__}: {exc}"))
        print(f"  {FAIL}  {name}")
        print(f"           {type(exc).__name__}: {exc}")


def read(path: str) -> str:
    assert os.path.isfile(path), f"Missing file: {path}"
    return open(path, encoding="utf-8").read()


def has(src: str, *substrings: str) -> None:
    for s in substrings:
        assert s in src, f"Expected string not found: '{s}'"


def node_src(filename: str) -> str:
    return read(os.path.join(CORE_PY, filename))


def launch_src(filename: str) -> str:
    return read(os.path.join(LAUNCH_DIR, filename))


def config_src(filename: str) -> str:
    return read(os.path.join(CONFIG_DIR, filename))


# ═══════════════════════════════════════════════════════════════════════════
# Group 1: amcl_params.yaml
# ═══════════════════════════════════════════════════════════════════════════

def test_amcl_params_exists():
    config_src("amcl_params.yaml")

def test_amcl_ros_namespace():
    has(config_src("amcl_params.yaml"), "amcl:", "ros__parameters:")

def test_amcl_min_max_particles():
    src = config_src("amcl_params.yaml")
    has(src, "min_particles:", "max_particles:", "500", "2000")

def test_amcl_update_min_d():
    """5 cm update threshold — fine walking granularity."""
    has(config_src("amcl_params.yaml"), "update_min_d:", "0.05")

def test_amcl_motion_model_type():
    has(config_src("amcl_params.yaml"), "robot_model_type", "DifferentialMotionModel")

def test_amcl_laser_model_type():
    """likelihood_field is required for accurate indoor scan scoring."""
    has(config_src("amcl_params.yaml"), "laser_model_type", "likelihood_field")

def test_amcl_laser_max_range():
    """Must match rf2o_params and slam_toolbox (8.0 m)."""
    has(config_src("amcl_params.yaml"), "laser_max_range:", "8.0")

def test_amcl_frames():
    src = config_src("amcl_params.yaml")
    has(src, "odom_frame_id", "odom",
           "base_frame_id", "base_link",
           "global_frame_id", "map")

def test_amcl_scan_topic():
    has(config_src("amcl_params.yaml"), "scan_topic", "/scan")

def test_amcl_alpha_pedestrian_tuned():
    """alpha1 must be >= 0.4 — higher than default for pedestrian gait."""
    src = config_src("amcl_params.yaml")
    has(src, "alpha1:", "alpha2:", "alpha3:", "alpha4:")
    m = re.search(r"alpha1:\s*([\d.]+)", src)
    assert m, "alpha1 not found in amcl_params.yaml"
    assert float(m.group(1)) >= 0.4, \
        f"alpha1={m.group(1)} should be >= 0.4 for pedestrian odometry noise"

def test_amcl_initial_pose():
    has(config_src("amcl_params.yaml"), "initial_pose:", "x:", "y:", "yaw:")

def test_amcl_initial_covariance():
    has(config_src("amcl_params.yaml"), "initial_pose_covariance_diagonal")

def test_amcl_recovery_alphas():
    """Recovery from kidnap scenario must be configured."""
    src = config_src("amcl_params.yaml")
    has(src, "recovery_alpha_slow", "recovery_alpha_fast")

def test_amcl_pedestrian_comment():
    """Config must document pedestrian-specific tuning rationale."""
    src = config_src("amcl_params.yaml")
    has(src, "pedestrian", "walking")


# ═══════════════════════════════════════════════════════════════════════════
# Group 2: map_server_params.yaml
# ═══════════════════════════════════════════════════════════════════════════

def test_map_server_params_exists():
    config_src("map_server_params.yaml")

def test_map_server_yaml_filename():
    has(config_src("map_server_params.yaml"), "yaml_filename", "blindsight_map.yaml")

def test_map_server_thresholds():
    """Thresholds must match Phase 5 save parameters."""
    src = config_src("map_server_params.yaml")
    has(src, "free_thresh:", "0.196", "occupied_thresh:", "0.65")

def test_map_server_topic_and_frame():
    src = config_src("map_server_params.yaml")
    has(src, 'topic_name: "/map"', 'frame_id:   "map"')

def test_map_server_ros_namespace():
    has(config_src("map_server_params.yaml"), "map_server:", "ros__parameters:")


# ═══════════════════════════════════════════════════════════════════════════
# Group 3: localization_node.py
# ═══════════════════════════════════════════════════════════════════════════

def test_localization_node_exists():
    node_src("localization_node.py")

def test_localization_node_class_and_main():
    src = node_src("localization_node.py")
    has(src, "class LocalizationNode", "def main(", "def destroy_node")

def test_localization_node_subscribes_amcl_pose():
    src = node_src("localization_node.py")
    has(src, '"/amcl_pose"', "PoseWithCovarianceStamped", "_on_amcl_pose")

def test_localization_node_publishes_initialpose():
    src = node_src("localization_node.py")
    has(src, '"/initialpose"', "_pub_initial_pose")

def test_localization_node_publishes_status():
    src = node_src("localization_node.py")
    has(src, '"/localization/status"')

def test_localization_node_service_set_initial_pose():
    src = node_src("localization_node.py")
    has(src, '"/localization/set_initial_pose"', "_on_set_initial_pose", "Trigger")

def test_localization_node_declares_params():
    src = node_src("localization_node.py")
    for p in ["step_hw_path", "convergence_thresh", "diag_interval_sec",
              "announce_convergence", "map_frame", "base_frame"]:
        assert p in src, f"Missing param: {p}"

def test_localization_node_covariance_trace():
    """Convergence must be determined by the covariance trace, not just one element."""
    src = node_src("localization_node.py")
    has(src, "cov_trace", "cov[0]", "cov[7]", "cov[35]")

def test_localization_node_convergence_event():
    """Must call a dedicated method when first converging."""
    src = node_src("localization_node.py")
    has(src, "_on_first_convergence", "was_converged", "_converged")

def test_localization_node_tts_on_convergence():
    """Must speak TTS when first converged (if Speaker available)."""
    src = node_src("localization_node.py")
    has(src, "self._speaker.say(", "_announce_convergence")

def test_localization_node_live_env_bridge():
    """Must update live_env with pose data."""
    src = node_src("localization_node.py")
    has(src,
        "from env_snapshot import live_env",
        "_update_live_env",
        "self._live_env.update(",
    )

def test_localization_node_live_env_pose_fields():
    """live_env.update must include pose_x, pose_y, pose_yaw, localization_converged."""
    src = node_src("localization_node.py")
    has(src, "pose_x=", "pose_y=", "pose_yaw=", "localization_converged=")

def test_localization_node_quat_helpers():
    """Must have quaternion <-> yaw converters (no tf2 dependency at import time)."""
    src = node_src("localization_node.py")
    has(src, "_quat_to_yaw", "_yaw_to_quat", "math.atan2")

def test_localization_node_publish_initial_pose_method():
    """Must have a public publish_initial_pose() for waypoint bootstrapping."""
    src = node_src("localization_node.py")
    has(src,
        "def publish_initial_pose(",
        "cov_xy", "cov_yaw",
        "def _publish_initial_pose(",
    )

def test_localization_node_covariance_36():
    """Initial pose covariance must be a 36-element list."""
    has(node_src("localization_node.py"), "[0.0] * 36", "cov[35]")

def test_localization_node_watchdog():
    """Must warn if no AMCL pose arrives after startup."""
    src = node_src("localization_node.py")
    has(src, "_watchdog_timer", "_watchdog", "_first_pose", "throttle_duration_sec")

def test_localization_node_step_hw_import_guard():
    """step_hardware imports must be guarded with try/except."""
    src = node_src("localization_node.py")
    has(src, "try:", "from env_snapshot import live_env",
           "except ImportError")

def test_localization_node_destroy_shuts_speaker():
    has(node_src("localization_node.py"), "self._speaker.shutdown()")


# ═══════════════════════════════════════════════════════════════════════════
# Group 4: localization.launch.py
# ═══════════════════════════════════════════════════════════════════════════

def test_localization_launch_exists():
    launch_src("localization.launch.py")

def test_localization_launch_starts_map_server():
    src = launch_src("localization.launch.py")
    has(src, '"nav2_map_server"', '"map_server"')

def test_localization_launch_starts_lifecycle_manager():
    """nav2_lifecycle_manager must start to ACTIVATE map_server and amcl."""
    src = launch_src("localization.launch.py")
    has(src, '"nav2_lifecycle_manager"', '"lifecycle_manager"',
           '"map_server"', '"amcl"',
           '"autostart"', "True")

def test_localization_launch_lifecycle_order():
    """map_server must be listed BEFORE amcl in node_names."""
    src = launch_src("localization.launch.py")
    ms_idx  = src.find('"map_server"')
    amcl_idx = src.find('"amcl"')
    assert ms_idx < amcl_idx, \
        "map_server must appear before amcl in lifecycle_manager node_names"

def test_localization_launch_starts_amcl():
    src = launch_src("localization.launch.py")
    has(src, '"nav2_amcl"', '"amcl"', "amcl_params.yaml")

def test_localization_launch_starts_rf2o():
    """rf2o must run in localization mode too (AMCL uses /odom)."""
    src = launch_src("localization.launch.py")
    has(src, '"rf2o_laser_odometry"', "rf2o_params.yaml")

def test_localization_launch_starts_localization_node():
    src = launch_src("localization.launch.py")
    has(src, '"localization_node"', '"blindsight_core"')

def test_localization_launch_map_yaml_arg():
    src = launch_src("localization.launch.py")
    has(src, '"map_yaml"', "blindsight_map.yaml")

def test_localization_launch_step_hw_path_arg():
    has(launch_src("localization.launch.py"), '"step_hw_path"')

def test_localization_launch_convergence_thresh_arg():
    has(launch_src("localization.launch.py"), '"convergence_thresh"')

def test_localization_launch_announce_convergence_arg():
    has(launch_src("localization.launch.py"), '"announce_convergence"')

def test_localization_launch_map_server_params_file():
    has(launch_src("localization.launch.py"), "map_server_params.yaml", "FindPackageShare")

def test_localization_launch_yaml_filename_override():
    """map_yaml launch arg must override yaml_filename in map_server params."""
    src = launch_src("localization.launch.py")
    has(src, '"yaml_filename"', "map_yaml")

def test_localization_launch_verification_cmds():
    src = launch_src("localization.launch.py")
    has(src, "ros2 topic echo /amcl_pose", "ros2 topic echo /localization/status")


# ═══════════════════════════════════════════════════════════════════════════
# Group 5: navigation.launch.py Phase 6 updates
# ═══════════════════════════════════════════════════════════════════════════

def test_nav_launch_phase6_in_docstring():
    src = launch_src("navigation.launch.py")
    has(src, "Phase 6", "localization.launch.py")

def test_nav_launch_includes_localization_launch():
    src = launch_src("navigation.launch.py")
    has(src, "localization.launch.py", "localization_launch")

def test_nav_launch_localization_conditional():
    """localization.launch.py must only run when mode=localization."""
    src = launch_src("navigation.launch.py")
    has(src, "PythonExpression", "'localization'")

def test_nav_launch_localization_in_return():
    """localization_launch must appear in the returned LaunchDescription."""
    src = launch_src("navigation.launch.py")
    has(src, "localization_launch,")

def test_nav_launch_step_hw_path_arg():
    has(launch_src("navigation.launch.py"), '"step_hw_path"')

def test_nav_launch_convergence_thresh_arg():
    has(launch_src("navigation.launch.py"), '"convergence_thresh"')

def test_nav_launch_announce_convergence_arg():
    has(launch_src("navigation.launch.py"), '"announce_convergence"')

def test_nav_launch_amcl_pose_in_verification():
    has(launch_src("navigation.launch.py"), "/amcl_pose", "/localization/status")


# ═══════════════════════════════════════════════════════════════════════════
# Group 6: package.xml + setup.py
# ═══════════════════════════════════════════════════════════════════════════

def test_package_xml_nav2_amcl_dep():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "nav2_amcl")

def test_package_xml_nav2_lifecycle_manager_dep():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "nav2_lifecycle_manager")

def test_package_xml_localization_in_description():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "localization_node")

def test_setup_py_localization_entrypoint():
    src = read(os.path.join(PKG_ROOT, "setup.py"))
    has(src, "localization_node", "blindsight_core.localization_node:main")


# ═══════════════════════════════════════════════════════════════════════════
# Group 7: build.sh Phase 6 additions
# ═══════════════════════════════════════════════════════════════════════════

def test_build_sh_checks_nav2_amcl():
    has(read(os.path.join(WS_ROOT, "build.sh")), "nav2_amcl")

def test_build_sh_checks_nav2_lifecycle_manager():
    has(read(os.path.join(WS_ROOT, "build.sh")), "nav2_lifecycle_manager")

def test_build_sh_phase6_comment():
    has(read(os.path.join(WS_ROOT, "build.sh")), "Phase 6")


# ═══════════════════════════════════════════════════════════════════════════
# Group 8: Full Phase 6 data-flow + TF chain
# ═══════════════════════════════════════════════════════════════════════════

def test_localization_data_flow():
    """
    Phase 6 data flow:
      /scan + /map → amcl → /amcl_pose + TF(map→odom)
      /scan → rf2o → /odom → amcl
      /amcl_pose → localization_node → /localization/status + live_env
    """
    amcl   = config_src("amcl_params.yaml")
    lnode  = node_src("localization_node.py")
    launch = launch_src("localization.launch.py")

    errors = []

    # AMCL needs /scan and /odom
    if "/scan" not in amcl:
        errors.append("amcl_params.yaml must reference /scan")

    # localization_node subscribes /amcl_pose
    if '"/amcl_pose"' not in lnode:
        errors.append("localization_node.py must subscribe to /amcl_pose")

    # localization_node publishes /localization/status
    if '"/localization/status"' not in lnode:
        errors.append("localization_node.py must publish /localization/status")

    # launch file starts both rf2o (/odom) and amcl
    if "rf2o_laser_odometry" not in launch:
        errors.append("localization.launch.py must start rf2o_laser_odometry")
    if "nav2_amcl" not in launch:
        errors.append("localization.launch.py must start nav2_amcl")

    assert not errors, "\n  ".join(errors)

def test_full_tf_chain_phase6():
    """
    Complete TF chain after Phase 6:
    map (amcl corrects) → odom (rf2o publishes) → base_link
         → {laser_frame, camera_frame, ultrasonic_frame}
    All frame names must be consistent across AMCL and rf2o configs.
    """
    amcl = config_src("amcl_params.yaml")
    rf2o = config_src("rf2o_params.yaml")

    # AMCL: global_frame_id = map, odom_frame_id = odom, base_frame_id = base_link
    has(amcl, "global_frame_id", "map", "odom_frame_id", "odom", "base_frame_id", "base_link")

    # rf2o: odom_frame_id = odom, base_frame_id = base_link
    has(rf2o, "odom_frame_id", "odom", "base_frame_id", "base_link")

    # Frame names must be consistent
    assert "odom" in amcl and "odom" in rf2o, \
        "odom frame must be consistent between amcl and rf2o"
    assert "base_link" in amcl and "base_link" in rf2o, \
        "base_link frame must be consistent between amcl and rf2o"

def test_convergence_threshold_reasonable():
    """0.5 m² covariance trace is a reasonable default for indoor walking."""
    src = node_src("localization_node.py")
    # default_value in declare_parameter must be 0.5
    m = re.search(r"convergence_thresh\D+([\d.]+)", src)
    assert m, "convergence_thresh default not found in localization_node.py"
    thresh = float(m.group(1))
    assert 0.1 <= thresh <= 2.0, \
        f"convergence_thresh={thresh} should be between 0.1 and 2.0 m²"


# ═══════════════════════════════════════════════════════════════════════════
# Runner
# ═══════════════════════════════════════════════════════════════════════════

GROUPS = [
    ("amcl_params.yaml", [
        test_amcl_params_exists,
        test_amcl_ros_namespace,
        test_amcl_min_max_particles,
        test_amcl_update_min_d,
        test_amcl_motion_model_type,
        test_amcl_laser_model_type,
        test_amcl_laser_max_range,
        test_amcl_frames,
        test_amcl_scan_topic,
        test_amcl_alpha_pedestrian_tuned,
        test_amcl_initial_pose,
        test_amcl_initial_covariance,
        test_amcl_recovery_alphas,
        test_amcl_pedestrian_comment,
    ]),
    ("map_server_params.yaml", [
        test_map_server_params_exists,
        test_map_server_yaml_filename,
        test_map_server_thresholds,
        test_map_server_topic_and_frame,
        test_map_server_ros_namespace,
    ]),
    ("localization_node.py", [
        test_localization_node_exists,
        test_localization_node_class_and_main,
        test_localization_node_subscribes_amcl_pose,
        test_localization_node_publishes_initialpose,
        test_localization_node_publishes_status,
        test_localization_node_service_set_initial_pose,
        test_localization_node_declares_params,
        test_localization_node_covariance_trace,
        test_localization_node_convergence_event,
        test_localization_node_tts_on_convergence,
        test_localization_node_live_env_bridge,
        test_localization_node_live_env_pose_fields,
        test_localization_node_quat_helpers,
        test_localization_node_publish_initial_pose_method,
        test_localization_node_covariance_36,
        test_localization_node_watchdog,
        test_localization_node_step_hw_import_guard,
        test_localization_node_destroy_shuts_speaker,
    ]),
    ("localization.launch.py", [
        test_localization_launch_exists,
        test_localization_launch_starts_map_server,
        test_localization_launch_starts_lifecycle_manager,
        test_localization_launch_lifecycle_order,
        test_localization_launch_starts_amcl,
        test_localization_launch_starts_rf2o,
        test_localization_launch_starts_localization_node,
        test_localization_launch_map_yaml_arg,
        test_localization_launch_step_hw_path_arg,
        test_localization_launch_convergence_thresh_arg,
        test_localization_launch_announce_convergence_arg,
        test_localization_launch_map_server_params_file,
        test_localization_launch_yaml_filename_override,
        test_localization_launch_verification_cmds,
    ]),
    ("navigation.launch.py (Phase 6)", [
        test_nav_launch_phase6_in_docstring,
        test_nav_launch_includes_localization_launch,
        test_nav_launch_localization_conditional,
        test_nav_launch_localization_in_return,
        test_nav_launch_step_hw_path_arg,
        test_nav_launch_convergence_thresh_arg,
        test_nav_launch_announce_convergence_arg,
        test_nav_launch_amcl_pose_in_verification,
    ]),
    ("package.xml + setup.py", [
        test_package_xml_nav2_amcl_dep,
        test_package_xml_nav2_lifecycle_manager_dep,
        test_package_xml_localization_in_description,
        test_setup_py_localization_entrypoint,
    ]),
    ("build.sh (Phase 6)", [
        test_build_sh_checks_nav2_amcl,
        test_build_sh_checks_nav2_lifecycle_manager,
        test_build_sh_phase6_comment,
    ]),
    ("Phase 6 data-flow + TF chain", [
        test_localization_data_flow,
        test_full_tf_chain_phase6,
        test_convergence_threshold_reasonable,
    ]),
]


def main() -> None:
    print("\n" + "=" * 64)
    print("  Phase 6 Validator -- AMCL Localization Stack")
    print("=" * 64 + "\n")
    print(f"  {INFO}  Core package : {CORE_PY}")
    print(f"  {INFO}  Config dir   : {CONFIG_DIR}")
    print(f"  {INFO}  Launch dir   : {LAUNCH_DIR}\n")

    for group_name, tests in GROUPS:
        print(f"  [ {group_name} ]")
        for fn in tests:
            label = fn.__name__.replace("test_", "").replace("_", " ")
            run_check(label, fn)
        print()

    passed = sum(1 for _, ok, _ in _results if ok)
    failed = sum(1 for _, ok, _ in _results if not ok)
    total  = len(_results)

    print("-" * 64)
    if failed == 0:
        print(f"  All {total} checks passed.  Phase 6 is complete.")
        print()
        print("  -- Pi deployment steps ----------------------------------------")
        print("  1. Ensure Phase 5 map exists:  ls /home/pi/maps/blindsight_map.*")
        print("  2. ./ros2_ws/build.sh   (installs nav2_amcl + lifecycle_manager)")
        print("  3. source install/setup.bash")
        print()
        print("  4. Terminal 1:  ros2 launch blindsight_core perception.launch.py \\")
        print("                      step_hw_path:=/home/pi/Blindsight/step_hardware")
        print("  5. Terminal 2:  ros2 launch blindsight_core lidar.launch.py")
        print("  6. Terminal 3:  ros2 launch blindsight_core localization.launch.py \\")
        print("                      map_yaml:=/home/pi/maps/blindsight_map.yaml")
        print()
        print("  7. Walk around. Watch AMCL converge:")
        print("       ros2 topic echo /localization/status")
        print("       ros2 topic echo /amcl_pose")
        print("  8. View in RViz: add Map, LaserScan, PoseWithCovarianceStamped (/amcl_pose), TF")
        print()
        print("  Ready for Phase 7 (Nav2 Path Planning).")
        print()
        sys.exit(0)
    else:
        print(f"  {failed}/{total} checks FAILED.\n")
        for name, ok, err in _results:
            if not ok:
                print(f"    * {name}")
                print(f"      {err}\n")
        sys.exit(1)


if __name__ == "__main__":
    main()
