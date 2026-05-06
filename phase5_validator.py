"""
phase5_validator.py — Phase 5 SLAM Stack Integrity Check
=========================================================
Validates rf2o_params.yaml, slam_toolbox_params.yaml, map_saver_node.py,
slam.launch.py, navigation.launch.py, package.xml, setup.py, and build.sh
WITHOUT requiring ROS 2, rf2o, or slam_toolbox to be installed.

Usage:
    python phase5_validator.py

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
# Group 1: rf2o_params.yaml
# ═══════════════════════════════════════════════════════════════════════════

def test_rf2o_params_exists():
    config_src("rf2o_params.yaml")

def test_rf2o_scan_topic():
    has(config_src("rf2o_params.yaml"), "laser_scan_topic", "/scan")

def test_rf2o_odom_topic():
    has(config_src("rf2o_params.yaml"), "odom_topic", "/odom")

def test_rf2o_base_frame():
    has(config_src("rf2o_params.yaml"), "base_frame_id", "base_link")

def test_rf2o_odom_frame():
    has(config_src("rf2o_params.yaml"), "odom_frame_id", "odom")

def test_rf2o_freq():
    """Frequency must match the RPLidar A1 scan rate (5.5 Hz)."""
    src = config_src("rf2o_params.yaml")
    has(src, "freq:", "5.5")

def test_rf2o_publish_tf():
    """Must publish odom→base_link TF."""
    has(config_src("rf2o_params.yaml"), "publish_tf", "true")

def test_rf2o_range_min_max():
    src = config_src("rf2o_params.yaml")
    has(src, "range_min", "range_max")

def test_rf2o_ros_namespace():
    has(config_src("rf2o_params.yaml"), "rf2o_laser_odometry:", "ros__parameters:")

def test_rf2o_walking_gait_comment():
    """Must document walking gait tuning rationale."""
    src = config_src("rf2o_params.yaml")
    has(src, "walking", "gait")


# ═══════════════════════════════════════════════════════════════════════════
# Group 2: slam_toolbox_params.yaml
# ═══════════════════════════════════════════════════════════════════════════

def test_slam_params_exists():
    config_src("slam_toolbox_params.yaml")

def test_slam_solver_plugin():
    """Must use CeresSolver — most accurate for indoor mapping."""
    src = config_src("slam_toolbox_params.yaml")
    has(src, "solver_plugin", "CeresSolver")

def test_slam_mode_mapping():
    has(config_src("slam_toolbox_params.yaml"), "mode:", "mapping")

def test_slam_scan_topic():
    has(config_src("slam_toolbox_params.yaml"), "scan_topic", "/scan")

def test_slam_odom_topic():
    has(config_src("slam_toolbox_params.yaml"), "odom_topic", "/odom")

def test_slam_map_topic():
    has(config_src("slam_toolbox_params.yaml"), "map_topic", "/map")

def test_slam_frame_ids():
    src = config_src("slam_toolbox_params.yaml")
    has(src,
        "map_frame:    map",
        "odom_frame:   odom",
        "base_frame:   base_link",
        "scan_frame:   laser_frame",
    )

def test_slam_resolution():
    """5 cm/cell — optimal for RPLidar A1 angular resolution."""
    src = config_src("slam_toolbox_params.yaml")
    has(src, "resolution:", "0.05")

def test_slam_max_laser_range():
    """Max range must match rf2o_params.yaml and RPLidar spec."""
    has(config_src("slam_toolbox_params.yaml"), "max_laser_range", "8.0")

def test_slam_minimum_score():
    """Minimum loop closure score must be set (conservative = 0.6)."""
    has(config_src("slam_toolbox_params.yaml"), "minimum_score", "0.6")

def test_slam_use_scan_matching():
    has(config_src("slam_toolbox_params.yaml"), "use_scan_matching", "true")

def test_slam_transform_publish_period():
    """TF must be published at >= 20 Hz for smooth RViz."""
    src = config_src("slam_toolbox_params.yaml")
    has(src, "transform_publish_period", "0.02")

def test_slam_serialize_map_path():
    """Pose graph serialization path must be set for resume-after-reboot."""
    has(config_src("slam_toolbox_params.yaml"), "serialize_map_path", "/home/pi/maps")

def test_slam_async_stack_size():
    """stack_size_to_use must be set for the async solver thread."""
    has(config_src("slam_toolbox_params.yaml"), "stack_size_to_use")

def test_slam_loop_search_params():
    src = config_src("slam_toolbox_params.yaml")
    has(src, "loop_search_space_dimension", "link_scan_maximum_distance")

def test_slam_namespace():
    has(config_src("slam_toolbox_params.yaml"), "slam_toolbox:", "ros__parameters:")


# ═══════════════════════════════════════════════════════════════════════════
# Group 3: map_saver_node.py
# ═══════════════════════════════════════════════════════════════════════════

def test_map_saver_node_exists():
    node_src("map_saver_node.py")

def test_map_saver_node_class_and_main():
    src = node_src("map_saver_node.py")
    has(src, "class MapSaverNode", "def main(", "def _trigger_save",
           "def destroy_node")

def test_map_saver_node_subscribes_map():
    src = node_src("map_saver_node.py")
    has(src, '"/map"', "OccupancyGrid", "_on_map")

def test_map_saver_node_service_save_now():
    """Must expose /map_saver/save_now Trigger service for manual saves."""
    src = node_src("map_saver_node.py")
    has(src, '"/map_saver/save_now"', "Trigger", "_on_save_now")

def test_map_saver_node_client_save_map():
    """Must call /map_saver/save_map from nav2_map_server."""
    src = node_src("map_saver_node.py")
    has(src, '"/map_saver/save_map"', "SaveMap")

def test_map_saver_node_publishes_status():
    src = node_src("map_saver_node.py")
    has(src, '"/map_saver/status"')

def test_map_saver_node_declares_params():
    src = node_src("map_saver_node.py")
    for p in ["map_dir", "map_name", "save_interval_sec", "map_topic",
              "free_threshold", "occupied_threshold", "image_format"]:
        assert p in src, f"Missing param: {p}"

def test_map_saver_node_auto_save_timer():
    src = node_src("map_saver_node.py")
    has(src, "_auto_save_timer", "create_timer", "_auto_save")

def test_map_saver_node_shutdown_save():
    """Must save map on destroy_node/shutdown."""
    src = node_src("map_saver_node.py")
    has(src, "def destroy_node", "Shutdown save", "_trigger_save")

def test_map_saver_node_mkdir():
    """Must create map_dir if it doesn't exist."""
    has(node_src("map_saver_node.py"), "os.makedirs", "exist_ok=True")

def test_map_saver_node_cli_fallback():
    """Must include a CLI fallback when nav2_msgs is unavailable."""
    src = node_src("map_saver_node.py")
    has(src, "_save_via_cli", "map_saver_cli")

def test_map_saver_node_saves_counter():
    has(node_src("map_saver_node.py"), "_saves_total", "_last_save_time")

def test_map_saver_node_thread_safe():
    """Save trigger must be thread-safe with a lock."""
    has(node_src("map_saver_node.py"), "_save_lock", "threading.Lock()", "with self._save_lock:")

def test_map_saver_node_correct_thresholds():
    """Free/occupied thresholds must match ROS nav conventions."""
    src = node_src("map_saver_node.py")
    has(src, "0.196", "0.65")

def test_map_saver_node_wait_for_service():
    """Must check that /map_saver/save_map service is available before calling."""
    has(node_src("map_saver_node.py"), "wait_for_service", "timeout_sec=2.0")


# ═══════════════════════════════════════════════════════════════════════════
# Group 4: slam.launch.py
# ═══════════════════════════════════════════════════════════════════════════

def test_slam_launch_exists():
    launch_src("slam.launch.py")

def test_slam_launch_starts_rf2o():
    src = launch_src("slam.launch.py")
    has(src, '"rf2o_laser_odometry"', '"rf2o_laser_odometry_node"')

def test_slam_launch_starts_slam_toolbox():
    src = launch_src("slam.launch.py")
    has(src, '"slam_toolbox"', '"async_slam_toolbox_node"')

def test_slam_launch_starts_map_saver_server():
    src = launch_src("slam.launch.py")
    has(src, '"nav2_map_server"', '"map_saver_server"')

def test_slam_launch_starts_map_saver_node():
    src = launch_src("slam.launch.py")
    has(src, '"map_saver_node"', '"blindsight_core"')

def test_slam_launch_passes_rf2o_params():
    src = launch_src("slam.launch.py")
    has(src, "rf2o_params.yaml", "FindPackageShare")

def test_slam_launch_passes_slam_params():
    src = launch_src("slam.launch.py")
    has(src, "slam_toolbox_params.yaml")

def test_slam_launch_map_dir_arg():
    has(launch_src("slam.launch.py"), '"map_dir"', '"/home/pi/maps"')

def test_slam_launch_map_name_arg():
    has(launch_src("slam.launch.py"), '"map_name"', '"blindsight_map"')

def test_slam_launch_save_interval_arg():
    has(launch_src("slam.launch.py"), '"save_interval_sec"')

def test_slam_launch_serialize_map_path_arg():
    has(launch_src("slam.launch.py"), '"serialize_map_path"')

def test_slam_launch_use_sim_time_arg():
    has(launch_src("slam.launch.py"), '"use_sim_time"', '"false"')

def test_slam_launch_data_flow_in_docstring():
    """Launch docstring must describe the /scan→rf2o→/odom→slam_toolbox→/map flow."""
    src = launch_src("slam.launch.py")
    has(src, "/odom", "/map", "rf2o", "slam_toolbox")

def test_slam_launch_verification_cmds():
    src = launch_src("slam.launch.py")
    has(src, "ros2 topic hz /odom", "ros2 topic hz /map")


# ═══════════════════════════════════════════════════════════════════════════
# Group 5: navigation.launch.py (upgraded from stub)
# ═══════════════════════════════════════════════════════════════════════════

def test_nav_launch_exists():
    launch_src("navigation.launch.py")

def test_nav_launch_includes_slam_launch():
    """navigation.launch.py must include slam.launch.py."""
    src = launch_src("navigation.launch.py")
    has(src, "slam.launch.py", "IncludeLaunchDescription")

def test_nav_launch_includes_lidar_conditionally():
    src = launch_src("navigation.launch.py")
    has(src, "lidar.launch.py", "include_lidar", "IfCondition")

def test_nav_launch_mode_arg():
    """Must support mode=slam and mode=localization."""
    src = launch_src("navigation.launch.py")
    has(src, '"mode"', "'slam'", "'localization'")

def test_nav_launch_map_yaml_arg():
    has(launch_src("navigation.launch.py"), '"map_yaml"')

def test_nav_launch_slam_conditional():
    """slam.launch.py must only run when mode=slam."""
    src = launch_src("navigation.launch.py")
    has(src, "PythonExpression", "'slam'")

def test_nav_launch_nav2_stub_present():
    """Nav2 stub must be in the file (commented) with Phase 7 label."""
    src = launch_src("navigation.launch.py")
    has(src, "Phase 7", "nav2_bringup")

def test_nav_launch_guidance_stub_present():
    """Guidance stub must be in the file with Phase 8 label."""
    src = launch_src("navigation.launch.py")
    has(src, "Phase 8", "guidance")


# ═══════════════════════════════════════════════════════════════════════════
# Group 6: package.xml + setup.py
# ═══════════════════════════════════════════════════════════════════════════

def test_package_xml_rf2o_dep():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "rf2o_laser_odometry")

def test_package_xml_slam_toolbox_dep():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "slam_toolbox")

def test_package_xml_nav2_map_server_dep():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "nav2_map_server")

def test_package_xml_nav2_msgs_dep():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "nav2_msgs")

def test_package_xml_map_saver_in_description():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "map_saver_node")

def test_setup_py_map_saver_entrypoint():
    src = read(os.path.join(PKG_ROOT, "setup.py"))
    has(src, "map_saver_node", "blindsight_core.map_saver_node:main")


# ═══════════════════════════════════════════════════════════════════════════
# Group 7: build.sh Phase 5 additions
# ═══════════════════════════════════════════════════════════════════════════

def test_build_sh_checks_rf2o():
    has(read(os.path.join(WS_ROOT, "build.sh")), "rf2o_laser_odometry")

def test_build_sh_checks_slam_toolbox():
    has(read(os.path.join(WS_ROOT, "build.sh")), "slam_toolbox")

def test_build_sh_checks_nav2_map_server():
    has(read(os.path.join(WS_ROOT, "build.sh")), "nav2_map_server")

def test_build_sh_creates_map_dir():
    """build.sh must create /home/pi/maps if it doesn't exist."""
    src = read(os.path.join(WS_ROOT, "build.sh"))
    has(src, "/home/pi/maps", "mkdir -p")

def test_build_sh_slam_launch_in_docs():
    has(read(os.path.join(WS_ROOT, "build.sh")), "slam.launch.py")

def test_build_sh_odom_topic_in_docs():
    has(read(os.path.join(WS_ROOT, "build.sh")), "/odom")

def test_build_sh_map_topic_in_docs():
    has(read(os.path.join(WS_ROOT, "build.sh")), "/map")


# ═══════════════════════════════════════════════════════════════════════════
# Group 8: Full SLAM data-flow graph
# ═══════════════════════════════════════════════════════════════════════════

SLAM_FLOWS = [
    # (publisher_source, subscriber_source, topic)
    ("sllidar_node [lidar.launch.py]",  "rf2o_params.yaml",          "/scan"),
    ("rf2o_laser_odometry [rf2o_params]", "slam_toolbox_params.yaml",  "/odom"),
    ("slam_toolbox [slam_params]",       "map_saver_node.py",          "/map"),
]

def test_slam_data_flow():
    """All SLAM topics must be referenced in the right config/node files."""
    errors = []

    rf2o  = config_src("rf2o_params.yaml")
    slam  = config_src("slam_toolbox_params.yaml")
    saver = node_src("map_saver_node.py")
    slam_launch = launch_src("slam.launch.py")

    # /scan → rf2o
    if "/scan" not in rf2o:
        errors.append("rf2o_params.yaml must reference /scan")

    # /odom → slam_toolbox
    if "/odom" not in slam:
        errors.append("slam_toolbox_params.yaml must reference /odom")

    # /map → map_saver_node
    if '"/map"' not in saver:
        errors.append("map_saver_node.py must subscribe to /map")

    # All appear in slam.launch.py
    for topic in ["/odom", "/map"]:
        if topic not in slam_launch:
            errors.append(f"slam.launch.py must document/use {topic}")

    assert not errors, "\n  ".join(errors)

def test_tf_chain_complete():
    """
    Full TF chain after Phase 5:
    map → odom (slam_toolbox) → base_link (rf2o) → {laser_frame, camera_frame, ultrasonic_frame}
    All frame names must be consistent across config files.
    """
    rf2o = config_src("rf2o_params.yaml")
    slam = config_src("slam_toolbox_params.yaml")

    # rf2o produces: odom → base_link
    has(rf2o, "odom_frame_id", "base_frame_id")

    # slam_toolbox consumes odom, base_link; produces map → odom
    has(slam, "map_frame:    map", "odom_frame:   odom", "base_frame:   base_link")

    # Frames must agree
    assert "base_link" in rf2o and "base_link" in slam, \
        "base_link must appear in both rf2o and slam_toolbox params"
    assert "odom" in rf2o and "odom" in slam, \
        "odom frame must appear in both rf2o and slam_toolbox params"


# ═══════════════════════════════════════════════════════════════════════════
# Runner
# ═══════════════════════════════════════════════════════════════════════════

GROUPS = [
    ("rf2o_params.yaml", [
        test_rf2o_params_exists,
        test_rf2o_scan_topic,
        test_rf2o_odom_topic,
        test_rf2o_base_frame,
        test_rf2o_odom_frame,
        test_rf2o_freq,
        test_rf2o_publish_tf,
        test_rf2o_range_min_max,
        test_rf2o_ros_namespace,
        test_rf2o_walking_gait_comment,
    ]),
    ("slam_toolbox_params.yaml", [
        test_slam_params_exists,
        test_slam_solver_plugin,
        test_slam_mode_mapping,
        test_slam_scan_topic,
        test_slam_odom_topic,
        test_slam_map_topic,
        test_slam_frame_ids,
        test_slam_resolution,
        test_slam_max_laser_range,
        test_slam_minimum_score,
        test_slam_use_scan_matching,
        test_slam_transform_publish_period,
        test_slam_serialize_map_path,
        test_slam_async_stack_size,
        test_slam_loop_search_params,
        test_slam_namespace,
    ]),
    ("map_saver_node.py", [
        test_map_saver_node_exists,
        test_map_saver_node_class_and_main,
        test_map_saver_node_subscribes_map,
        test_map_saver_node_service_save_now,
        test_map_saver_node_client_save_map,
        test_map_saver_node_publishes_status,
        test_map_saver_node_declares_params,
        test_map_saver_node_auto_save_timer,
        test_map_saver_node_shutdown_save,
        test_map_saver_node_mkdir,
        test_map_saver_node_cli_fallback,
        test_map_saver_node_saves_counter,
        test_map_saver_node_thread_safe,
        test_map_saver_node_correct_thresholds,
        test_map_saver_node_wait_for_service,
    ]),
    ("slam.launch.py", [
        test_slam_launch_exists,
        test_slam_launch_starts_rf2o,
        test_slam_launch_starts_slam_toolbox,
        test_slam_launch_starts_map_saver_server,
        test_slam_launch_starts_map_saver_node,
        test_slam_launch_passes_rf2o_params,
        test_slam_launch_passes_slam_params,
        test_slam_launch_map_dir_arg,
        test_slam_launch_map_name_arg,
        test_slam_launch_save_interval_arg,
        test_slam_launch_serialize_map_path_arg,
        test_slam_launch_use_sim_time_arg,
        test_slam_launch_data_flow_in_docstring,
        test_slam_launch_verification_cmds,
    ]),
    ("navigation.launch.py", [
        test_nav_launch_exists,
        test_nav_launch_includes_slam_launch,
        test_nav_launch_includes_lidar_conditionally,
        test_nav_launch_mode_arg,
        test_nav_launch_map_yaml_arg,
        test_nav_launch_slam_conditional,
        test_nav_launch_nav2_stub_present,
        test_nav_launch_guidance_stub_present,
    ]),
    ("package.xml + setup.py", [
        test_package_xml_rf2o_dep,
        test_package_xml_slam_toolbox_dep,
        test_package_xml_nav2_map_server_dep,
        test_package_xml_nav2_msgs_dep,
        test_package_xml_map_saver_in_description,
        test_setup_py_map_saver_entrypoint,
    ]),
    ("build.sh (Phase 5)", [
        test_build_sh_checks_rf2o,
        test_build_sh_checks_slam_toolbox,
        test_build_sh_checks_nav2_map_server,
        test_build_sh_creates_map_dir,
        test_build_sh_slam_launch_in_docs,
        test_build_sh_odom_topic_in_docs,
        test_build_sh_map_topic_in_docs,
    ]),
    ("SLAM data-flow graph", [
        test_slam_data_flow,
        test_tf_chain_complete,
    ]),
]


def main() -> None:
    print("\n" + "=" * 64)
    print("  Phase 5 Validator -- SLAM Stack (rf2o + slam_toolbox)")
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
        print(f"  All {total} checks passed.  Phase 5 is complete.")
        print()
        print("  -- Pi deployment steps ----------------------------------------")
        print("  1. ./ros2_ws/build.sh   (installs rf2o + slam_toolbox + nav2)")
        print("  2. source install/setup.bash")
        print()
        print("  3. Terminal 1:  ros2 launch blindsight_core perception.launch.py \\")
        print("                      step_hw_path:=/home/pi/Blindsight/step_hardware")
        print("  4. Terminal 2:  ros2 launch blindsight_core lidar.launch.py")
        print("  5. Terminal 3:  ros2 launch blindsight_core slam.launch.py")
        print()
        print("  6. Walk around to build the map.")
        print("  7. Save map manually:")
        print("       ros2 service call /map_saver/save_now std_srvs/srv/Trigger '{}'")
        print("  8. Verify:  ls /home/pi/maps/          # blindsight_map.pgm + .yaml")
        print("              ros2 run tf2_tools view_frames")
        print()
        print("  Ready for Phase 6 (AMCL Localization).")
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
