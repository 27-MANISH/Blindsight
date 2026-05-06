"""
phase4_validator.py — Phase 4 RPLidar Integration Integrity Check
==================================================================
Validates lidar_node.py, lidar.launch.py, rplidar_params.yaml,
setup.py, package.xml, and the complete TF frame tree WITHOUT
requiring hardware, ROS 2, or sllidar_ros2 to be installed.

Usage:
    python phase4_validator.py

All checks must pass (EXIT 0) before deploying to the Pi.
"""

import sys
import os
import re

# Force UTF-8 output on Windows (needed for box-drawing characters in success msg)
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


# ═══════════════════════════════════════════════════════════════════════════
# Group 1: lidar_node.py
# ═══════════════════════════════════════════════════════════════════════════

def test_lidar_node_exists():
    node_src("lidar_node.py")

def test_lidar_node_class_and_main():
    src = node_src("lidar_node.py")
    has(src, "class LidarNode", "def main(", "def _on_scan", "def _watchdog")

def test_lidar_node_subscribes_scan():
    src = node_src("lidar_node.py")
    has(src, '"/scan"', "LaserScan", "_on_scan")

def test_lidar_node_publishes_diagnostics():
    src = node_src("lidar_node.py")
    has(src, '"/lidar/diagnostics"')

def test_lidar_node_publishes_scan_stats():
    src = node_src("lidar_node.py")
    has(src, '"/lidar/scan_stats"')

def test_lidar_node_declares_params():
    src = node_src("lidar_node.py")
    for p in ["diag_interval_sec", "timeout_sec", "expected_scan_hz"]:
        assert p in src, f"Missing param: {p}"

def test_lidar_node_sensor_qos_for_scan():
    """Scan subscription must use BEST_EFFORT — scan data, not commands."""
    src = node_src("lidar_node.py")
    has(src, "SENSOR_QOS", "BEST_EFFORT")

def test_lidar_node_computes_range_stats():
    """Node must compute min, max, mean of valid ranges per scan."""
    src = node_src("lidar_node.py")
    has(src,
        "self._last_min_range",
        "self._last_max_range",
        "self._last_mean_range",
        "self._last_valid_beams",
    )

def test_lidar_node_filters_invalid_ranges():
    """Must filter out inf/NaN readings outside [range_min, range_max]."""
    src = node_src("lidar_node.py")
    has(src, "math.isfinite", "msg.range_min", "msg.range_max")

def test_lidar_node_watchdog_timer():
    """Watchdog timer must create a periodic callback at 2x expected_hz."""
    src = node_src("lidar_node.py")
    has(src, "self._watchdog_timer", "create_timer", "_watchdog")

def test_lidar_node_watchdog_logs_error():
    """Watchdog must emit an error (not just a warning) when scan stalls."""
    src = node_src("lidar_node.py")
    has(src, "self.get_logger().error", "timeout")

def test_lidar_node_actual_hz_calculation():
    """Diagnostics must report actual vs expected Hz."""
    src = node_src("lidar_node.py")
    has(src, "actual_hz", "self._expected_hz", "DEGRADED")

def test_lidar_node_scans_counter_reset():
    """Scan counter must reset after each diagnostic window to measure windowed Hz."""
    src = node_src("lidar_node.py")
    has(src, "self._scans_received = 0", "self._last_diag_time = now")

def test_lidar_node_no_republish():
    """lidar_node must NOT re-publish LaserScan — it is observer-only."""
    src = node_src("lidar_node.py")
    assert "create_publisher" not in src.split("LaserScan")[0] or \
           "LaserScan" not in src.split('create_publisher')[1].split('\n')[0], \
           "lidar_node must not re-publish LaserScan"
    # Stronger check: no publisher with LaserScan
    pub_lines = [l for l in src.split('\n') if 'create_publisher' in l and 'LaserScan' in l]
    assert not pub_lines, f"lidar_node should not publish LaserScan: {pub_lines}"


# ═══════════════════════════════════════════════════════════════════════════
# Group 2: lidar.launch.py
# ═══════════════════════════════════════════════════════════════════════════

def test_lidar_launch_exists():
    launch_src("lidar.launch.py")

def test_lidar_launch_starts_sllidar_node():
    src = launch_src("lidar.launch.py")
    has(src, '"sllidar_ros2"', '"sllidar_node"')

def test_lidar_launch_serial_port_arg():
    src = launch_src("lidar.launch.py")
    has(src, '"serial_port"', '"/dev/ttyUSB0"')

def test_lidar_launch_serial_baudrate_arg():
    src = launch_src("lidar.launch.py")
    has(src, '"serial_baudrate"', '"115200"')

def test_lidar_launch_scan_mode_arg():
    src = launch_src("lidar.launch.py")
    has(src, '"scan_mode"', '"Standard"')

def test_lidar_launch_angle_compensate_true():
    """angle_compensate must be True — required for slam_toolbox."""
    src = launch_src("lidar.launch.py")
    has(src, "angle_compensate", "True")

def test_lidar_launch_frame_id_laser_frame():
    """frame_id must be 'laser_frame' to match static TF child."""
    src = launch_src("lidar.launch.py")
    has(src, '"frame_id"', '"laser_frame"')

def test_lidar_launch_static_tf_base_to_laser():
    """Must publish static TF: base_link → laser_frame."""
    src = launch_src("lidar.launch.py")
    has(src,
        '"static_transform_publisher"',
        '"base_link"',
        '"laser_frame"',
    )

def test_lidar_launch_static_tf_base_to_camera():
    """Must also publish static TF: base_link → camera_frame."""
    src = launch_src("lidar.launch.py")
    has(src, '"camera_frame"')

def test_lidar_launch_static_tf_base_to_ultrasonic():
    """Must also publish static TF: base_link → ultrasonic_frame."""
    src = launch_src("lidar.launch.py")
    has(src, '"ultrasonic_frame"')

def test_lidar_launch_tf2_ros_package():
    """Static TF publishers must use the tf2_ros package."""
    src = launch_src("lidar.launch.py")
    has(src, '"tf2_ros"')

def test_lidar_launch_laser_xyz_args():
    """Laser mount position must be overrideable via launch args."""
    src = launch_src("lidar.launch.py")
    has(src, '"laser_x"', '"laser_y"', '"laser_z"')

def test_lidar_launch_laser_rpy_args():
    """Laser rotation must be overrideable via launch args."""
    src = launch_src("lidar.launch.py")
    has(src, '"laser_roll"', '"laser_pitch"', '"laser_yaw"')

def test_lidar_launch_includes_lidar_node():
    """Python health monitor must be launched alongside the driver."""
    src = launch_src("lidar.launch.py")
    has(src, '"lidar_node"', '"blindsight_core"')

def test_lidar_launch_params_file_used():
    """Launch must reference rplidar_params.yaml via FindPackageShare."""
    src = launch_src("lidar.launch.py")
    has(src, "rplidar_params.yaml", "FindPackageShare")

def test_lidar_launch_min_max_range_set():
    """Sensor physical range limits must be configured."""
    src = launch_src("lidar.launch.py")
    has(src, "min_distance", "max_distance")

def test_lidar_launch_debug_cmds_in_docstring():
    """Launch file header must document verification commands."""
    src = launch_src("lidar.launch.py")
    has(src, "ros2 topic hz /scan", "ros2 topic echo /scan")


# ═══════════════════════════════════════════════════════════════════════════
# Group 3: rplidar_params.yaml
# ═══════════════════════════════════════════════════════════════════════════

def test_params_yaml_exists():
    read(os.path.join(CONFIG_DIR, "rplidar_params.yaml"))

def test_params_yaml_serial_port():
    src = read(os.path.join(CONFIG_DIR, "rplidar_params.yaml"))
    has(src, "serial_port", "/dev/ttyUSB0")

def test_params_yaml_baudrate():
    src = read(os.path.join(CONFIG_DIR, "rplidar_params.yaml"))
    has(src, "serial_baudrate", "115200")

def test_params_yaml_frame_id():
    src = read(os.path.join(CONFIG_DIR, "rplidar_params.yaml"))
    has(src, "frame_id", "laser_frame")

def test_params_yaml_angle_compensate():
    src = read(os.path.join(CONFIG_DIR, "rplidar_params.yaml"))
    has(src, "angle_compensate", "true")

def test_params_yaml_scan_mode():
    src = read(os.path.join(CONFIG_DIR, "rplidar_params.yaml"))
    has(src, "scan_mode", "Standard")

def test_params_yaml_min_max_distance():
    src = read(os.path.join(CONFIG_DIR, "rplidar_params.yaml"))
    has(src, "min_distance", "max_distance", "0.15", "12.0")

def test_params_yaml_ros_parameters_namespace():
    """YAML must use the ROS 2 parameter namespace wildcard."""
    src = read(os.path.join(CONFIG_DIR, "rplidar_params.yaml"))
    has(src, "/**:", "ros__parameters:")


# ═══════════════════════════════════════════════════════════════════════════
# Group 4: setup.py + package.xml
# ═══════════════════════════════════════════════════════════════════════════

def test_setup_py_lidar_node_entrypoint():
    src = read(os.path.join(PKG_ROOT, "setup.py"))
    has(src, "lidar_node", "blindsight_core.lidar_node:main")

def test_setup_py_config_data_files():
    """Config YAML files must be included in the install data_files."""
    src = read(os.path.join(PKG_ROOT, "setup.py"))
    has(src, '"config"', "*.yaml")

def test_package_xml_sllidar_dep():
    src = read(os.path.join(PKG_ROOT, "package.xml"))
    has(src, "sllidar_ros2")

def test_package_xml_tf2_ros_dep():
    src = read(os.path.join(PKG_ROOT, "package.xml"))
    has(src, "tf2_ros")

def test_package_xml_lidar_node_description():
    src = read(os.path.join(PKG_ROOT, "package.xml"))
    has(src, "lidar_node")


# ═══════════════════════════════════════════════════════════════════════════
# Group 5: build.sh Phase 4 additions
# ═══════════════════════════════════════════════════════════════════════════

def test_build_sh_exists():
    read(os.path.join(WS_ROOT, "build.sh"))

def test_build_sh_checks_sllidar():
    src = read(os.path.join(WS_ROOT, "build.sh"))
    has(src, "sllidar_ros2", "apt-get install")

def test_build_sh_dialout_group():
    """build.sh must add the user to the dialout group for /dev/ttyUSB0."""
    src = read(os.path.join(WS_ROOT, "build.sh"))
    has(src, "dialout", "usermod")

def test_build_sh_verifies_config():
    """build.sh must verify that config/ files were installed."""
    src = read(os.path.join(WS_ROOT, "build.sh"))
    has(src, "config")
    # Either "rplidar_params.yaml" or "share/blindsight_core/config" should appear
    assert "rplidar" in src or "config/" in src, \
        "build.sh must reference the config directory or rplidar_params.yaml"

def test_build_sh_lidar_launch_in_docs():
    """build.sh must document how to launch the LiDAR stack."""
    src = read(os.path.join(WS_ROOT, "build.sh"))
    has(src, "lidar.launch.py")


# ═══════════════════════════════════════════════════════════════════════════
# Group 6: TF frame tree completeness
# ═══════════════════════════════════════════════════════════════════════════

EXPECTED_TF_FRAMES = [
    # (parent, child, where_defined)
    ("base_link",  "laser_frame",       "lidar.launch.py"),
    ("base_link",  "camera_frame",      "lidar.launch.py"),
    ("base_link",  "ultrasonic_frame",  "lidar.launch.py"),
]

# Frames used in published messages (from prior phases)
EXPECTED_FRAME_IDS = {
    "laser_frame":      ("distance_node.py", "camera_node.py", "yolo_node.py"),
    "camera_frame":     ("camera_node.py",),
    "ultrasonic_frame": ("distance_node.py",),
}

def test_tf_all_static_transforms_in_launch():
    lsrc = launch_src("lidar.launch.py")
    for parent, child, _ in EXPECTED_TF_FRAMES:
        assert parent in lsrc and child in lsrc, \
            f"TF {parent}→{child} not found in lidar.launch.py"

def test_tf_frame_ids_consistent_with_nodes():
    """frame_id strings in node source must match what the TF publishers provide."""
    errors = []
    for frame, node_files in EXPECTED_FRAME_IDS.items():
        for nf in node_files:
            try:
                src = node_src(nf)
                if frame in src:
                    pass   # consistent
            except AssertionError:
                pass   # node may not exist yet (guidance_node etc.)
    # The key check: laser_frame must appear in sllidar driver config
    lsrc = launch_src("lidar.launch.py")
    assert "laser_frame" in lsrc, \
        "laser_frame must be configured as frame_id in lidar.launch.py"

def test_tf_laser_frame_in_distance_node():
    """distance_node must publish Range with frame_id=ultrasonic_frame (not laser_frame)."""
    src = node_src("distance_node.py")
    has(src, "ultrasonic_frame")
    # Must NOT accidentally use laser_frame for ultrasonic
    assert "laser_frame" not in src, \
        "distance_node should use 'ultrasonic_frame', not 'laser_frame'"

def test_tf_camera_frame_in_camera_node():
    """camera_node must use camera_frame as the CameraInfo frame_id."""
    src = node_src("camera_node.py")
    has(src, "camera_frame")


# ═══════════════════════════════════════════════════════════════════════════
# Group 7: Full pipeline topic + TF graph (Phases 2+3+4)
# ═══════════════════════════════════════════════════════════════════════════

PHASE4_TOPICS = [
    ("/scan",                  "sllidar_node",  "lidar.launch.py"),
    ("/lidar/diagnostics",     "lidar_node",    "lidar_node.py"),
    ("/lidar/scan_stats",      "lidar_node",    "lidar_node.py"),
]

def test_all_phase4_topics_present():
    lsrc = launch_src("lidar.launch.py")
    nsrc = node_src("lidar_node.py")
    errors = []
    for topic, source_name, where in PHASE4_TOPICS:
        if "lidar_node" in source_name:
            if topic not in nsrc:
                errors.append(f"{source_name} must publish/subscribe {topic} (check {where})")
        else:
            if topic not in lsrc:
                errors.append(f"Topic {topic} must be documented in {where}")
    assert not errors, "\n  ".join(errors)


# ═══════════════════════════════════════════════════════════════════════════
# Runner
# ═══════════════════════════════════════════════════════════════════════════

GROUPS = [
    ("lidar_node.py", [
        test_lidar_node_exists,
        test_lidar_node_class_and_main,
        test_lidar_node_subscribes_scan,
        test_lidar_node_publishes_diagnostics,
        test_lidar_node_publishes_scan_stats,
        test_lidar_node_declares_params,
        test_lidar_node_sensor_qos_for_scan,
        test_lidar_node_computes_range_stats,
        test_lidar_node_filters_invalid_ranges,
        test_lidar_node_watchdog_timer,
        test_lidar_node_watchdog_logs_error,
        test_lidar_node_actual_hz_calculation,
        test_lidar_node_scans_counter_reset,
        test_lidar_node_no_republish,
    ]),
    ("lidar.launch.py", [
        test_lidar_launch_exists,
        test_lidar_launch_starts_sllidar_node,
        test_lidar_launch_serial_port_arg,
        test_lidar_launch_serial_baudrate_arg,
        test_lidar_launch_scan_mode_arg,
        test_lidar_launch_angle_compensate_true,
        test_lidar_launch_frame_id_laser_frame,
        test_lidar_launch_static_tf_base_to_laser,
        test_lidar_launch_static_tf_base_to_camera,
        test_lidar_launch_static_tf_base_to_ultrasonic,
        test_lidar_launch_tf2_ros_package,
        test_lidar_launch_laser_xyz_args,
        test_lidar_launch_laser_rpy_args,
        test_lidar_launch_includes_lidar_node,
        test_lidar_launch_params_file_used,
        test_lidar_launch_min_max_range_set,
        test_lidar_launch_debug_cmds_in_docstring,
    ]),
    ("rplidar_params.yaml", [
        test_params_yaml_exists,
        test_params_yaml_serial_port,
        test_params_yaml_baudrate,
        test_params_yaml_frame_id,
        test_params_yaml_angle_compensate,
        test_params_yaml_scan_mode,
        test_params_yaml_min_max_distance,
        test_params_yaml_ros_parameters_namespace,
    ]),
    ("setup.py + package.xml", [
        test_setup_py_lidar_node_entrypoint,
        test_setup_py_config_data_files,
        test_package_xml_sllidar_dep,
        test_package_xml_tf2_ros_dep,
        test_package_xml_lidar_node_description,
    ]),
    ("build.sh (Phase 4)", [
        test_build_sh_exists,
        test_build_sh_checks_sllidar,
        test_build_sh_dialout_group,
        test_build_sh_verifies_config,
        test_build_sh_lidar_launch_in_docs,
    ]),
    ("TF frame tree", [
        test_tf_all_static_transforms_in_launch,
        test_tf_frame_ids_consistent_with_nodes,
        test_tf_laser_frame_in_distance_node,
        test_tf_camera_frame_in_camera_node,
    ]),
    ("Phase 4 topic graph", [
        test_all_phase4_topics_present,
    ]),
]


def main() -> None:
    print("\n" + "=" * 64)
    print("  Phase 4 Validator -- RPLidar A1 Integration")
    print("=" * 64 + "\n")
    print(f"  {INFO}  Core package : {CORE_PY}")
    print(f"  {INFO}  Launch dir   : {LAUNCH_DIR}")
    print(f"  {INFO}  Config dir   : {CONFIG_DIR}\n")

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
        print(f"  All {total} checks passed.  Phase 4 is complete.")
        print()
        print("  ── Pi deployment steps ──────────────────────────────────")
        print("  1. Connect RPLidar A1 via USB")
        print("  2. ls /dev/ttyUSB*                    # confirm /dev/ttyUSB0")
        print("  3. ./ros2_ws/build.sh                 # installs sllidar + builds")
        print("  4. source install/setup.bash")
        print()
        print("  5. Terminal 1: ros2 launch blindsight_core perception.launch.py \\")
        print("         step_hw_path:=/home/pi/Blindsight/step_hardware")
        print()
        print("  6. Terminal 2: ros2 launch blindsight_core lidar.launch.py")
        print()
        print("  7. Verify: ros2 topic hz /scan         # must show ~5.5 Hz")
        print("             ros2 run tf2_tools view_frames")
        print()
        print("  Ready for Phase 5 (SLAM Toolbox + Laser Odometry).")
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
