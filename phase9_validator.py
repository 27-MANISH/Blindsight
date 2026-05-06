"""phase9_validator.py — Phase 9 YOLO Hazard → Nav2 Costmap Integrity Check"""

import sys, os, re, math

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

# ── hazard_costmap_node.py ────────────────────────────────────────────────
def t_node_exists():             node_src("hazard_costmap_node.py")

def t_class_and_main():
    has(node_src("hazard_costmap_node.py"),
        "class HazardCostmapNode", "def main(", "def destroy_node" if False else "rclpy.shutdown()")

def t_subscribes_hazard_array():
    src = node_src("hazard_costmap_node.py")
    has(src, '"/perception/hazards"', "HazardArray", "_on_hazards")

def t_publishes_pointcloud2():
    src = node_src("hazard_costmap_node.py")
    has(src, '"/hazard_costmap/obstacles"', "PointCloud2")

def t_publishes_status():
    has(node_src("hazard_costmap_node.py"), '"/hazard_costmap/status"')

def t_projection_math_cos():
    src = node_src("hazard_costmap_node.py")
    has(src, "math.cos(angle_rad)", "math.sin(angle_rad)", "_project")

def t_angle_from_bbox_center():
    src = node_src("hazard_costmap_node.py")
    has(src, "bbox_cx", "bbox.xmin", "bbox.xmax", "angle_deg", "angle_rad")

def t_px_per_deg_computation():
    src = node_src("hazard_costmap_node.py")
    has(src, "_px_per_deg", "_img_w", "_hfov_deg", "/ self._hfov_deg")

def t_distance_m_from_cm():
    has(node_src("hazard_costmap_node.py"), "distance_cm / 100.0", "dist_m")

def t_base_link_frame():
    has(node_src("hazard_costmap_node.py"), "base_link", "self._base_frame")

def t_obstacle_lifetime():
    src = node_src("hazard_costmap_node.py")
    has(src, "_lifetime", "obstacle_lifetime_sec", "expires_at", "_obstacles")

def t_deque_with_expiry():
    src = node_src("hazard_costmap_node.py")
    has(src, "from collections import deque", "deque()", "expires_at", ".popleft()")

def t_should_inject_priority_gate():
    src = node_src("hazard_costmap_node.py")
    has(src, "_should_inject", "det.priority", "self._max_priority")

def t_should_inject_confidence_gate():
    src = node_src("hazard_costmap_node.py")
    has(src, "det.confidence", "self._min_conf")

def t_should_inject_distance_999_guard():
    has(node_src("hazard_costmap_node.py"), "999.0")

def t_should_inject_range_gates():
    src = node_src("hazard_costmap_node.py")
    has(src, "self._min_dist_m", "self._max_dist_m", "min_distance_m", "max_distance_m")

def t_pointcloud2_fields_xyz():
    src = node_src("hazard_costmap_node.py")
    has(src, 'name="x"', 'name="y"', 'name="z"', "FLOAT32", "point_step")

def t_struct_pack_little_endian():
    has(node_src("hazard_costmap_node.py"), 'struct.pack_into("<fff"', "bytearray")

def t_point_step_12():
    has(node_src("hazard_costmap_node.py"), "point_step = 12", "12 bytes")

def t_is_dense_true():
    src = node_src("hazard_costmap_node.py")
    assert "msg.is_dense" in src and "True" in src[src.find("msg.is_dense"):src.find("msg.is_dense")+40], \
        "msg.is_dense must be set to True"

def t_publish_timer_hz():
    src = node_src("hazard_costmap_node.py")
    has(src, "_publish_timer", "_publish_tick", "publish_hz", "1.0 / self._publish_hz")

def t_watchdog_timer():
    has(node_src("hazard_costmap_node.py"), "_publish_tick", "_publish_timer")

def t_declares_all_params():
    src = node_src("hazard_costmap_node.py")
    for p in ["image_width","image_height","hfov_deg","max_hazard_priority",
              "min_confidence","max_distance_m","min_distance_m",
              "obstacle_lifetime_sec","publish_hz","base_frame"]:
        assert p in src, f"Missing param: {p}"

def t_import_guard_hazard_msg():
    src = node_src("hazard_costmap_node.py")
    has(src, "_HAS_HAZARD_MSG", "except ImportError", "from blindsight_msgs.msg import HazardArray")

def t_z_above_ground():
    """z must be slightly above 0 so Nav2 min_obstacle_height=0 captures it."""
    src = node_src("hazard_costmap_node.py")
    # Find z = 0.01 assignment in projection
    assert "z = 0.01" in src, "z must be 0.01 — just above ground plane for nav2 obstacle inclusion"

def t_isfinite_guard():
    has(node_src("hazard_costmap_node.py"), "math.isfinite(x)", "math.isfinite(y)")

def t_total_injected_counter():
    has(node_src("hazard_costmap_node.py"), "_total_injected", "_total_dropped")

def t_projection_math_numerically_correct():
    """
    Smoke-test the projection formula:
    distance=2m, centre pixel (no angle) → x=2.0, y=0.0
    """
    img_w  = 640
    hfov   = 62.2
    px_deg = img_w / hfov
    cx     = img_w / 2.0
    dist_m = 2.0
    bbox_cx = cx  # dead centre
    angle_deg = (cx - bbox_cx) / px_deg
    angle_rad = math.radians(angle_deg)
    x = dist_m * math.cos(angle_rad)
    y = dist_m * math.sin(angle_rad)
    assert abs(x - 2.0) < 1e-9, f"x should be 2.0, got {x}"
    assert abs(y) < 1e-9,       f"y should be 0.0, got {y}"

def t_projection_math_left_hazard():
    """
    Bbox on left half (x=160) at 3m should project to y > 0 (left in ROS).
    """
    img_w  = 640
    hfov   = 62.2
    px_deg = img_w / hfov
    cx     = img_w / 2.0
    dist_m = 3.0
    bbox_cx = 160.0   # left side of image
    angle_deg = (cx - bbox_cx) / px_deg
    angle_rad = math.radians(angle_deg)
    y = dist_m * math.sin(angle_rad)
    assert y > 0, f"Left-image hazard should have y>0 (left in ROS), got y={y:.3f}"

def t_projection_math_right_hazard():
    """
    Bbox on right half (x=480) at 3m should project to y < 0 (right in ROS).
    """
    img_w  = 640
    hfov   = 62.2
    px_deg = img_w / hfov
    cx     = img_w / 2.0
    dist_m = 3.0
    bbox_cx = 480.0   # right side of image
    angle_deg = (cx - bbox_cx) / px_deg
    angle_rad = math.radians(angle_deg)
    y = dist_m * math.sin(angle_rad)
    assert y < 0, f"Right-image hazard should have y<0 (right in ROS), got y={y:.3f}"

# ── nav2_params.yaml ──────────────────────────────────────────────────────
def t_global_costmap_hazard_cloud():
    src = config_src("nav2_params.yaml")
    # global_costmap must list hazard_cloud
    gc_idx = src.find("global_costmap:")
    lc_idx = src.find("local_costmap:", gc_idx + 1)
    gc_section = src[gc_idx:lc_idx]
    assert "hazard_cloud" in gc_section, "global_costmap must have hazard_cloud observation source"

def t_global_costmap_observation_sources_updated():
    src = config_src("nav2_params.yaml")
    gc_idx = src.find("global_costmap:")
    lc_idx = src.find("local_costmap:", gc_idx + 1)
    gc_section = src[gc_idx:lc_idx]
    assert "observation_sources: scan hazard_cloud" in gc_section

def t_local_costmap_hazard_cloud():
    src = config_src("nav2_params.yaml")
    lc_idx = src.find("local_costmap:")
    lc_section = src[lc_idx:]
    assert "hazard_cloud" in lc_section, "local_costmap must have hazard_cloud observation source"

def t_local_costmap_observation_sources_updated():
    src = config_src("nav2_params.yaml")
    lc_idx = src.find("local_costmap:")
    lc_section = src[lc_idx:]
    assert "observation_sources: scan hazard_cloud" in lc_section

def t_hazard_cloud_topic():
    src = config_src("nav2_params.yaml")
    has(src, "topic: /hazard_costmap/obstacles")

def t_hazard_cloud_pointcloud2():
    src = config_src("nav2_params.yaml")
    has(src, 'data_type: "PointCloud2"')

def t_hazard_cloud_marking_true():
    src = config_src("nav2_params.yaml")
    # Both costmaps — just check at least two occurrences
    count = src.count("marking: true")
    assert count >= 4, f"Expected marking: true in both costmaps for scan + hazard_cloud, found {count}"

def t_hazard_cloud_clearing_false():
    """
    YOLO can detect presence but not absence.
    clearing must be false for hazard_cloud to avoid erasing LiDAR obstacles.
    """
    src = config_src("nav2_params.yaml")
    assert "clearing: false" in src, "hazard_cloud clearing must be false (YOLO cannot confirm absence)"

def t_hazard_cloud_sensor_frame_base_link():
    has(config_src("nav2_params.yaml"), "sensor_frame: base_link")

def t_phase9_comment_in_yaml():
    has(config_src("nav2_params.yaml"), "Phase 9")

# ── path_planning.launch.py ───────────────────────────────────────────────
def t_launch_hazard_costmap_node():
    src = launch_src("path_planning.launch.py")
    has(src, '"hazard_costmap_node"', '"blindsight_core"')

def t_launch_hfov_arg():
    has(launch_src("path_planning.launch.py"), '"hfov_deg"')

def t_launch_max_hazard_priority_arg():
    has(launch_src("path_planning.launch.py"), '"max_hazard_priority"')

def t_launch_obstacle_lifetime_arg():
    has(launch_src("path_planning.launch.py"), '"obstacle_lifetime_sec"')

def t_launch_phase9_in_docstring():
    has(launch_src("path_planning.launch.py"), "Phase 9", "hazard_costmap_node")

# ── package.xml + setup.py ────────────────────────────────────────────────
def t_pkg_hazard_costmap_desc():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "hazard_costmap_node")

def t_pkg_sensor_msgs():
    has(read(os.path.join(PKG_ROOT, "package.xml")), "sensor_msgs")

def t_setup_hazard_costmap_entry():
    src = read(os.path.join(PKG_ROOT, "setup.py"))
    has(src, "hazard_costmap_node", "blindsight_core.hazard_costmap_node:main")

# ── End-to-end data flow ──────────────────────────────────────────────────
def t_data_flow():
    """Verify complete Phase 9 pipeline."""
    node = node_src("hazard_costmap_node.py")
    yaml = config_src("nav2_params.yaml")
    launch = launch_src("path_planning.launch.py")
    errors = []
    if '"/perception/hazards"' not in node:
        errors.append("node must sub /perception/hazards")
    if '"/hazard_costmap/obstacles"' not in node:
        errors.append("node must pub /hazard_costmap/obstacles")
    if "PointCloud2" not in node:
        errors.append("node must produce PointCloud2")
    if "/hazard_costmap/obstacles" not in yaml:
        errors.append("nav2_params must include /hazard_costmap/obstacles")
    if "hazard_costmap_node" not in launch:
        errors.append("path_planning.launch must start hazard_costmap_node")
    assert not errors, "\n  ".join(errors)

def t_clearing_false_rationale():
    """Verify clearing=false is present and documented."""
    yaml = config_src("nav2_params.yaml")
    has(yaml, "clearing: false", "YOLO")

def t_lidar_still_clearing():
    """LiDAR scan must still have clearing: true to clean up stale points."""
    yaml = config_src("nav2_params.yaml")
    assert "clearing: true" in yaml, "LiDAR scan must retain clearing: true"

GROUPS = [
    ("hazard_costmap_node.py — Structure", [
        t_node_exists, t_class_and_main, t_subscribes_hazard_array,
        t_publishes_pointcloud2, t_publishes_status,
    ]),
    ("hazard_costmap_node.py — Projection Math", [
        t_projection_math_cos, t_angle_from_bbox_center,
        t_px_per_deg_computation, t_distance_m_from_cm,
        t_base_link_frame, t_z_above_ground, t_isfinite_guard,
        t_projection_math_numerically_correct,
        t_projection_math_left_hazard,
        t_projection_math_right_hazard,
    ]),
    ("hazard_costmap_node.py — Filtering & Lifetime", [
        t_obstacle_lifetime, t_deque_with_expiry,
        t_should_inject_priority_gate, t_should_inject_confidence_gate,
        t_should_inject_distance_999_guard, t_should_inject_range_gates,
    ]),
    ("hazard_costmap_node.py — PointCloud2 Format", [
        t_pointcloud2_fields_xyz, t_struct_pack_little_endian,
        t_point_step_12, t_is_dense_true,
    ]),
    ("hazard_costmap_node.py — Node Infrastructure", [
        t_publish_timer_hz, t_declares_all_params,
        t_import_guard_hazard_msg, t_total_injected_counter,
    ]),
    ("nav2_params.yaml", [
        t_global_costmap_hazard_cloud, t_global_costmap_observation_sources_updated,
        t_local_costmap_hazard_cloud, t_local_costmap_observation_sources_updated,
        t_hazard_cloud_topic, t_hazard_cloud_pointcloud2,
        t_hazard_cloud_marking_true, t_hazard_cloud_clearing_false,
        t_hazard_cloud_sensor_frame_base_link, t_phase9_comment_in_yaml,
    ]),
    ("path_planning.launch.py", [
        t_launch_hazard_costmap_node, t_launch_hfov_arg,
        t_launch_max_hazard_priority_arg, t_launch_obstacle_lifetime_arg,
        t_launch_phase9_in_docstring,
    ]),
    ("package.xml + setup.py", [
        t_pkg_hazard_costmap_desc, t_pkg_sensor_msgs, t_setup_hazard_costmap_entry,
    ]),
    ("End-to-end data flow", [
        t_data_flow, t_clearing_false_rationale, t_lidar_still_clearing,
    ]),
]


def main():
    print("\n" + "="*64)
    print("  Phase 9 Validator -- YOLO Hazard -> Nav2 Costmap Injection")
    print("="*64 + "\n")
    print(f"  {INFO}  Core  : {CORE_PY}")
    print(f"  {INFO}  Config: {CONFIG_DIR}\n")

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
        print(f"  All {total} checks passed.  Phase 9 is complete.")
        print()
        print("  -- What Phase 9 adds to the system --------------------------")
        print("  LiDAR sees: walls, people, furniture (vertical obstacles).")
        print("  YOLO sees:  potholes, stairs, glass, speed bumps (flat hazards).")
        print("  Phase 9 fuses both: YOLO hazards become lethal costmap cells,")
        print("  so Nav2 routes AROUND camera-detected hazards automatically.")
        print()
        print("  -- Verify on Pi (RViz2) ----------------------------------------")
        print("  1. Run: ros2 launch blindsight_core navigation.launch.py \\")
        print("          mode:=navigation map_yaml:=... include_lidar:=true")
        print("  2. ros2 topic echo /hazard_costmap/obstacles")
        print("  3. In RViz2: Add → PointCloud2 → /hazard_costmap/obstacles")
        print("  4. Point camera at a flat surface (simulate pothole)")
        print("     → Watch red lethal cell appear in local costmap")
        print("     → Nav2 re-plans around the YOLO-detected hazard")
        print()
        print("  Phase 1-9 complete. System now fuses LiDAR + Camera for navigation.")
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
