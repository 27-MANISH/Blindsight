"""
phase1_validator.py — ROS 2 Workspace Structural Integrity Check
=================================================================
Validates the Phase 1 workspace structure WITHOUT requiring ROS 2
to be installed. Run this on Windows (or the Pi before building)
to confirm every required file exists and is well-formed.

Usage:
    python phase1_validator.py

All checks must pass (EXIT 0) before running build.sh on the Pi.
"""

import sys
import os
import re

PASS = "[PASS]"
FAIL = "[FAIL]"
INFO = "[INFO]"

_results: list[tuple[str, bool, str]] = []

# ── Workspace root is two levels up from step_hardware ────────────────
SCRIPT_DIR  = os.path.dirname(os.path.abspath(__file__))
BLINDSIGHT  = os.path.dirname(SCRIPT_DIR)          # f:/Coding/Blindsight/
ROS2_WS     = os.path.join(BLINDSIGHT, "ros2_ws")
SRC         = os.path.join(ROS2_WS, "src")
MSGS_PKG    = os.path.join(SRC, "blindsight_msgs")
CORE_PKG    = os.path.join(SRC, "blindsight_core")
CORE_PY     = os.path.join(CORE_PKG, "blindsight_core")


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


def file_exists(path: str) -> None:
    assert os.path.isfile(path), f"Missing file: {path}"


def dir_exists(path: str) -> None:
    assert os.path.isdir(path), f"Missing directory: {path}"


def file_contains(path: str, *substrings: str) -> None:
    file_exists(path)
    content = open(path, encoding="utf-8").read()
    for sub in substrings:
        assert sub in content, f"'{sub}' not found in {os.path.basename(path)}"


# ─────────────────────────────────────────────────────────────────────
# Group 1: Workspace skeleton
# ─────────────────────────────────────────────────────────────────────

def test_ros2_ws_exists():
    dir_exists(ROS2_WS)

def test_src_exists():
    dir_exists(SRC)

def test_msgs_pkg_dir_exists():
    dir_exists(MSGS_PKG)

def test_core_pkg_dir_exists():
    dir_exists(CORE_PKG)

def test_build_sh_exists():
    file_exists(os.path.join(ROS2_WS, "build.sh"))


# ─────────────────────────────────────────────────────────────────────
# Group 2: blindsight_msgs package
# ─────────────────────────────────────────────────────────────────────

def test_msgs_package_xml_exists():
    file_exists(os.path.join(MSGS_PKG, "package.xml"))

def test_msgs_package_xml_name():
    file_contains(
        os.path.join(MSGS_PKG, "package.xml"),
        "<name>blindsight_msgs</name>",
    )

def test_msgs_cmake_exists():
    file_exists(os.path.join(MSGS_PKG, "CMakeLists.txt"))

def test_msgs_cmake_registers_all_msgs():
    path = os.path.join(MSGS_PKG, "CMakeLists.txt")
    expected = [
        "BoundingBox.msg",
        "HazardDetection.msg",
        "HazardArray.msg",
        "EnvSnapshot.msg",
        "GuidanceCommand.msg",
    ]
    file_contains(path, *expected)

def test_bounding_box_msg():
    path = os.path.join(MSGS_PKG, "msg", "BoundingBox.msg")
    file_contains(path, "int32 xmin", "int32 ymin", "int32 xmax", "int32 ymax")

def test_hazard_detection_msg():
    path = os.path.join(MSGS_PKG, "msg", "HazardDetection.msg")
    file_contains(
        path,
        "string label",
        "float32 confidence",
        "float32 distance_cm",
        "string direction",
        "uint8 priority",
        "BoundingBox bbox",
    )

def test_hazard_array_msg():
    path = os.path.join(MSGS_PKG, "msg", "HazardArray.msg")
    file_contains(
        path,
        "std_msgs/Header header",
        "HazardDetection[] detections",
        "uint32 count",
    )

def test_env_snapshot_msg():
    path = os.path.join(MSGS_PKG, "msg", "EnvSnapshot.msg")
    file_contains(
        path,
        "std_msgs/Header header",
        "HazardDetection[] detections",
        "string current_waypoint",
        "string suggested_turn",
        "string[] recent_alerts",
        "bool dialog_active",
    )

def test_guidance_command_msg():
    path = os.path.join(MSGS_PKG, "msg", "GuidanceCommand.msg")
    file_contains(
        path,
        "uint8 CMD_WALK_FORWARD",
        "uint8 CMD_TURN_LEFT",
        "uint8 CMD_TURN_RIGHT",
        "uint8 CMD_STOP",
        "uint8 cmd_type",
        "string tts_text",
        "float32 severity",
    )


# ─────────────────────────────────────────────────────────────────────
# Group 3: blindsight_core package
# ─────────────────────────────────────────────────────────────────────

def test_core_package_xml_exists():
    file_exists(os.path.join(CORE_PKG, "package.xml"))

def test_core_package_xml_deps():
    file_contains(
        os.path.join(CORE_PKG, "package.xml"),
        "<name>blindsight_core</name>",
        "<depend>rclpy</depend>",
        "<depend>blindsight_msgs</depend>",
    )

def test_core_setup_py_exists():
    file_exists(os.path.join(CORE_PKG, "setup.py"))

def test_core_setup_py_entry_points():
    file_contains(
        os.path.join(CORE_PKG, "setup.py"),
        "camera_node",
        "yolo_node",
        "distance_node",
        "fusion_node",
        "dialog_node",
        "guidance_node",
    )

def test_core_setup_cfg_exists():
    file_exists(os.path.join(CORE_PKG, "setup.cfg"))

def test_core_resource_marker_exists():
    file_exists(os.path.join(CORE_PKG, "resource", "blindsight_core"))

def test_core_init_py_exists():
    file_exists(os.path.join(CORE_PY, "__init__.py"))


# ─────────────────────────────────────────────────────────────────────
# Group 4: Node stubs
# ─────────────────────────────────────────────────────────────────────

def _check_node(filename: str, *required_strings: str) -> None:
    path = os.path.join(CORE_PY, filename)
    file_contains(path, *required_strings)

def test_camera_node_stub():
    _check_node(
        "camera_node.py",
        "class CameraNode",
        "/sensor/camera/image_raw",
        "SENSOR_DATA",
        "def main",
    )

def test_yolo_node_stub():
    _check_node(
        "yolo_node.py",
        "class YoloNode",
        "/sensor/camera/image_raw",
        "/perception/hazards",
        "HazardArray",
        "step_hw_path",
        "def main",
    )

def test_distance_node_stub():
    _check_node(
        "distance_node.py",
        "class DistanceNode",
        "/sensor/ultrasonic/range",
        "sensor_msgs.msg import Range",
        "trig_pin",
        "echo_pin",
        "def main",
    )

def test_fusion_node_stub():
    _check_node(
        "fusion_node.py",
        "class FusionNode",
        "/perception/hazards",
        "/sensor/ultrasonic/range",
        "/state/env_snapshot",
        "/audio/tts_alerts",
        "EnvSnapshot",
        "def main",
    )

def test_dialog_node_stub():
    _check_node(
        "dialog_node.py",
        "class DialogNode",
        "/state/env_snapshot",
        "/audio/tts_alerts",
        "/guidance/commands",
        "/dialog/state",
        "ThreadPoolExecutor",
        "def main",
    )

def test_guidance_node_stub():
    _check_node(
        "guidance_node.py",
        "class GuidanceNode",
        "/nav/cmd_vel",
        "/guidance/commands",
        "GuidanceCommand",
        "def main",
    )


# ─────────────────────────────────────────────────────────────────────
# Group 5: Launch files
# ─────────────────────────────────────────────────────────────────────

def test_perception_launch_exists():
    file_exists(os.path.join(CORE_PKG, "launch", "perception.launch.py"))

def test_perception_launch_has_all_nodes():
    file_contains(
        os.path.join(CORE_PKG, "launch", "perception.launch.py"),
        "camera_node",
        "yolo_node",
        "distance_node",
        "fusion_node",
        "dialog_node",
        "generate_launch_description",
    )

def test_navigation_launch_exists():
    file_exists(os.path.join(CORE_PKG, "launch", "navigation.launch.py"))

def test_navigation_launch_has_guidance_node():
    file_contains(
        os.path.join(CORE_PKG, "launch", "navigation.launch.py"),
        "guidance_node",
        "generate_launch_description",
    )


# ─────────────────────────────────────────────────────────────────────
# Group 6: Topic naming convention compliance
#
# All topics must follow the agreed convention:
#   /sensor/...        — raw hardware outputs
#   /perception/...    — processed AI outputs
#   /state/...         — aggregated state
#   /audio/...         — TTS/audio outputs
#   /guidance/...      — navigation outputs
#   /dialog/...        — dialog system state
#   /nav/...           — Nav2 topics (Phase 7+)
# ─────────────────────────────────────────────────────────────────────

TOPIC_CONVENTION = re.compile(
    r"/("
    r"sensor|perception|state|audio|guidance|dialog|nav"
    r")/"
)

EXPECTED_TOPICS = [
    "/sensor/camera/image_raw",
    "/sensor/ultrasonic/range",
    "/perception/hazards",
    "/state/env_snapshot",
    "/audio/tts_alerts",
    "/guidance/commands",
    "/dialog/state",
    "/nav/cmd_vel",
]

def test_all_topic_names_follow_convention():
    """Every expected topic must match the /<group>/<name> convention."""
    bad = [t for t in EXPECTED_TOPICS if not TOPIC_CONVENTION.match(t)]
    assert not bad, f"Non-conforming topic names: {bad}"

def test_topics_appear_in_node_files():
    """Each expected topic must appear in at least one node stub file."""
    node_files = [
        "camera_node.py", "yolo_node.py", "distance_node.py",
        "fusion_node.py", "dialog_node.py", "guidance_node.py",
    ]
    all_content = ""
    for fn in node_files:
        path = os.path.join(CORE_PY, fn)
        if os.path.isfile(path):
            all_content += open(path, encoding="utf-8").read()

    missing = [t for t in EXPECTED_TOPICS if t not in all_content]
    assert not missing, f"Topics missing from node stubs: {missing}"


# ─────────────────────────────────────────────────────────────────────
# Runner
# ─────────────────────────────────────────────────────────────────────

GROUPS = [
    ("workspace skeleton", [
        test_ros2_ws_exists,
        test_src_exists,
        test_msgs_pkg_dir_exists,
        test_core_pkg_dir_exists,
        test_build_sh_exists,
    ]),
    ("blindsight_msgs package", [
        test_msgs_package_xml_exists,
        test_msgs_package_xml_name,
        test_msgs_cmake_exists,
        test_msgs_cmake_registers_all_msgs,
        test_bounding_box_msg,
        test_hazard_detection_msg,
        test_hazard_array_msg,
        test_env_snapshot_msg,
        test_guidance_command_msg,
    ]),
    ("blindsight_core package", [
        test_core_package_xml_exists,
        test_core_package_xml_deps,
        test_core_setup_py_exists,
        test_core_setup_py_entry_points,
        test_core_setup_cfg_exists,
        test_core_resource_marker_exists,
        test_core_init_py_exists,
    ]),
    ("node stubs", [
        test_camera_node_stub,
        test_yolo_node_stub,
        test_distance_node_stub,
        test_fusion_node_stub,
        test_dialog_node_stub,
        test_guidance_node_stub,
    ]),
    ("launch files", [
        test_perception_launch_exists,
        test_perception_launch_has_all_nodes,
        test_navigation_launch_exists,
        test_navigation_launch_has_guidance_node,
    ]),
    ("topic naming convention", [
        test_all_topic_names_follow_convention,
        test_topics_appear_in_node_files,
    ]),
]


def main() -> None:
    print("\n" + "=" * 62)
    print("  Phase 1 Validator -- Workspace Structural Integrity")
    print("=" * 62 + "\n")

    print(f"  {INFO}  Workspace root: {ROS2_WS}\n")

    for group_name, tests in GROUPS:
        print(f"  [ {group_name} ]")
        for fn in tests:
            label = fn.__name__.replace("test_", "").replace("_", " ")
            run_check(label, fn)
        print()

    passed = sum(1 for _, ok, _ in _results if ok)
    failed = sum(1 for _, ok, _ in _results if not ok)
    total  = len(_results)

    print("-" * 62)
    if failed == 0:
        print(f"  All {total} checks passed.  Phase 1 workspace is ready.")
        print()
        print("  Next step: copy ros2_ws/ to your Raspberry Pi 5 and run:")
        print("    chmod +x ros2_ws/build.sh && ./ros2_ws/build.sh")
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
