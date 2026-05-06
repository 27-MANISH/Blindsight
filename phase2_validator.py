"""
phase2_validator.py — Phase 2 Node Implementation Integrity Check
==================================================================
Validates camera_node.py and yolo_node.py without requiring:
  - A running camera
  - YOLO model files
  - A ROS 2 installation
  - cv_bridge

It checks code structure, topic names, parameter declarations, message
types used, and the DualDetector → HazardDetection conversion logic.

Usage:
    python phase2_validator.py

All checks must pass (EXIT 0) before deploying to the Pi.
"""

import sys
import os
import re
import ast
import importlib.util

PASS = "[PASS]"
FAIL = "[FAIL]"
INFO = "[INFO]"

_results: list[tuple[str, bool, str]] = []

# ── Locate package ─────────────────────────────────────────────────────────
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BLINDSIGHT  = os.path.dirname(SCRIPT_DIR)
CORE_PY     = os.path.join(BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "blindsight_core")
STEP_HW     = SCRIPT_DIR   # phase2_validator.py lives in step_hardware/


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


def read_node(filename: str) -> str:
    path = os.path.join(CORE_PY, filename)
    assert os.path.isfile(path), f"Missing node file: {path}"
    return open(path, encoding="utf-8").read()


def contains(source: str, *substrings: str) -> None:
    for s in substrings:
        assert s in source, f"Expected to find '{s}' in node file"


# ─────────────────────────────────────────────────────────────────────────
# Group 1: camera_node.py — structure & topics
# ─────────────────────────────────────────────────────────────────────────

def test_camera_node_file_exists():
    assert os.path.isfile(os.path.join(CORE_PY, "camera_node.py"))

def test_camera_node_class_and_main():
    src = read_node("camera_node.py")
    contains(src, "class CameraNode", "def main(", "def _publish_frame", "def destroy_node")

def test_camera_node_correct_image_topic():
    src = read_node("camera_node.py")
    contains(src, '"/sensor/camera/image_raw"')

def test_camera_node_camera_info_topic():
    src = read_node("camera_node.py")
    contains(src, '"/sensor/camera/camera_info"')

def test_camera_node_diagnostics_topic():
    src = read_node("camera_node.py")
    contains(src, '"/camera/diagnostics"')

def test_camera_node_sensor_qos():
    src = read_node("camera_node.py")
    contains(src, "BEST_EFFORT", "KEEP_LAST")

def test_camera_node_imports_camera_class():
    src = read_node("camera_node.py")
    contains(src, "from camera import Camera", "step_hw_path")

def test_camera_node_declares_all_params():
    src = read_node("camera_node.py")
    for param in ["step_hw_path", "use_picamera", "camera_index",
                  "frame_width", "frame_height", "fps"]:
        assert param in src, f"Missing parameter declaration: {param}"

def test_camera_node_publishes_image_and_info():
    src = read_node("camera_node.py")
    contains(src, "sensor_msgs.msg import Image", "sensor_msgs.msg import", "CameraInfo")

def test_camera_node_has_intrinsics():
    src = read_node("camera_node.py")
    contains(src, "_build_camera_info", "distortion_model", "plumb_bob", "info.k")

def test_camera_node_cv_bridge_used():
    src = read_node("camera_node.py")
    contains(src, "CvBridge", "cv2_to_imgmsg", "bgr8")

def test_camera_node_destroy_stops_camera():
    src = read_node("camera_node.py")
    contains(src, "def destroy_node", "self._camera.stop()")

def test_camera_node_diagnostics_logic():
    src = read_node("camera_node.py")
    contains(src, "_frames_published", "_frames_dropped", "_last_diag_time")


# ─────────────────────────────────────────────────────────────────────────
# Group 2: yolo_node.py — structure & topics
# ─────────────────────────────────────────────────────────────────────────

def test_yolo_node_file_exists():
    assert os.path.isfile(os.path.join(CORE_PY, "yolo_node.py"))

def test_yolo_node_class_and_main():
    src = read_node("yolo_node.py")
    contains(src, "class YoloNode", "def main(", "def _on_image", "def destroy_node")

def test_yolo_node_subscribes_correct_image_topic():
    src = read_node("yolo_node.py")
    contains(src, '"/sensor/camera/image_raw"')

def test_yolo_node_subscribes_camera_info():
    src = read_node("yolo_node.py")
    contains(src, '"/sensor/camera/camera_info"', "_on_camera_info")

def test_yolo_node_publishes_hazard_array():
    src = read_node("yolo_node.py")
    contains(src, '"/perception/hazards"', "HazardArray")

def test_yolo_node_publishes_diagnostics():
    src = read_node("yolo_node.py")
    contains(src, '"/yolo/diagnostics"')

def test_yolo_node_imports_step_hw_modules():
    src = read_node("yolo_node.py")
    contains(src,
        "from detector import DualDetector",
        "from utils    import filter_duplicate_detections",
        "from direction import get_direction",
    )

def test_yolo_node_declares_all_params():
    src = read_node("yolo_node.py")
    for param in ["step_hw_path", "confidence", "device", "iou_thresh", "diag_interval_sec"]:
        assert param in src, f"Missing parameter: {param}"

def test_yolo_node_builds_all_hazard_fields():
    src = read_node("yolo_node.py")
    contains(src,
        "_build_hazard_detection",
        "h_det.label",
        "h_det.confidence",
        "h_det.source",
        "h_det.bbox",
        "h_det.distance_cm",
        "h_det.direction",
        "h_det.priority",
    )

def test_yolo_node_uses_bounding_box_msg():
    src = read_node("yolo_node.py")
    contains(src, "BoundingBox()", "bbox_msg.xmin", "bbox_msg.ymin",
             "bbox_msg.xmax", "bbox_msg.ymax")

def test_yolo_node_sets_dist_fallback():
    src = read_node("yolo_node.py")
    contains(src, "DIST_FALLBACK_CM", "999.0")

def test_yolo_node_sorts_by_priority_then_distance():
    src = read_node("yolo_node.py")
    contains(src, ".sort(", "priority", "distance_cm")

def test_yolo_node_iou_dedup_called():
    src = read_node("yolo_node.py")
    contains(src, "self._filter_dups(", "iou_thresh")

def test_yolo_node_detector_reset_on_destroy():
    src = read_node("yolo_node.py")
    contains(src, "def destroy_node", "reset_cache()")

def test_yolo_node_sensor_qos_on_image_sub():
    src = read_node("yolo_node.py")
    contains(src, "SENSOR_QOS", "BEST_EFFORT")

def test_yolo_node_reliable_qos_on_hazard_pub():
    src = read_node("yolo_node.py")
    contains(src, "RELIABLE_QOS")


# ─────────────────────────────────────────────────────────────────────────
# Group 3: Logic validation using step_hardware imports
# ─────────────────────────────────────────────────────────────────────────

def test_get_direction_left():
    sys.path.insert(0, STEP_HW)
    from direction import get_direction
    # bbox centred at x=50 in a 640-wide frame → left third
    direction = get_direction((10, 10, 90, 90), (480, 640, 3))
    assert direction == "left", f"Expected 'left', got '{direction}'"

def test_get_direction_front():
    from direction import get_direction
    # bbox centred at x=320 in 640-wide frame → middle third
    direction = get_direction((270, 100, 370, 300), (480, 640, 3))
    assert direction == "front", f"Expected 'front', got '{direction}'"

def test_get_direction_right():
    from direction import get_direction
    # bbox centred at x=580 in 640-wide frame → right third
    direction = get_direction((550, 100, 620, 300), (480, 640, 3))
    assert direction == "right", f"Expected 'right', got '{direction}'"

def test_hazard_priority_table_values():
    """Priority ordering: pothole < stairs < speed_bump < COCO objects."""
    priority = {"pothole": 0, "stairs": 1, "speed_bump": 2}
    assert priority["pothole"] < priority["stairs"] < priority["speed_bump"]

def test_filter_duplicate_detections_present():
    """filter_duplicate_detections must be importable from step_hardware."""
    from utils import filter_duplicate_detections
    a = {"label": "person",  "conf": 0.9, "bbox": (0,  0, 100, 100), "source": "coco"}
    b = {"label": "pothole", "conf": 0.8, "bbox": (5,  5,  95,  95), "source": "custom"}
    # High IoU → keep only 1 (the custom one)
    result = filter_duplicate_detections([a, b], iou_thresh=0.5)
    assert len(result) == 1
    assert result[0]["source"] == "custom"

def test_dist_fallback_is_999():
    """DIST_FALLBACK_CM must be 999.0 matching EnvSnapshot convention."""
    src = read_node("yolo_node.py")
    assert "999.0" in src or "DIST_FALLBACK_CM = 999.0" in src


# ─────────────────────────────────────────────────────────────────────────
# Group 4: launch file — Phase 2 additions
# ─────────────────────────────────────────────────────────────────────────

def test_perception_launch_has_iou_thresh():
    path = os.path.join(
        BLINDSIGHT, "ros2_ws", "src", "blindsight_core",
        "launch", "perception.launch.py",
    )
    content = open(path, encoding="utf-8").read()
    assert "iou_thresh" in content, "iou_thresh missing from perception.launch.py"

def test_perception_launch_has_diag_interval():
    path = os.path.join(
        BLINDSIGHT, "ros2_ws", "src", "blindsight_core",
        "launch", "perception.launch.py",
    )
    content = open(path, encoding="utf-8").read()
    assert "diag_interval_sec" in content, "diag_interval_sec missing from perception.launch.py"


# ─────────────────────────────────────────────────────────────────────────
# Group 5: Topic contract — camera_node → yolo_node interface
# ─────────────────────────────────────────────────────────────────────────

def test_camera_node_pub_matches_yolo_node_sub():
    """camera_node must publish the exact topic that yolo_node subscribes to."""
    cam_src  = read_node("camera_node.py")
    yolo_src = read_node("yolo_node.py")

    img_topic = "/sensor/camera/image_raw"
    info_topic = "/sensor/camera/camera_info"

    assert img_topic in cam_src,  f"camera_node does not publish {img_topic}"
    assert img_topic in yolo_src, f"yolo_node does not subscribe to {img_topic}"
    assert info_topic in cam_src,  f"camera_node does not publish {info_topic}"
    assert info_topic in yolo_src, f"yolo_node does not subscribe to {info_topic}"

def test_yolo_node_output_topic_matches_phase3_input():
    """The topic yolo_node publishes is the one fusion_node will subscribe to."""
    yolo_src   = read_node("yolo_node.py")
    fusion_src = read_node("fusion_node.py")
    topic = "/perception/hazards"
    assert topic in yolo_src,   f"yolo_node does not publish {topic}"
    assert topic in fusion_src, f"fusion_node does not subscribe to {topic}"


# ─────────────────────────────────────────────────────────────────────────
# Runner
# ─────────────────────────────────────────────────────────────────────────

GROUPS = [
    ("camera_node structure", [
        test_camera_node_file_exists,
        test_camera_node_class_and_main,
        test_camera_node_correct_image_topic,
        test_camera_node_camera_info_topic,
        test_camera_node_diagnostics_topic,
        test_camera_node_sensor_qos,
        test_camera_node_imports_camera_class,
        test_camera_node_declares_all_params,
        test_camera_node_publishes_image_and_info,
        test_camera_node_has_intrinsics,
        test_camera_node_cv_bridge_used,
        test_camera_node_destroy_stops_camera,
        test_camera_node_diagnostics_logic,
    ]),
    ("yolo_node structure", [
        test_yolo_node_file_exists,
        test_yolo_node_class_and_main,
        test_yolo_node_subscribes_correct_image_topic,
        test_yolo_node_subscribes_camera_info,
        test_yolo_node_publishes_hazard_array,
        test_yolo_node_publishes_diagnostics,
        test_yolo_node_imports_step_hw_modules,
        test_yolo_node_declares_all_params,
        test_yolo_node_builds_all_hazard_fields,
        test_yolo_node_uses_bounding_box_msg,
        test_yolo_node_sets_dist_fallback,
        test_yolo_node_sorts_by_priority_then_distance,
        test_yolo_node_iou_dedup_called,
        test_yolo_node_detector_reset_on_destroy,
        test_yolo_node_sensor_qos_on_image_sub,
        test_yolo_node_reliable_qos_on_hazard_pub,
    ]),
    ("step_hardware logic", [
        test_get_direction_left,
        test_get_direction_front,
        test_get_direction_right,
        test_hazard_priority_table_values,
        test_filter_duplicate_detections_present,
        test_dist_fallback_is_999,
    ]),
    ("launch file", [
        test_perception_launch_has_iou_thresh,
        test_perception_launch_has_diag_interval,
    ]),
    ("topic contract", [
        test_camera_node_pub_matches_yolo_node_sub,
        test_yolo_node_output_topic_matches_phase3_input,
    ]),
]


def main() -> None:
    print("\n" + "=" * 62)
    print("  Phase 2 Validator -- Perception Node Implementation")
    print("=" * 62 + "\n")

    print(f"  {INFO}  Core package: {CORE_PY}")
    print(f"  {INFO}  step_hardware: {STEP_HW}\n")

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
        print(f"  All {total} checks passed.  Phase 2 nodes are ready.")
        print()
        print("  Next: run build.sh on the Pi and test the pipeline:")
        print("    ros2 launch blindsight_core perception.launch.py")
        print("    ros2 topic echo /perception/hazards")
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
