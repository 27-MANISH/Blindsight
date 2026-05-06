"""
phase3_validator.py — Phase 3 Node Implementation Integrity Check
==================================================================
Validates distance_node, fusion_node, and dialog_node WITHOUT requiring:
  - A running Pi / GPIO hardware
  - ROS 2 to be installed
  - pyttsx3 / Vosk / Whisper

Checks code structure, topic contracts, parameter declarations, and
step_hardware import paths for all Phase 3 nodes. Also validates that
topic names form a coherent data-flow graph.

Usage:
    python phase3_validator.py

All checks must pass (EXIT 0) before deploying to the Pi.
"""

import sys
import os

PASS = "[PASS]"
FAIL = "[FAIL]"
INFO = "[INFO]"

_results: list[tuple[str, bool, str]] = []

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BLINDSIGHT  = os.path.dirname(SCRIPT_DIR)
CORE_PY     = os.path.join(
    BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "blindsight_core"
)
LAUNCH_DIR  = os.path.join(
    BLINDSIGHT, "ros2_ws", "src", "blindsight_core", "launch"
)
MSGS_DIR    = os.path.join(
    BLINDSIGHT, "ros2_ws", "src", "blindsight_msgs", "msg"
)
STEP_HW     = SCRIPT_DIR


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


def node_src(filename: str) -> str:
    path = os.path.join(CORE_PY, filename)
    assert os.path.isfile(path), f"Missing: {path}"
    return open(path, encoding="utf-8").read()


def has(src: str, *substrings: str) -> None:
    for s in substrings:
        assert s in src, f"Expected string not found: '{s}'"


def launch_src(filename: str) -> str:
    path = os.path.join(LAUNCH_DIR, filename)
    assert os.path.isfile(path), f"Missing launch: {path}"
    return open(path, encoding="utf-8").read()


def msg_src(filename: str) -> str:
    path = os.path.join(MSGS_DIR, filename)
    assert os.path.isfile(path), f"Missing msg: {path}"
    return open(path, encoding="utf-8").read()


# ═══════════════════════════════════════════════════════════════════════════
# Group 1: distance_node
# ═══════════════════════════════════════════════════════════════════════════

def test_distance_node_exists():
    node_src("distance_node.py")

def test_distance_node_class_and_main():
    src = node_src("distance_node.py")
    has(src, "class DistanceNode", "def main(", "def _publish_range", "def destroy_node")

def test_distance_node_publishes_range():
    src = node_src("distance_node.py")
    has(src, '"/sensor/ultrasonic/range"')
    # Import may be combined: 'from sensor_msgs.msg import Image, Range'
    assert "sensor_msgs.msg" in src and "Range" in src, \
        "distance_node must import Range from sensor_msgs.msg"

def test_distance_node_publishes_diagnostics():
    src = node_src("distance_node.py")
    has(src, '"/distance/diagnostics"')

def test_distance_node_subscribes_image_fallback():
    src = node_src("distance_node.py")
    has(src, '"/sensor/camera/image_raw"', "_on_image")

def test_distance_node_imports_distance_sensor():
    src = node_src("distance_node.py")
    has(src, "from distance_sensor import DistanceSensor", "step_hw_path")

def test_distance_node_declares_all_params():
    src = node_src("distance_node.py")
    for p in ["step_hw_path", "trig_pin", "echo_pin", "publish_hz",
              "min_range_m", "max_range_m", "fov_rad"]:
        assert p in src, f"Missing param: {p}"

def test_distance_node_sensor_qos_on_pub():
    src = node_src("distance_node.py")
    has(src, "SENSOR_QOS", "BEST_EFFORT")

def test_distance_node_builds_correct_range_msg():
    src = node_src("distance_node.py")
    has(src,
        "msg.radiation_type  = Range.ULTRASOUND",
        "msg.field_of_view",
        "msg.min_range",
        "msg.max_range",
        "msg.range",
        "msg.header.stamp",
        "ultrasonic_frame",
    )

def test_distance_node_sanity_clamp():
    """Out-of-range readings must be discarded, not published."""
    src = node_src("distance_node.py")
    has(src, "self._min_range", "self._max_range", "not publishing")

def test_distance_node_gpio_cleanup():
    src = node_src("distance_node.py")
    has(src, "def destroy_node", "self._sensor.cleanup()")

def test_distance_node_patches_config_pins():
    """Overrides config.TRIG_PIN/ECHO_PIN before importing DistanceSensor."""
    src = node_src("distance_node.py")
    has(src, "_cfg.TRIG_PIN", "_cfg.ECHO_PIN")

def test_distance_node_diagnostics_state_fields():
    src = node_src("distance_node.py")
    has(src, "_readings_published", "_readings_failed", "_last_diag_time")


# ═══════════════════════════════════════════════════════════════════════════
# Group 2: fusion_node
# ═══════════════════════════════════════════════════════════════════════════

def test_fusion_node_exists():
    node_src("fusion_node.py")

def test_fusion_node_class_and_main():
    src = node_src("fusion_node.py")
    has(src, "class FusionNode", "def main(", "def _on_hazards", "def _on_range")

def test_fusion_node_subscribes_hazards():
    src = node_src("fusion_node.py")
    has(src, '"/perception/hazards"', "HazardArray")

def test_fusion_node_subscribes_range():
    src = node_src("fusion_node.py")
    has(src, '"/sensor/ultrasonic/range"', "_on_range")

def test_fusion_node_subscribes_dialog_state():
    src = node_src("fusion_node.py")
    has(src, '"/dialog/state"', "_on_dialog_state", "_dialog_active")

def test_fusion_node_publishes_snapshot():
    src = node_src("fusion_node.py")
    has(src, '"/state/env_snapshot"', "EnvSnapshot")

def test_fusion_node_publishes_tts_alerts():
    src = node_src("fusion_node.py")
    has(src, '"/audio/tts_alerts"')

def test_fusion_node_publishes_diagnostics():
    src = node_src("fusion_node.py")
    has(src, '"/fusion/diagnostics"')

def test_fusion_node_imports_step_hw():
    src = node_src("fusion_node.py")
    has(src,
        "from direction import build_announcement, build_combined_announcement",
        "from env_snapshot import live_env",
    )

def test_fusion_node_declares_all_params():
    src = node_src("fusion_node.py")
    for p in ["step_hw_path", "cooldown_sec", "global_cooldown_sec",
              "max_ann_per_frame", "dist_warning_cm", "dist_announce_cm",
              "alert_max_age_sec", "diag_interval_sec"]:
        assert p in src, f"Missing param: {p}"

def test_fusion_node_assigns_hcsr04_to_front_zone():
    """The HC-SR04 reading must be assigned specifically to front-zone hazards."""
    src = node_src("fusion_node.py")
    has(src, 'det.direction == "front"', "self._last_range_cm", "front_assigned")

def test_fusion_node_resorts_after_fusion():
    """After distance assignment, detections must be re-sorted by priority+distance."""
    src = node_src("fusion_node.py")
    has(src, ".sort(", "priority", "distance_cm")

def test_fusion_node_updates_live_env():
    """live_env must be updated every frame for dialog LLM context."""
    src = node_src("fusion_node.py")
    has(src, "_update_live_env", "self._live_env.update(")

def test_fusion_node_rate_limiting():
    """Rate-limiting logic must be present with global + per-key cooldowns."""
    src = node_src("fusion_node.py")
    has(src,
        "self._last_spoken",
        "self._last_global_spoken",
        "self._global_cooldown",
        "self._cooldown",
        "self._max_ann",
    )

def test_fusion_node_dialog_suppression():
    """Auto-alerts must be suppressed when dialog is active."""
    src = node_src("fusion_node.py")
    has(src, "self._dialog_active", "if self._dialog_active:")

def test_fusion_node_logs_alerts_to_env():
    """Every spoken alert must be logged to live_env.log_alert()."""
    src = node_src("fusion_node.py")
    has(src, "self._live_env.log_alert(", "self._alert_log.append(")

def test_fusion_node_env_snapshot_fields():
    """EnvSnapshot must be populated with the fields that exist in the .msg."""
    src = node_src("fusion_node.py")
    has(src,
        "snap.detections",
        "snap.current_waypoint",
        "snap.path_deviation_cm",
        "snap.path_deviation_direction",
        "snap.suggested_turn",
        "snap.recent_alerts",
        "snap.dialog_active",
    )

def test_fusion_node_no_invalid_fields():
    """fusion_node must NOT set snap.count or snap.next_waypoint (not in msg)."""
    src = node_src("fusion_node.py")
    assert "snap.count" not in src, \
        "EnvSnapshot has no 'count' field — remove snap.count"
    assert "snap.next_waypoint" not in src, \
        "EnvSnapshot has no 'next_waypoint' field — remove snap.next_waypoint"

def test_fusion_node_range_staleness_check():
    """Ultrasonic reading must be rejected if too old (> 500 ms)."""
    src = node_src("fusion_node.py")
    has(src, "_last_range_stamp", "0.5")


# ═══════════════════════════════════════════════════════════════════════════
# Group 3: dialog_node
# ═══════════════════════════════════════════════════════════════════════════

def test_dialog_node_exists():
    node_src("dialog_node.py")

def test_dialog_node_class_and_main():
    src = node_src("dialog_node.py")
    has(src, "class DialogNode", "def main(", "def destroy_node")

def test_dialog_node_subscribes_snapshot():
    src = node_src("dialog_node.py")
    has(src, '"/state/env_snapshot"', "_on_snapshot", "EnvSnapshot")

def test_dialog_node_subscribes_tts_alerts():
    src = node_src("dialog_node.py")
    has(src, '"/audio/tts_alerts"', "_on_tts_alert")

def test_dialog_node_subscribes_guidance():
    src = node_src("dialog_node.py")
    has(src, '"/guidance/commands"', "_on_guidance", "GuidanceCommand")

def test_dialog_node_publishes_dialog_state():
    src = node_src("dialog_node.py")
    has(src, '"/dialog/state"', "_publish_dialog_state")

def test_dialog_node_imports_step_hw():
    src = node_src("dialog_node.py")
    has(src,
        "from speaker        import Speaker",
        "from dialog_manager import DialogManager",
        "from env_snapshot   import live_env",
    )

def test_dialog_node_declares_all_params():
    src = node_src("dialog_node.py")
    for p in ["step_hw_path", "button_pin", "vosk_model_path",
              "whisper_model_size", "anthropic_api_key", "tier2_host",
              "tier2_port", "tts_rate", "tts_volume", "listen_feedback",
              "response_cooldown", "stop_cooldown"]:
        assert p in src, f"Missing param: {p}"

def test_dialog_node_ros_mode_set():
    """_ros_mode must be set True to disable DialogManager's fallback thread."""
    src = node_src("dialog_node.py")
    has(src, "_dialog._ros_mode = True")

def test_dialog_node_arms_idle_timer():
    """IDLE transition must be driven by a ROS 2 create_timer, not a thread."""
    src = node_src("dialog_node.py")
    has(src, "_arm_idle_timer", "create_timer", "transition_to_idle()")

def test_dialog_node_idle_timer_is_oneshot():
    """Timer must cancel itself after firing to avoid repeated transitions."""
    src = node_src("dialog_node.py")
    has(src, "_idle_timer.cancel()", "_idle_timer = None")

def test_dialog_node_wraps_on_response():
    """_on_response must be monkey-patched to arm the ROS timer instead of spawning a thread."""
    src = node_src("dialog_node.py")
    has(src, "_orig_on_response", "_ros_on_response", "_dialog._on_response = _ros_on_response")

def test_dialog_node_bridges_snapshot_to_live_env():
    """_on_snapshot must call self._live_env.update()."""
    src = node_src("dialog_node.py")
    has(src, "def _on_snapshot", "self._live_env.update(")

def test_dialog_node_tts_alert_gates_through_dialog():
    """TTS alerts must go through dialog.auto_announce(), not directly to speaker."""
    src = node_src("dialog_node.py")
    has(src, "self._dialog.auto_announce(msg.data)")

def test_dialog_node_guidance_speaks_directly():
    """Guidance commands must be spoken directly (they are nav instructions, not obstacle alerts)."""
    src = node_src("dialog_node.py")
    has(src, "def _on_guidance", "self._speaker.say(msg.tts_text)")

def test_dialog_node_on_state_change_callback():
    """DialogManager must be given on_state_change that publishes /dialog/state."""
    src = node_src("dialog_node.py")
    has(src, "on_state_change    = self._on_dialog_state_change",
             "def _on_dialog_state_change")

def test_dialog_node_destroy_stops_all():
    src = node_src("dialog_node.py")
    has(src,
        "def destroy_node",
        "self._dialog.stop()",
        "self._speaker.shutdown()",
        "self._idle_timer.cancel()",
    )


# ═══════════════════════════════════════════════════════════════════════════
# Group 4: EnvSnapshot.msg fields used by fusion_node
# ═══════════════════════════════════════════════════════════════════════════

def test_env_snapshot_has_detections():
    has(msg_src("EnvSnapshot.msg"), "HazardDetection[] detections")

def test_env_snapshot_has_dialog_active():
    has(msg_src("EnvSnapshot.msg"), "bool dialog_active")

def test_env_snapshot_has_recent_alerts():
    has(msg_src("EnvSnapshot.msg"), "string[] recent_alerts")

def test_env_snapshot_has_navigation_fields():
    s = msg_src("EnvSnapshot.msg")
    has(s, "string current_waypoint",
           "float32 path_deviation_cm",
           "string path_deviation_direction",
           "string suggested_turn")

def test_env_snapshot_no_count_field():
    """EnvSnapshot must NOT have a count field (only HazardArray does)."""
    snap = msg_src("EnvSnapshot.msg")
    hazarr = msg_src("HazardArray.msg")
    assert "uint32 count" in hazarr, "HazardArray.msg missing count field"
    # EnvSnapshot should not have "count" as a standalone field
    import re
    count_fields = re.findall(r"^\s*(uint32|int32)\s+count\b", snap, re.MULTILINE)
    assert not count_fields, \
        f"EnvSnapshot.msg should not have a 'count' field, found: {count_fields}"


# ═══════════════════════════════════════════════════════════════════════════
# Group 5: launch file completeness (Phase 3)
# ═══════════════════════════════════════════════════════════════════════════

def test_launch_has_step_hw_path_for_all_nodes():
    lsrc = launch_src("perception.launch.py")
    count = lsrc.count('"step_hw_path"')
    # Must appear in: camera_node, yolo_node, distance_node, fusion_node, dialog_node
    assert count >= 5, \
        f"step_hw_path should appear in all 5 nodes, found {count} occurrences"

def test_launch_has_trig_echo_pin_args():
    lsrc = launch_src("perception.launch.py")
    has(lsrc, '"trig_pin"', '"echo_pin"', "DeclareLaunchArgument")

def test_launch_has_button_pin_arg():
    has(launch_src("perception.launch.py"), '"button_pin"')

def test_launch_has_response_cooldown_arg():
    has(launch_src("perception.launch.py"), '"response_cooldown"')

def test_launch_has_all_5_executables():
    lsrc = launch_src("perception.launch.py")
    for exe in ["camera_node", "yolo_node", "distance_node",
                "fusion_node", "dialog_node"]:
        assert f'executable = "{exe}"' in lsrc or f'"executable": "{exe}"' in lsrc \
               or f"executable=\"{exe}\"" in lsrc or f"executable = \"{exe}\"" in lsrc, \
               f"executable '{exe}' not found in launch file"

def test_launch_debug_topics_in_docstring():
    lsrc = launch_src("perception.launch.py")
    for t in ["/sensor/ultrasonic/range", "/perception/hazards",
              "/state/env_snapshot", "/audio/tts_alerts", "/dialog/state"]:
        assert t in lsrc, f"Topic {t} not documented in launch file header"


# ═══════════════════════════════════════════════════════════════════════════
# Group 6: step_hardware logic — shared module behaviour
# ═══════════════════════════════════════════════════════════════════════════

if STEP_HW not in sys.path:
    sys.path.insert(0, STEP_HW)

def test_live_env_update_signature():
    """live_env.update() must accept the args fusion_node and dialog_node pass."""
    from env_snapshot import live_env, Detection
    now = __import__("time").time()
    det = Detection(label="pothole", distance_cm=40.0,
                    direction="front", confidence=0.9,
                    source="custom", timestamp=now)
    # Must not raise
    live_env.update(
        detections=[det],
        current_waypoint="Lab 3",
        next_waypoint="Exit",
        path_deviation_cm=5.0,
        path_deviation_direction="left",
        suggested_turn="right",
    )
    snap = live_env.snapshot()
    assert snap.detections[0].label == "pothole"

def test_live_env_log_alert():
    from env_snapshot import live_env
    live_env.log_alert("pothole in front (0.4m)")
    snap = live_env.snapshot()
    assert any("pothole" in a for a in snap.recent_alerts)

def test_build_combined_announcement():
    from direction import build_combined_announcement
    dets = [
        {"label": "pothole", "distance_cm": 40.0, "direction": "front"},
        {"label": "person",  "distance_cm": 120.0, "direction": "left"},
    ]
    result = build_combined_announcement(dets)
    assert "pothole" in result
    assert "person"  in result

def test_distance_sensor_monocular_fallback_importable():
    """DistanceSensor must import cleanly on a non-Pi (monocular mode)."""
    from distance_sensor import DistanceSensor
    sensor = DistanceSensor(use_ultrasonic=False)
    assert sensor.mode == "monocular"
    dist = sensor.get_distance(frame=None, bbox=None)
    assert dist == 999.0   # DIST_FALLBACK_CM


# ═══════════════════════════════════════════════════════════════════════════
# Group 7: Full data-flow topic graph
# ═══════════════════════════════════════════════════════════════════════════

EXPECTED_FLOWS = [
    # (publisher_node, subscriber_node, topic)
    ("camera_node",   "yolo_node",     "/sensor/camera/image_raw"),
    ("camera_node",   "yolo_node",     "/sensor/camera/camera_info"),
    ("yolo_node",     "fusion_node",   "/perception/hazards"),
    ("distance_node", "fusion_node",   "/sensor/ultrasonic/range"),
    ("fusion_node",   "dialog_node",   "/state/env_snapshot"),
    ("fusion_node",   "dialog_node",   "/audio/tts_alerts"),
    ("dialog_node",   "fusion_node",   "/dialog/state"),
]

def test_full_data_flow_graph():
    node_files = {
        "camera_node":   node_src("camera_node.py"),
        "yolo_node":     node_src("yolo_node.py"),
        "distance_node": node_src("distance_node.py"),
        "fusion_node":   node_src("fusion_node.py"),
        "dialog_node":   node_src("dialog_node.py"),
    }
    errors = []
    for pub, sub, topic in EXPECTED_FLOWS:
        if topic not in node_files[pub]:
            errors.append(f"{pub} should PUBLISH {topic}")
        if topic not in node_files[sub]:
            errors.append(f"{sub} should SUBSCRIBE to {topic}")
    assert not errors, "Data flow errors:\n  " + "\n  ".join(errors)


# ═══════════════════════════════════════════════════════════════════════════
# Runner
# ═══════════════════════════════════════════════════════════════════════════

GROUPS = [
    ("distance_node", [
        test_distance_node_exists,
        test_distance_node_class_and_main,
        test_distance_node_publishes_range,
        test_distance_node_publishes_diagnostics,
        test_distance_node_subscribes_image_fallback,
        test_distance_node_imports_distance_sensor,
        test_distance_node_declares_all_params,
        test_distance_node_sensor_qos_on_pub,
        test_distance_node_builds_correct_range_msg,
        test_distance_node_sanity_clamp,
        test_distance_node_gpio_cleanup,
        test_distance_node_patches_config_pins,
        test_distance_node_diagnostics_state_fields,
    ]),
    ("fusion_node", [
        test_fusion_node_exists,
        test_fusion_node_class_and_main,
        test_fusion_node_subscribes_hazards,
        test_fusion_node_subscribes_range,
        test_fusion_node_subscribes_dialog_state,
        test_fusion_node_publishes_snapshot,
        test_fusion_node_publishes_tts_alerts,
        test_fusion_node_publishes_diagnostics,
        test_fusion_node_imports_step_hw,
        test_fusion_node_declares_all_params,
        test_fusion_node_assigns_hcsr04_to_front_zone,
        test_fusion_node_resorts_after_fusion,
        test_fusion_node_updates_live_env,
        test_fusion_node_rate_limiting,
        test_fusion_node_dialog_suppression,
        test_fusion_node_logs_alerts_to_env,
        test_fusion_node_env_snapshot_fields,
        test_fusion_node_no_invalid_fields,
        test_fusion_node_range_staleness_check,
    ]),
    ("dialog_node", [
        test_dialog_node_exists,
        test_dialog_node_class_and_main,
        test_dialog_node_subscribes_snapshot,
        test_dialog_node_subscribes_tts_alerts,
        test_dialog_node_subscribes_guidance,
        test_dialog_node_publishes_dialog_state,
        test_dialog_node_imports_step_hw,
        test_dialog_node_declares_all_params,
        test_dialog_node_ros_mode_set,
        test_dialog_node_arms_idle_timer,
        test_dialog_node_idle_timer_is_oneshot,
        test_dialog_node_wraps_on_response,
        test_dialog_node_bridges_snapshot_to_live_env,
        test_dialog_node_tts_alert_gates_through_dialog,
        test_dialog_node_guidance_speaks_directly,
        test_dialog_node_on_state_change_callback,
        test_dialog_node_destroy_stops_all,
    ]),
    ("EnvSnapshot.msg contract", [
        test_env_snapshot_has_detections,
        test_env_snapshot_has_dialog_active,
        test_env_snapshot_has_recent_alerts,
        test_env_snapshot_has_navigation_fields,
        test_env_snapshot_no_count_field,
    ]),
    ("launch file (Phase 3)", [
        test_launch_has_step_hw_path_for_all_nodes,
        test_launch_has_trig_echo_pin_args,
        test_launch_has_button_pin_arg,
        test_launch_has_response_cooldown_arg,
        test_launch_has_all_5_executables,
        test_launch_debug_topics_in_docstring,
    ]),
    ("step_hardware logic", [
        test_live_env_update_signature,
        test_live_env_log_alert,
        test_build_combined_announcement,
        test_distance_sensor_monocular_fallback_importable,
    ]),
    ("full data-flow graph", [
        test_full_data_flow_graph,
    ]),
]


def main() -> None:
    print("\n" + "=" * 64)
    print("  Phase 3 Validator -- distance / fusion / dialog nodes")
    print("=" * 64 + "\n")
    print(f"  {INFO}  Core package : {CORE_PY}")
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

    print("-" * 64)
    if failed == 0:
        print(f"  All {total} checks passed.  Phase 3 is complete.")
        print()
        print("  Perception + Dialog pipeline is ready to build on the Pi:")
        print("    chmod +x ros2_ws/build.sh && ./ros2_ws/build.sh")
        print("    source install/setup.bash")
        print("    ros2 launch blindsight_core perception.launch.py")
        print()
        print("  Monitor the pipeline:")
        print("    ros2 topic echo /audio/tts_alerts")
        print("    ros2 topic echo /dialog/state")
        print("    ros2 topic echo /state/env_snapshot")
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
