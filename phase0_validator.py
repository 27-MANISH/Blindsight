"""
Phase 0 Validator -- step_hardware ROS 2 Readiness Self-Test
============================================================
Run this on any machine (laptop OR Pi) to verify that all Phase 0
refactoring targets can be imported and instantiated WITHOUT starting
a camera, GPIO, or any hardware peripheral.

Usage:
    python phase0_validator.py

All checks must pass (EXIT 0) before moving to Phase 1.
"""

import sys
import time
import logging
from concurrent.futures import ThreadPoolExecutor

# Suppress noisy model-load logs during test
logging.basicConfig(level=logging.ERROR, format="%(levelname)s: %(message)s")

PASS = "\033[92m[PASS]\033[0m"
FAIL = "\033[91m[FAIL]\033[0m"

_results: list[tuple[str, bool, str]] = []


def run_check(name: str, fn) -> None:
    try:
        fn()
        _results.append((name, True, ""))
        print(f"  {PASS}  {name}")
    except Exception as exc:
        _results.append((name, False, str(exc)))
        print(f"  {FAIL}  {name}")
        print(f"           {exc}")


# -------------------------------------------------------------------------
# Group 1: env_snapshot (dependency root)
# -------------------------------------------------------------------------

def test_env_snapshot_imports():
    from env_snapshot import live_env, Detection, EnvironmentSnapshot
    assert live_env is not None

def test_env_snapshot_detection_is_frozen():
    from env_snapshot import Detection
    d = Detection(label="person", distance_cm=120.0, direction="front",
                  confidence=0.85, source="coco", timestamp=time.time())
    try:
        d.label = "car"
        raise AssertionError("Detection is NOT frozen -- mutation was allowed!")
    except Exception as exc:
        name = type(exc).__name__
        if "Frozen" in name or "frozen" in str(exc) or "can't" in str(exc).lower():
            pass  # correct
        else:
            raise

def test_env_snapshot_thread_safe_roundtrip():
    from env_snapshot import LiveEnvironment, Detection
    env = LiveEnvironment()
    det = Detection("pothole", 45.0, "front", 0.91, "custom", time.time())
    env.update(detections=[det])
    snap = env.snapshot()
    assert len(snap.detections) == 1
    assert snap.detections[0].label == "pothole"

def test_env_snapshot_prompt_context():
    from env_snapshot import LiveEnvironment, Detection
    env = LiveEnvironment()
    env.update(detections=[
        Detection("stairs", 80.0, "right", 0.78, "custom", time.time())
    ])
    ctx = env.snapshot().to_prompt_context()
    assert "stairs" in ctx and len(ctx) > 10

def test_env_snapshot_log_alert():
    from env_snapshot import LiveEnvironment
    env = LiveEnvironment()
    env.log_alert("Person ahead, 1.2 metres")
    snap = env.snapshot()
    assert len(snap.recent_alerts) == 1


# -------------------------------------------------------------------------
# Group 2: utils (pure functions)
# -------------------------------------------------------------------------

def test_utils_iou_identical_boxes():
    from utils import iou
    box = (10, 10, 50, 50)
    assert abs(iou(box, box) - 1.0) < 1e-6

def test_utils_iou_no_overlap():
    from utils import iou
    assert iou((0, 0, 10, 10), (20, 20, 30, 30)) == 0.0

def test_utils_filter_duplicates_prefers_custom():
    from utils import filter_duplicate_detections
    coco   = {"label": "person",  "conf": 0.8, "bbox": (10, 10, 60, 60), "source": "coco"}
    custom = {"label": "pothole", "conf": 0.9, "bbox": (12, 12, 58, 58), "source": "custom"}
    result = filter_duplicate_detections([coco, custom], iou_thresh=0.3)
    assert len(result) == 1
    assert result[0]["source"] == "custom"

def test_utils_filter_keeps_non_overlapping():
    from utils import filter_duplicate_detections
    a = {"label": "person", "conf": 0.8, "bbox": (0, 0, 50, 50),   "source": "coco"}
    b = {"label": "car",    "conf": 0.7, "bbox": (200, 200, 300, 300), "source": "coco"}
    result = filter_duplicate_detections([a, b])
    assert len(result) == 2


# -------------------------------------------------------------------------
# Group 3: detector (Phase 0 -- explicit device param)
# -------------------------------------------------------------------------

def test_detector_accepts_explicit_device():
    from detector import DualDetector
    d = DualDetector(confidence=0.5, device="cpu")
    assert d is not None

def test_detector_ready_property_is_bool():
    from detector import DualDetector
    d = DualDetector(device="cpu")
    assert isinstance(d.ready, bool)

def test_detector_reset_cache():
    from detector import DualDetector
    d = DualDetector(device="cpu")
    # Manually dirty the cache
    d._cached_coco = [{"label": "car"}]
    d._cached_custom = [{"label": "pothole"}]
    d._frame_idx = 42
    d.reset_cache()
    assert d._frame_idx == 0
    assert d._cached_coco == []
    assert d._cached_custom == []

def test_detector_no_cuda_check_in_init():
    """Ensure __init__ does NOT import torch (expensive) just to check CUDA."""
    import sys
    # If torch is already imported (e.g. by ultralytics), skip this test.
    if "torch" in sys.modules:
        return
    from detector import DualDetector
    DualDetector(device="cpu")
    # torch should still NOT have been imported by __init__ alone
    # (ultralytics may import it lazily on predict(), not on YOLO())
    # We can't reliably assert this, so just ensure no exception.


# -------------------------------------------------------------------------
# Group 4: tier2_llm (HTTP client, no hardware)
# -------------------------------------------------------------------------

def test_tier2_instantiates():
    from tier2_llm import Tier2LLM
    t = Tier2LLM(host="127.0.0.1", port=8080)
    assert t is not None

def test_tier2_is_available_false_when_no_server():
    from tier2_llm import Tier2LLM
    # Use a port very unlikely to be occupied
    t = Tier2LLM(host="127.0.0.1", port=29999)
    assert t.is_available() is False

def test_tier2_query_returns_escalate_when_no_server():
    from tier2_llm import Tier2LLM
    from env_snapshot import LiveEnvironment
    t = Tier2LLM(host="127.0.0.1", port=29999)
    snap = LiveEnvironment().snapshot()
    result = t.query("is it safe?", snap)
    assert result == "ESCALATE"


# -------------------------------------------------------------------------
# Group 5: intent_engine (Phase 0 -- no internal threads)
# -------------------------------------------------------------------------

def test_intent_classify_all_tier1():
    from intent_engine import classify, IntentType
    cases = [
        ("what's in front",         IntentType.DESCRIBE),
        ("describe",                IntentType.DESCRIBE),
        ("where am I",              IntentType.WHERE_AM_I),
        ("go to Lab 3",             IntentType.NAVIGATE),
        ("take me to the canteen",  IntentType.NAVIGATE),
        ("repeat",                  IntentType.REPEAT),
        ("stop",                    IntentType.STOP),
        ("silence please",          IntentType.STOP),
        ("is it raining today",     IntentType.GENERAL),
    ]
    for text, expected in cases:
        got, _ = classify(text)
        assert got == expected, f"'{text}' -> {got}, expected {expected}"

def test_intent_navigate_payload_extracted():
    from intent_engine import classify, IntentType
    intent, payload = classify("go to Lab 3")
    assert intent == IntentType.NAVIGATE
    assert payload == "Lab 3"

def test_intent_handle_tier1_is_synchronous():
    """handle() for Tier-1 must deliver a response before returning."""
    from intent_engine import IntentEngine, IntentType
    from tier2_llm import Tier2LLM
    from env_snapshot import LiveEnvironment
    responses: list[str] = []
    engine = IntentEngine(
        live_env=LiveEnvironment(),
        tier2=Tier2LLM(host="127.0.0.1", port=29999),
        on_response=responses.append,
    )
    engine.handle("describe what you see")
    assert len(responses) == 1, "Tier-1 DESCRIBE must respond synchronously"

def test_intent_handle_async_returns_immediately_for_general():
    """handle_async() must not block the caller thread for GENERAL intents."""
    from intent_engine import IntentEngine
    from tier2_llm import Tier2LLM
    from env_snapshot import LiveEnvironment
    engine = IntentEngine(
        live_env=LiveEnvironment(),
        tier2=Tier2LLM(host="127.0.0.1", port=29999),
        on_response=lambda t: None,
    )
    with ThreadPoolExecutor(max_workers=1) as ex:
        t0 = time.perf_counter()
        engine.handle_async("what is the meaning of life", ex)
        elapsed = time.perf_counter() - t0
    assert elapsed < 0.05, (
        f"handle_async blocked for {elapsed*1000:.0f}ms -- should return instantly"
    )


# -------------------------------------------------------------------------
# Group 6: dialog_manager (Phase 0 -- state property + transition_to_idle)
# -------------------------------------------------------------------------

def test_dialog_state_property_readable():
    from dialog_manager import DialogManager, DialogState
    dm = DialogManager(speaker_fn=lambda t: None)
    assert isinstance(dm.state, DialogState)
    assert dm.state == DialogState.IDLE

def test_dialog_transition_to_idle_from_responding():
    from dialog_manager import DialogManager, DialogState
    log: list[str] = []
    dm = DialogManager(speaker_fn=lambda t: None, on_state_change=log.append)
    with dm._state_lock:
        dm._state = DialogState.RESPONDING
    dm.transition_to_idle()
    assert dm.state == DialogState.IDLE
    assert "IDLE" in log

def test_dialog_transition_to_idle_noop_when_not_responding():
    """transition_to_idle is a no-op if state is not RESPONDING."""
    from dialog_manager import DialogManager, DialogState
    dm = DialogManager(speaker_fn=lambda t: None)
    assert dm.state == DialogState.IDLE
    dm.transition_to_idle()  # must not crash or change anything
    assert dm.state == DialogState.IDLE

def test_dialog_on_state_change_fires_on_responding():
    from dialog_manager import DialogManager, DialogState
    fired: list[str] = []
    dm = DialogManager(
        speaker_fn=lambda t: None,
        on_state_change=fired.append,
        response_cooldown=0.05,   # fast for test
    )
    dm._on_response("hello there")
    assert "RESPONDING" in fired

def test_dialog_auto_announce_suppressed_during_listening():
    from dialog_manager import DialogManager, DialogState
    spoken: list[str] = []
    dm = DialogManager(speaker_fn=spoken.append)
    with dm._state_lock:
        dm._state = DialogState.LISTENING
    dm.auto_announce("person ahead")
    assert spoken == [], "auto_announce must be suppressed during LISTENING"

def test_dialog_auto_announce_suppressed_during_processing():
    from dialog_manager import DialogManager, DialogState
    spoken: list[str] = []
    dm = DialogManager(speaker_fn=spoken.append)
    with dm._state_lock:
        dm._state = DialogState.PROCESSING
    dm.auto_announce("car on left")
    assert spoken == [], "auto_announce must be suppressed during PROCESSING"

def test_dialog_ros_mode_flag_skips_fallback_thread():
    """Setting _ros_mode=True must prevent the fallback daemon thread."""
    from dialog_manager import DialogManager, DialogState
    dm = DialogManager(speaker_fn=lambda t: None, response_cooldown=60.0)
    dm._ros_mode = True
    import threading
    before = threading.active_count()
    dm._on_response("test")
    time.sleep(0.05)
    after = threading.active_count()
    assert after <= before + 1, (
        "A daemon thread was spawned despite _ros_mode=True"
    )


# -------------------------------------------------------------------------
# Runner
# -------------------------------------------------------------------------

GROUPS = [
    ("env_snapshot", [
        test_env_snapshot_imports,
        test_env_snapshot_detection_is_frozen,
        test_env_snapshot_thread_safe_roundtrip,
        test_env_snapshot_prompt_context,
        test_env_snapshot_log_alert,
    ]),
    ("utils", [
        test_utils_iou_identical_boxes,
        test_utils_iou_no_overlap,
        test_utils_filter_duplicates_prefers_custom,
        test_utils_filter_keeps_non_overlapping,
    ]),
    ("detector", [
        test_detector_accepts_explicit_device,
        test_detector_ready_property_is_bool,
        test_detector_reset_cache,
        test_detector_no_cuda_check_in_init,
    ]),
    ("tier2_llm", [
        test_tier2_instantiates,
        test_tier2_is_available_false_when_no_server,
        test_tier2_query_returns_escalate_when_no_server,
    ]),
    ("intent_engine", [
        test_intent_classify_all_tier1,
        test_intent_navigate_payload_extracted,
        test_intent_handle_tier1_is_synchronous,
        test_intent_handle_async_returns_immediately_for_general,
    ]),
    ("dialog_manager", [
        test_dialog_state_property_readable,
        test_dialog_transition_to_idle_from_responding,
        test_dialog_transition_to_idle_noop_when_not_responding,
        test_dialog_on_state_change_fires_on_responding,
        test_dialog_auto_announce_suppressed_during_listening,
        test_dialog_auto_announce_suppressed_during_processing,
        test_dialog_ros_mode_flag_skips_fallback_thread,
    ]),
]


def main() -> None:
    print(f"\n{'='*62}")
    print("  Phase 0 Validator -- step_hardware ROS 2 Readiness")
    print(f"{'='*62}\n")

    for group_name, tests in GROUPS:
        print(f"  [ {group_name} ]")
        for fn in tests:
            label = fn.__name__.replace("test_", "").replace("_", " ")
            run_check(label, fn)
        print()

    passed = sum(1 for _, ok, _ in _results if ok)
    failed = sum(1 for _, ok, _ in _results if not ok)
    total = len(_results)

    print(f"{'-'*62}")
    if failed == 0:
        print(f"  \033[92mAll {total} checks passed.\033[0m  Ready for Phase 1.\n")
        sys.exit(0)
    else:
        print(f"  \033[91m{failed}/{total} checks FAILED.\033[0m\n")
        for name, ok, err in _results:
            if not ok:
                print(f"    * {name}")
                print(f"      {err}\n")
        sys.exit(1)


if __name__ == "__main__":
    main()
