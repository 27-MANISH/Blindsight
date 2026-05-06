"""
Main Entry Point — step_hardware
====================================
Unified CLI for the Raspberry Pi 5 assistive vision system.

Usage:
    # Basic obstacle detection (auto-detect camera)
    python main.py --mode detect

    # Specify camera index
    python main.py --mode detect --camera 0

    # Run headless (no display window — for Pi without monitor)
    python main.py --mode detect --headless

    # Adjust YOLO confidence threshold
    python main.py --mode detect --confidence 0.4

    # Force USB webcam (skip picamera2)
    python main.py --mode detect --usb

    # Force Pi camera (picamera2 only)
    python main.py --mode detect --picamera

Controls (when display is available):
    Q / ESC  — quit
    V        — toggle voice on/off
"""

import argparse
import logging
import sys
import os

# Ensure step_hardware directory is on the path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from config import ON_PI, CONFIDENCE_THRESHOLD, CAMERA_INDEX
from utils import setup_logging, install_signal_handlers
from obstacle_detector import ObstacleDetectorPipeline


def main() -> None:
    """Parse CLI arguments and launch the appropriate mode."""
    parser = argparse.ArgumentParser(
        description=(
            "Raspberry Pi 5 Assistive Vision System — "
            "Real-time obstacle detection with YOLO and voice feedback."
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Examples:\n"
            "  python main.py --mode detect\n"
            "  python main.py --mode detect --headless\n"
            "  python main.py --mode detect --camera 0 --confidence 0.4\n"
            "  python main.py --mode detect --usb\n"
        ),
    )

    parser.add_argument(
        "--mode",
        choices=["detect"],
        default="detect",
        help="Operating mode. 'detect' = real-time obstacle detection (default).",
    )
    parser.add_argument(
        "--camera",
        type=int,
        default=CAMERA_INDEX,
        help=f"Camera index for USB webcam (default: {CAMERA_INDEX}).",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run without OpenCV display window (for Pi without monitor).",
    )
    parser.add_argument(
        "--confidence",
        type=float,
        default=CONFIDENCE_THRESHOLD,
        help=f"YOLO confidence threshold (default: {CONFIDENCE_THRESHOLD}).",
    )
    parser.add_argument(
        "--usb",
        action="store_true",
        help="Force USB webcam (skip picamera2 even on Pi).",
    )
    parser.add_argument(
        "--picamera",
        action="store_true",
        help="Force picamera2 (fail if not available).",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Enable debug logging.",
    )
    parser.add_argument(
        "--no-voice-query",
        action="store_true",
        help="Disable duplex voice interaction (auto-announcements still work).",
    )

    args = parser.parse_args()

    # ── Logging ────────────────────────────────────────────────────
    log_level = logging.DEBUG if args.verbose else logging.INFO
    logger = setup_logging(level=log_level)

    # ── Signal handling ────────────────────────────────────────────
    install_signal_handlers()

    # ── Banner ─────────────────────────────────────────────────────
    platform = "Raspberry Pi 5" if ON_PI else "Laptop / Desktop"
    print(f"\n{'═' * 60}")
    print(f"  Assistive Vision System — step_hardware")
    print(f"  Platform    : {platform}")
    print(f"  Mode        : {args.mode}")
    print(f"  Camera      : {'picamera2' if args.picamera else 'USB' if args.usb else 'auto'}")
    print(f"  Confidence  : {args.confidence}")
    print(f"  Headless    : {args.headless}")
    print(f"  Voice Query : {'OFF' if args.no_voice_query else 'ON'}")
    print(f"{'═' * 60}\n")

    # ── Camera mode ────────────────────────────────────────────────
    if args.picamera:
        use_picamera = True
    elif args.usb:
        use_picamera = False
    else:
        use_picamera = None  # auto-detect

    # ── Launch mode ────────────────────────────────────────────────
    if args.mode == "detect":
        pipeline = ObstacleDetectorPipeline(
            camera_index=args.camera,
            use_picamera=use_picamera,
            headless=args.headless,
            confidence=args.confidence,
            enable_dialog=not args.no_voice_query,
        )
        pipeline.run()
    else:
        print(f"Unknown mode: {args.mode}")
        sys.exit(1)


if __name__ == "__main__":
    main()
