"""
Voice Listener — step_hardware
==================================
GPIO push-to-talk button -> audio recording -> Vosk speech gate -> Whisper STT.

Graceful degradation:
    - No RPi.GPIO -> simulate_press()/simulate_release() for laptop testing
    - No PyAudio -> recording disabled
    - No Vosk -> gate bypassed
    - No Whisper -> transcription returns empty string
"""

from __future__ import annotations
import os, sys, time, queue, logging, tempfile, threading, wave
from typing import Callable, Optional
import numpy as np
from config import ON_PI

logger = logging.getLogger("step_hardware")

# Optional deps
_HAS_GPIO = False; _GPIO = None
if ON_PI:
    try:
        import RPi.GPIO as GPIO; _HAS_GPIO = True; _GPIO = GPIO
    except ImportError: pass

_HAS_PYAUDIO = False
try: import pyaudio; _HAS_PYAUDIO = True
except ImportError: logger.info("PyAudio not installed — mic disabled.")

_HAS_VOSK = False
try: import vosk; _HAS_VOSK = True
except ImportError: pass

_HAS_FASTER_WHISPER = False; _HAS_WHISPER = False
try:
    from faster_whisper import WhisperModel; _HAS_FASTER_WHISPER = True
except ImportError:
    try: import whisper as openai_whisper; _HAS_WHISPER = True
    except ImportError: logger.warning("No Whisper — transcription disabled.")

SAMPLE_RATE = 16000; CHANNELS = 1; SAMPLE_WIDTH = 2
CHUNK_SIZE = 1024; MAX_RECORD_S = 10.0; MIN_RECORD_S = 0.3


class VoiceListener:
    """GPIO button -> audio -> Vosk gate -> Whisper STT."""

    def __init__(self, button_pin=17, vosk_model_path="",
                 whisper_model_size="small.en",
                 on_transcript: Callable[[str], None] = lambda t: None,
                 on_listening_start: Optional[Callable] = None,
                 on_listening_stop: Optional[Callable] = None):
        self._pin = button_pin
        self._vosk_path = vosk_model_path
        self._whisper_size = whisper_model_size
        self._on_transcript = on_transcript
        self._on_start = on_listening_start
        self._on_stop = on_listening_stop
        self._running = False; self._recording = False
        self._rec_start = 0.0; self._frames: list[bytes] = []
        self._lock = threading.Lock()
        self._q: queue.Queue = queue.Queue(maxsize=3)
        self._pa = None; self._stream = None
        self._vosk_rec = None; self._whisper = None
        self._init_vosk()
        self._worker_t = None

    def start(self):
        if self._running: return
        self._running = True
        if _HAS_GPIO:
            self._setup_gpio()
        else:
            # No GPIO available: start keyboard push-to-talk thread
            self._kb_thread = threading.Thread(target=self._keyboard_ptt, daemon=True)
            self._kb_thread.start()
            logger.info("Keyboard push-to-talk enabled (press ENTER to toggle recording)")
        self._worker_t = threading.Thread(target=self._worker, daemon=True)
        self._worker_t.start()
        logger.info(f"VoiceListener started (pin={self._pin}, gpio={'yes' if _HAS_GPIO else 'keyboard/sim'})")

    def stop(self):
        self._running = False; self._stop_rec()
        try: self._q.put_nowait(None)
        except queue.Full: pass
        if self._worker_t: self._worker_t.join(timeout=5)
        if _HAS_GPIO:
            try: _GPIO.remove_event_detect(self._pin)
            except: pass
        if self._pa:
            try: self._pa.terminate()
            except: pass
        logger.info("VoiceListener stopped.")

    def simulate_press(self):
        logger.info("[sim] Button PRESSED"); self._start_rec()

    def simulate_release(self):
        logger.info("[sim] Button RELEASED"); self._stop_rec()

    def simulate_voice_query(self, text: str):
        logger.info(f"[sim] Injecting: '{text}'"); self._on_transcript(text)

    def _keyboard_ptt(self):
        """Laptop push-to-talk: press ENTER to start, ENTER again to stop."""
        import sys as _sys
        print("\n" + "=" * 50)
        print("  VOICE INPUT: Press ENTER to start/stop recording")
        print("  (or press M in the OpenCV window)")
        print("=" * 50 + "\n")
        while self._running:
            try:
                _sys.stdin.readline()
                if not self._running:
                    break
                if not self._recording:
                    logger.info("[keyboard] Recording started")
                    self._start_rec()
                else:
                    logger.info("[keyboard] Recording stopped")
                    self._stop_rec()
            except (EOFError, OSError):
                break

    def _setup_gpio(self):
        _GPIO.setwarnings(False); _GPIO.setmode(_GPIO.BCM)
        _GPIO.setup(self._pin, _GPIO.IN, pull_up_down=_GPIO.PUD_UP)
        _GPIO.add_event_detect(self._pin, _GPIO.BOTH,
                               callback=self._gpio_cb, bouncetime=50)

    def _gpio_cb(self, ch):
        if _GPIO.input(self._pin) == 0: self._start_rec()
        else: self._stop_rec()

    def _start_rec(self):
        if self._recording or not _HAS_PYAUDIO: return
        if self._pa is None:
            try: self._pa = pyaudio.PyAudio()
            except Exception as e: logger.error(f"PyAudio init: {e}"); return
        try:
            self._stream = self._pa.open(format=pyaudio.paInt16, channels=CHANNELS,
                                         rate=SAMPLE_RATE, input=True,
                                         frames_per_buffer=CHUNK_SIZE)
        except Exception as e: logger.error(f"Mic open: {e}"); return
        with self._lock: self._frames = []; self._recording = True; self._rec_start = time.time()
        if self._on_start: self._on_start()
        threading.Thread(target=self._rec_loop, daemon=True).start()

    def _rec_loop(self):
        try:
            while self._recording and self._running:
                if time.time() - self._rec_start >= MAX_RECORD_S: break
                try:
                    data = self._stream.read(CHUNK_SIZE, exception_on_overflow=False)
                    with self._lock: self._frames.append(data)
                except: break
        finally:
            if self._recording: self._finalize()

    def _stop_rec(self):
        if not self._recording: return
        self._recording = False
        if self._on_stop: self._on_stop()

    def _finalize(self):
        self._recording = False
        if self._stream:
            try: self._stream.stop_stream(); self._stream.close()
            except: pass
            self._stream = None
        with self._lock: frames = list(self._frames); self._frames = []
        if not frames: return
        dur = len(frames) * CHUNK_SIZE / SAMPLE_RATE
        if dur < MIN_RECORD_S: logger.info(f"Too short ({dur:.1f}s)"); return
        logger.info(f"Recorded {dur:.1f}s")
        audio = b"".join(frames)
        try: self._q.put_nowait(audio)
        except queue.Full:
            try: self._q.get_nowait()
            except: pass
            self._q.put_nowait(audio)

    def _init_vosk(self):
        if not _HAS_VOSK or not self._vosk_path or not os.path.isdir(self._vosk_path):
            return
        try:
            vosk.SetLogLevel(-1)
            m = vosk.Model(self._vosk_path)
            self._vosk_rec = vosk.KaldiRecognizer(m, SAMPLE_RATE)
            logger.info("Vosk gate ready.")
        except Exception as e: logger.warning(f"Vosk init: {e}")

    def _vosk_gate(self, audio: bytes) -> bool:
        if self._vosk_rec is None: return True
        import json
        try:
            rec = vosk.KaldiRecognizer(
                vosk.Model(self._vosk_path), SAMPLE_RATE)
            chunk_sz = SAMPLE_RATE * SAMPLE_WIDTH
            for i in range(0, len(audio), chunk_sz):
                if rec.AcceptWaveform(audio[i:i+chunk_sz]):
                    r = json.loads(rec.Result())
                    if r.get("text","").strip(): return True
            r = json.loads(rec.FinalResult())
            return bool(r.get("text","").strip())
        except: return True

    def _init_whisper(self):
        if self._whisper: return
        if _HAS_FASTER_WHISPER:
            try:
                ct = "int8" if ON_PI else "float32"
                self._whisper = WhisperModel(self._whisper_size, device="cpu", compute_type=ct)
                logger.info(f"faster-whisper: {self._whisper_size}"); return
            except Exception as e: logger.warning(f"faster-whisper: {e}")
        if _HAS_WHISPER:
            try:
                self._whisper = openai_whisper.load_model(self._whisper_size)
                logger.info(f"openai-whisper: {self._whisper_size}"); return
            except Exception as e: logger.warning(f"openai-whisper: {e}")

    def _transcribe(self, audio: bytes) -> str:
        self._init_whisper()
        if not self._whisper: return ""
        tmp = None
        try:
            with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
                tmp = f.name
                with wave.open(f.name, "wb") as w:
                    w.setnchannels(CHANNELS); w.setsampwidth(SAMPLE_WIDTH)
                    w.setframerate(SAMPLE_RATE); w.writeframes(audio)
            if _HAS_FASTER_WHISPER and isinstance(self._whisper, WhisperModel):
                segs, _ = self._whisper.transcribe(tmp, language="en", beam_size=1, vad_filter=True)
                return " ".join(s.text.strip() for s in segs).strip()
            elif _HAS_WHISPER:
                r = self._whisper.transcribe(tmp, language="en", fp16=False)
                return r.get("text","").strip()
            return ""
        except Exception as e: logger.warning(f"Whisper error: {e}"); return ""
        finally:
            if tmp and os.path.exists(tmp):
                try: os.unlink(tmp)
                except: pass

    def _worker(self):
        while self._running:
            try: audio = self._q.get(timeout=0.5)
            except queue.Empty: continue
            if audio is None: break
            if not self._vosk_gate(audio):
                logger.info("Vosk: no speech — discarded"); continue
            logger.info("Vosk: speech detected — Whisper…")
            text = self._transcribe(audio)
            if text: logger.info(f"Transcript: '{text}'")
            else: logger.info("Empty transcript")
            self._on_transcript(text)
