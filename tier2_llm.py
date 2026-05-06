"""
Tier 2 LLM — Gemma3 1B via llama.cpp server
==============================================
Connects to a locally-running llama.cpp server (OpenAI-compatible API)
for offline LLM queries on Raspberry Pi 5.

Expected setup: llama-server running as systemd service on localhost:8080
with gemma-3-1b-it-Q4_K_M.gguf loaded.

Returns "ESCALATE" on failure/timeout so the intent engine can fall
through to Tier 3 (Claude API). Never silently fails.
"""

from __future__ import annotations
import logging
from typing import Optional
from env_snapshot import EnvironmentSnapshot

logger = logging.getLogger("step_hardware")

_HAS_REQUESTS = True
try:
    import requests
except ImportError:
    _HAS_REQUESTS = False
    logger.debug("requests not installed — Tier 2 LLM disabled.")

SYSTEM_PROMPT = (
    "You are the voice assistant in a wearable navigation aid for a blind person. "
    "Answer ONLY using the environment data provided. "
    "Rules: "
    "- Maximum 35 words in your response. "
    "- Lead with the most safety-critical information. "
    "- Use directions: left, right, front. Never use visual metaphors. "
    "- Do not say \"based on the data\" — speak naturally. "
    "- If you are not confident or the question needs complex reasoning, "
    "respond with exactly: ESCALATE "
    "- Never ask clarifying questions."
)


class Tier2LLM:
    """Gemma3 1B interface via llama.cpp HTTP server.

    Parameters
    ----------
    host : str
        Server host (default: 127.0.0.1).
    port : int
        Server port (default: 8080).
    timeout_sec : float
        Max seconds to wait for a response (default: 6.0).
    """

    def __init__(self, host: str = "127.0.0.1", port: int = 8080,
                 timeout_sec: float = 6.0):
        self._base_url = f"http://{host}:{port}"
        self._timeout = timeout_sec

    def query(self, transcript: str, snap: EnvironmentSnapshot) -> str:
        """Send a query to Gemma3 with environment context.

        Returns the model response, or "ESCALATE" on any failure.
        """
        if not _HAS_REQUESTS:
            return "ESCALATE"

        context = snap.to_prompt_context()
        user_msg = f"Environment: {context}\n\nUser asks: \"{transcript}\""

        payload = {
            "model": "gemma3",
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_msg},
            ],
            "max_tokens": 80,
            "temperature": 0.1,
            "stream": False,
        }

        try:
            resp = requests.post(
                f"{self._base_url}/v1/chat/completions",
                json=payload,
                timeout=self._timeout,
            )
            resp.raise_for_status()
            data = resp.json()

            # Parse OpenAI-format response
            choices = data.get("choices", [])
            if not choices:
                logger.debug("Tier 2: empty choices array")
                return "ESCALATE"

            text = choices[0].get("message", {}).get("content", "").strip()
            if not text:
                return "ESCALATE"

            logger.info(f"Tier 2 response: '{text}'")
            return text

        except requests.exceptions.ConnectionError:
            logger.debug("Tier 2: llama.cpp server not reachable")
            return "ESCALATE"
        except requests.exceptions.Timeout:
            logger.debug("Tier 2: request timed out")
            return "ESCALATE"
        except Exception as e:
            logger.debug(f"Tier 2 error: {e}")
            return "ESCALATE"

    def is_available(self) -> bool:
        """Quick health check — is the llama.cpp server running?"""
        if not _HAS_REQUESTS:
            return False
        try:
            resp = requests.get(f"{self._base_url}/health", timeout=0.5)
            return resp.status_code == 200
        except Exception:
            return False
