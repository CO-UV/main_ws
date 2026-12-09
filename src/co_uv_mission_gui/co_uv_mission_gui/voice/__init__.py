"""Spoken mission narration, synthesised with piper."""
from .phrases import PROCESS_SPEECH, SPOKEN_STATE
from .speech import MissionVoice

__all__ = ["MissionVoice", "PROCESS_SPEECH", "SPOKEN_STATE"]
