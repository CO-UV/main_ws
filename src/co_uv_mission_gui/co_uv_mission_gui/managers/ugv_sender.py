"""Transport for the GNSS waypoint document. Display-only for now.

The planned route is the FrodoBots SDK's local HTTP REST interface on the Main
PC: the same interface the rover's sensor data arrives over carries the
waypoint list back to it, and the UGV then drives the route using its own GNSS
and drive state. Until that endpoint is wired, a mission run rehearses the
whole hand-off on screen and transmits nothing - so `enabled` stays False and
`send` reports what it would have sent rather than pretending it went.
"""
import os


class UGVPathSender:
    """Extension point for the UGV hand-off."""

    enabled = False
    endpoint = os.environ.get("CO_UV_UGV_ENDPOINT", "http://127.0.0.1:8000")

    def send(self, document):
        if not self.enabled:
            return {
                "sent": False,
                "reason": "display-only implementation",
                "endpoint": self.endpoint,
                "waypoint_count": document.get("waypoint_count", 0),
                "converted": document.get("converted", False),
            }
        raise NotImplementedError("FrodoBots REST transport is not wired yet")
