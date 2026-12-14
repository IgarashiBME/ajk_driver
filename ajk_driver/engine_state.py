"""Engine on/off state fed by bridge parameter events and polling."""


class EngineState:
    """
    Track the engine command taken from the bridge parameter.

    Parameter events give an immediate response. Periodic polling of the
    bridge corrects events that were missed (for example a restarted bridge
    declaring the parameter before this node has matched it) and lets the
    caller switch the engine off when the bridge disappears. A poll answer
    is ignored when an event arrived after that poll request was sent, so
    a stale answer can never flip the engine back.
    """

    def __init__(self) -> None:
        self.on = False
        self._last_event_time: float | None = None

    def apply_event(self, on: bool, now: float) -> bool:
        """Apply a parameter event; return whether the state changed."""
        self._last_event_time = now
        return self._set(on)

    def apply_poll(self, on: bool, request_time: float) -> bool:
        """Apply a poll answer unless a newer event superseded it."""
        if (self._last_event_time is not None
                and self._last_event_time >= request_time):
            return False
        return self._set(on)

    def force_off(self) -> bool:
        """Switch off (bridge lost, serial reconnect); return if changed."""
        return self._set(False)

    def _set(self, on: bool) -> bool:
        changed = self.on != on
        self.on = on
        return changed
