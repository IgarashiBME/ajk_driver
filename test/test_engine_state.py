"""Unit tests for the engine state shared by events and polling."""

from ajk_driver.engine_state import EngineState


def test_starts_off():
    assert EngineState().on is False


def test_event_switches_immediately():
    state = EngineState()
    assert state.apply_event(True, now=10.0)
    assert state.on
    assert not state.apply_event(True, now=11.0)


def test_poll_corrects_missed_event():
    # The bridge restarted with ajk_engine=0 while we still had it on.
    state = EngineState()
    state.apply_event(True, now=10.0)
    assert state.apply_poll(False, request_time=20.0)
    assert not state.on


def test_stale_poll_answer_is_ignored():
    # Poll sent at t=10 (value 0), then QGC switched on at t=10.5.
    state = EngineState()
    state.apply_event(True, now=10.5)
    assert not state.apply_poll(False, request_time=10.0)
    assert state.on


def test_poll_after_event_is_applied():
    state = EngineState()
    state.apply_event(True, now=10.0)
    state.apply_poll(True, request_time=11.0)
    assert state.on
    assert state.apply_poll(False, request_time=12.0)
    assert not state.on


def test_poll_without_any_event():
    state = EngineState()
    assert state.apply_poll(True, request_time=1.0)
    assert state.on


def test_force_off():
    state = EngineState()
    state.apply_event(True, now=1.0)
    assert state.force_off()
    assert not state.on
    assert not state.force_off()
