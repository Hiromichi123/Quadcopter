"""Diagnostics run offline, with no dependency on pyulog or a live vehicle."""

from xml.etree import ElementTree as ET

import numpy as np
import pytest

from deck_trace import accel_window, contact_window, first_stop


def test_first_stop_ignores_startup_and_requires_valid_clock():
    assert first_stop(np.arange(5), np.array([0, 0, 0.22, 0.22, 0])) == 4
    for t, speed in [
        ([0, 1], [0, 0]),
        ([0, 1], [0, 0.1]),
        ([1, 1], [0.1, 0]),
        ([0, 1], [np.nan, 0]),
    ]:
        with pytest.raises(ValueError):
            first_stop(np.array(t), np.array(speed))


def test_preflight_bounds_and_incomplete_logs():
    t = np.arange(251) / 250
    v = np.full_like(t, 9.81)
    v[[0, 10, 250]] = [4, 15, 16]
    result = accel_window(t, v, 0, 1)
    assert result["n"] == 250 and result["out_of_range"] == 2
    for idx in [np.arange(0, 251, 250), np.r_[0:54, 61:251]]:
        assert not accel_window(t[idx], v[idx], 0, 1)["complete"]
    v[15] = np.nan
    assert not accel_window(t, v, 0, 1)["complete"]


def test_contact_trace_gaps_are_not_steady_contact():
    x = np.zeros(
        250, dtype=[(k, float) for k in ("t", "points", "force_z_N", "depth_m")]
    )
    x["t"] = np.arange(250) / 250
    x["points"] = 4
    assert contact_window(x, 0, 1)["points"] == [4, 4]
    assert not contact_window(np.delete(x, [11, 12, 13, 14]), 0, 1)["complete"]


@pytest.mark.parametrize("profile", ["stock", "pad"])
def test_pad_only_changes_deck_surface(profile):
    from flight import deck_diagnostics

    world = ET.fromstring("""<world name="nuedc_2026"><model name="cart_A"><link>
        <collision name="wheel"><geometry><cylinder/></geometry></collision>
        <collision name="deck"><geometry><box><size>0.60 0.60 0.026</size></box></geometry></collision>
        </link><plugin name="circuit"/></model><model name="iris"/></world>""")
    original = ET.tostring(world)
    deck_diagnostics(world, profile)
    trace = world.find(".//plugin/trace")
    assert trace.text == "true"
    world.find(".//plugin").remove(trace)
    deck = world.find(".//collision[@name='deck']")
    if profile == "pad":
        assert deck.findtext("surface/contact/ode/kp") == "100000"
        assert deck.findtext("surface/contact/ode/kd") == "400"
        deck.remove(deck.find("surface"))
    assert ET.tostring(world) == original


def test_diagnostic_logging_has_all_raw_accelerometer_instances(tmp_path):
    from flight import deck_logging

    deck_logging(tmp_path)
    names = (tmp_path / "logging/logger_topics.txt").read_text().splitlines()
    assert {f"sensor_accel 0 {i}" for i in range(3)} <= set(names)
    assert "vehicle_command_ack 0 0" in names and "actuator_armed 0 0" in names
