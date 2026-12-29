"""Isolated runner lifecycle tests. No real SSH, Web service or simulator."""

from contextlib import nullcontext
import hashlib
import json
import socket
import subprocess

import pytest

import h25_pair


def test_sigterm_preserves_metadata_without_starting_another_flight(
    tmp_path, monkeypatch
):
    trial = "survey" + "1" * 19
    art = tmp_path / "artifacts"
    (art / "flight").mkdir(parents=True)
    scene = tmp_path / "field"
    scene.mkdir()
    (scene / "habitat.png").write_bytes(b"test")
    digest = hashlib.sha256(b"test").hexdigest()
    (scene / "draw.json").write_text(json.dumps(dict(texture_sha256=digest)))
    control = tmp_path / "ctrl"
    monkeypatch.setattr(h25_pair, "ART", art)
    monkeypatch.setattr(h25_pair, "check_idle", lambda: None)
    monkeypatch.setattr(h25_pair.batch, "model", lambda manage: nullcontext())
    flights = []

    def fake_run(cmd, **kwargs):
        if cmd[0] == "ssh":
            assert cmd[-2:] == ["check", "quad-agx"]
            return subprocess.CompletedProcess(cmd, 0)
        name = cmd[-1]
        assert kwargs["env"]["H25_SITL_DROP"] == "1"
        assert kwargs["env"]["H25_EMPTY_REVIEW"] == "0"
        assert (tmp_path / (name + ".json")).is_file()
        assert kwargs["pass_fds"]
        flights.append(name)
        (art / "edge-h25" / name).mkdir(parents=True)
        raise InterruptedError("batch stop requested")

    monkeypatch.setattr(h25_pair.subprocess, "run", fake_run)
    with socket.socket(socket.AF_UNIX) as s:
        s.bind(str(control))
        with pytest.raises(InterruptedError, match="batch stop"):
            h25_pair.run_pair(scene, trial, control, drop_first=True)
        (tmp_path / "STOP").touch()
        with pytest.raises(InterruptedError, match="STOP"):
            h25_pair.run_pair(scene, trial, control, drop_first=True)
    assert len(flights) == 1
    data = json.loads((art / "edge-h25" / flights[0] / "experiment.json").read_text())
    assert data["drop_first"] and data["texture_sha256"] == digest
    assert data["mode"] == "first" and data["trial"] == trial
    assert (
        data["host_sha256"]["lio_channel.py"]
        == hashlib.sha256((h25_pair.EDGE / "lio_channel.py").read_bytes()).hexdigest()
    )


@pytest.mark.parametrize(
    ("modes", "drop", "probe"),
    [
        (("first", "review"), False, "short"),
        (("first",), True, "long"),
        (("review",), False, "unknown"),
    ],
)
def test_probe_cannot_be_mixed_with_detection_faults_or_a_pair(
    tmp_path, modes, drop, probe
):
    with pytest.raises(ValueError, match="isolated timing probe"):
        h25_pair.run_pair(
            tmp_path, "survey" + "2" * 19, tmp_path / "ctrl", modes, drop, probe
        )


@pytest.mark.parametrize(
    "mode,drop,timing",
    [
        (("first",), False, "short"),
        (("first",), False, "off"),
        (("first",), True, "guard"),
        (("first", "review"), False, "guard"),
        (("review",), False, "guard"),
    ],
)
def test_delayed_station_only_on_one_guarded_baseline(tmp_path, mode, drop, timing):
    with pytest.raises(ValueError, match="station delay"):
        h25_pair.run_pair(
            tmp_path, "survey" + "1" * 19, tmp_path / "ctrl", mode, drop, timing, True
        )


@pytest.mark.parametrize(
    "profile,timing,drop,slow",
    [
        ("damped", "off", False, False),
        ("interior", "off", False, False),
        ("interior", "guard", False, True),
        ("damped", "long", False, False),
        ("damped", "guard", True, False),
        ("damped", "guard", False, True),
        ("typo", "guard", False, False),
    ],
)
def test_guarded_aim_does_not_mix_disturbances(tmp_path, profile, timing, drop, slow):
    with pytest.raises(ValueError, match="aim comparison"):
        h25_pair.run_pair(
            tmp_path,
            "survey" + "1" * 19,
            tmp_path / "ctrl",
            ("first",),
            drop,
            timing,
            slow,
            profile,
        )
