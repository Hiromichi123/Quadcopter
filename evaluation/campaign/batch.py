"""Run a finite list of local development probes and optionally return the workbench to idle."""

import argparse
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from urllib.request import Request, urlopen


def request(path="status", body=None):
    req = Request(
        "http://127.0.0.1:18773/" + path,
        data=json.dumps(body).encode() if body else None,
        headers={
            "Origin": "http://127.0.0.1:18771",
            "Content-Type": "application/json",
        },
    )
    with urlopen(req, timeout=20) as response:
        return json.load(response)


def active(state):
    dev = state["edge"]
    return bool(
        state["busy"]
        or dev["job"].get("running")
        or dev.get("processes")
        or dev.get("conflict")
        or (state.get("slot") or {}).get("is_processing")
    )


def ready(state):
    return (
        state["profile"] == "edge"
        and state["target"] == "8b"
        and state["online"]
        and state["edge"]["connected"]
        and state["edge"]["model"] == "8b"
    )


def idle_device(state):
    dev = state["edge"]
    return (
        dev["connected"]
        and not active(state)
        and not dev.get("model")
        and all(dev["units"].get(model) == "inactive" for model in ("8b", "30b"))
    )


def idle_edge(state):
    return state["profile"] == "edge" and idle_device(state)


def send(state, action, value=""):
    if active(state):
        raise RuntimeError("workbench occupied")
    request(
        "edge",
        dict(
            profile=state["profile"], target=state["target"], action=action, value=value
        ),
    )


def wait(predicate, seconds=50):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        s = request()
        if predicate(s):
            return s
        time.sleep(0.5)
    raise TimeoutError("workbench did not reach the required state")


def owns(state, address, job_id, model_name):
    """Check the action ticket as well as the board after each potentially long wait."""
    dev = state["edge"]
    job = dev["job"]
    return bool(
        address
        and job_id
        and state["profile"] == "edge"
        and dev["connected"]
        and dev["address"] == address
        and job.get("id") == job_id
        and job.get("action") == "model"
        and job.get("model") == model_name
    )


def release(address, start_id, *, keep_connection=False):
    """Release only an idle model job created by this runner, including a stalled cold start."""
    s = request()
    if owns(s, address, start_id, "8b") and active(s):
        try:
            s = wait(
                lambda current: (
                    not owns(current, address, start_id, "8b") or not active(current)
                ),
                12,
            )
        except TimeoutError:
            return False
    if not owns(s, address, start_id, "8b") or active(s):
        return False
    if s["edge"]["model"] == "8b" and s["target"] == "8b":
        send(s, "model", "stop")
        stop_id = request()["edge"]["job"].get("id")
        if not stop_id or start_id == stop_id:
            return False
        s = wait(
            lambda current: (
                not owns(current, address, stop_id, "stop") or idle_edge(current)
            ),
            65,
        )
        if not owns(s, address, stop_id, "stop"):
            return False
    if not idle_edge(s):
        return False
    send(s, "profile", "local")
    s = wait(lambda current: current["profile"] == "local")
    if (
        not keep_connection
        and s["edge"]["address"] == address
        and s["edge"]["connected"]
        and not active(s)
    ):
        send(s, "disconnect")
    return True


@contextmanager
def model(manage):
    """A pre-existing 8B session is borrowed and never stopped."""
    state = request()
    if active(state):
        raise RuntimeError("workbench occupied")
    if ready(state):
        yield
        return
    if not manage or state["profile"] != "local":
        raise RuntimeError("start AGX simulation 8B or provide an idle local workbench")
    # A user can monitor the paired board while keeping inference routed locally.
    # Never bounce that monitor, switch boards, or take over a resident model.
    dev = state["edge"]
    keep_connection = bool(dev.get("wanted") or dev.get("connected"))
    identity = None
    if keep_connection:
        if not dev.get("wanted") or not dev.get("address") or not idle_device(state):
            raise RuntimeError("wait for an idle, connected AGX monitor")
        identity = dev["address"]
    start_id = None
    send(state, "profile", "edge")
    try:
        s = wait(
            lambda s: s["edge"]["connected"] and not s["edge"]["job"].get("running")
        )
        if keep_connection and s["edge"]["address"] != identity:
            raise RuntimeError("monitored AGX changed before launch")
        identity = s["edge"]["address"]
        if not identity or not idle_edge(s) or s["edge"]["stats"]["available"] <= 13500:
            raise RuntimeError("edge is not idle or has too little free memory")
        send(s, "model", "8b")
        start_id = request()["edge"]["job"].get("id")
        # The agent's model RPC can take 180 s (235 s transport timeout).
        # The server can continue loading after that RPC has returned.
        s = wait(
            lambda current: (
                not owns(current, identity, start_id, "8b")
                or (ready(current) and not active(current))
            ),
            360,
        )
        if not owns(s, identity, start_id, "8b"):
            raise RuntimeError("model ownership changed during launch")
        yield
    finally:
        if start_id:
            if not release(identity, start_id, keep_connection=keep_connection):
                print(
                    "Workbench busy or ownership changed. No further cleanup issued.",
                    file=sys.stderr,
                )
        else:
            s = request()
            if (
                not active(s)
                and s["profile"] == "edge"
                and (
                    (identity and s["edge"]["address"] == identity)
                    or (not identity and not s["edge"]["connected"])
                )
            ):
                send(s, "profile", "local")
                s = wait(lambda current: current["profile"] == "local")
                if (
                    not keep_connection
                    and not active(s)
                    and s["edge"].get("wanted")
                    and (not s["edge"]["connected"] or s["edge"]["address"] == identity)
                ):
                    send(s, "disconnect")


def stop(_sig, _frame):
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise InterruptedError("batch stop requested")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("upstream", type=Path)
    parser.add_argument("root", type=Path)
    parser.add_argument("units", type=int, nargs="*", metavar="UNIT")
    parser.add_argument("--held-out", nargs="+", metavar="ID")
    parser.add_argument("--retry-init", metavar="RUN")
    parser.add_argument("--compare-approach", metavar="RUN")
    parser.add_argument("--manage-model", action="store_true")
    parser.add_argument("--steps", type=int, choices=range(1, 21), default=20)
    parser.add_argument("--confirm-read", action="store_true")
    args = parser.parse_args()
    retry = args.retry_init is not None
    compare = args.compare_approach is not None
    if sum([bool(args.units), bool(args.held_out), retry, compare]) != 1 or any(
        n not in range(3) for n in args.units
    ):
        parser.error(
            "choose units, --held-out IDs, --compare-approach RUN or --retry-init RUN"
        )
    if (args.held_out or retry or compare) and (args.confirm_read or args.steps != 20):
        parser.error("held-out runs use full task budgets and automatic read selection")
    if len(args.units) != len(set(args.units)):
        parser.error("use each unit at most once per batch")
    signal.signal(signal.SIGTERM, stop)
    lock = Path.home() / "quad-sim/artifacts/flight/mb-batch.lock"
    with lock.open("a") as fd:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if (args.root / "STOP").exists():
            raise InterruptedError("STOP file present")
        if compare:
            from mb_split import select_approach

            task_list = [select_approach(args.root, args.compare_approach)]
            flag, ids = "--compare-approach", [args.compare_approach]
        elif retry:
            flag, ids = "--retry-init", [args.retry_init]
            from mb_split import retry_init

            task_list = [retry_init(args.root, args.retry_init)]
        elif args.held_out:
            from mb_split import select

            flag, ids = "--held-out", args.held_out
            task_list = select(args.root, args.held_out)
        else:
            from missionbench import catalog

            flag, ids = "--unit", args.units
            items = catalog(args.root / "test_dataset.zip")
            task_list = [items[k] for k in args.units]
        from mb_resource import preflight

        for entry in task_list:
            preflight(entry.environment)
        with model(args.manage_model):
            for n in ids:
                if (args.root / "STOP").exists():
                    raise InterruptedError("STOP file present")
                command = [
                    sys.executable,
                    str(Path(__file__).with_name("mb_run.py")),
                    str(args.upstream),
                    str(args.root),
                    flag,
                    str(n),
                    "--steps",
                    str(args.steps),
                    "--grounded",
                ]
                if args.confirm_read:
                    command.append("--confirm-read")
                child = subprocess.Popen(command, start_new_session=True)
                try:
                    while child.poll() is None:
                        if (args.root / "STOP").exists():
                            raise InterruptedError("STOP file present")
                        time.sleep(0.5)
                    if child.returncode:
                        raise RuntimeError(f"mission {n} exited {child.returncode}")
                finally:
                    if child.poll() is None:
                        os.killpg(child.pid, signal.SIGTERM)
                        try:
                            child.wait(18)
                        except subprocess.TimeoutExpired:
                            os.killpg(child.pid, signal.SIGKILL)
                            child.wait()


if __name__ == "__main__":
    main()
