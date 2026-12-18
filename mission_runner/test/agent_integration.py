"""ROS 2 closed-loop fixture. Synthetic camera, real scene node, simulated control Actions."""
import argparse
import json
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile
import time
from threading import Thread

import cv2
import numpy as np
import rclpy
from messages.action import HoldPosition, TrackVelocity
from messages.msg import MissionStatus
from messages.srv import DecideMission
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from visual_integration import BIN, NS, ROOT, SceneNode
from yolip.scripts.scene import analyze
sys.path.insert(0, str(ROOT / "mission_runner/scripts"))
from mission_agent import experience, replay, validator


class Fixture(SceneNode):
    def reset(self, case):
        self.case = case
        self.offset = self.pulses = self.observations = self.replies = 0
        self.actions = []
        self.holding = False

    def next_frame(self, handle):
        # The simulated camera moves only in response to the real C++ PID output.
        self.observations += 1
        time.sleep(0.04)
        frame = np.zeros((240, 320, 3), np.uint8)
        lost = (self.case in ("C", "bad_plan", "hold_failed", "stop", "never_found", "BC")
                and self.pulses == 1)
        if lost and self.missing <= 0:
            lost = self.case == "never_found"
        if self.case == "brief" and self.pulses == 1:
            lost = self.missing == 4
        if lost:
            self.missing -= 1
        else:
            dual = self.case in ("B", "bad_id", "extra", "stale", "timeout", "vanished", "duplicate", "offline", "BC")
            if self.case != "vanished" or self.observations == 1:
                cv2.circle(frame, (235 + self.offset, 120), 31, (0, 255, 255), -1)
                if dual:
                    cv2.circle(frame, (85 + self.offset, 120), 25, (0, 255, 255), -1)
        image = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        image.header.frame_id = "down"
        image.header.stamp = self.get_clock().now().to_msg()
        return image

    def velocity(self, handle):
        cmd = handle.request
        self.actions.append(cmd)
        assert cmd.vz == cmd.vx == cmd.yaw_rate == 0 and abs(cmd.vy) <= 0.25
        self.holding = False
        time.sleep(cmd.duration_sec)
        self.offset += round(cmd.vy * cmd.duration_sec * 1600)
        self.pulses += 1
        handle.succeed()
        return TrackVelocity.Result(success=True)

    def hold(self, handle):
        self.actions.append(handle.request)
        time.sleep(handle.request.stable_time_sec)
        if self.case == "hold_failed":
            handle.abort()
            return HoldPosition.Result(success=False, message="No position lock")
        self.holding = True
        handle.succeed()
        return HoldPosition.Result(success=True)

    def respond(self, request, response):
        self.replies += 1
        assert self.holding, "Decision before hold confirmation"
        ctx = json.loads(request.context_json)
        check = validator(json.loads(request.schema_json))
        response.request_id = request.request_id
        if ctx["reason"] == "TARGET_AMBIGUOUS":
            assert len(ctx["candidates"]) == 2
            choice = {"tool": "select_target", "target_id": 2}
            assert not check.is_valid({"tool": "select_target", "target_id": 3})
        else:
            assert ctx["reason"] == "TARGET_LOST" and self.missing == 1
            choice = {"tool": "replan", "plan": ["search", "align", "hold"], "search_frames": 3}
            assert not check.is_valid({"tool": "select_target", "target_id": 1})
        check.validate(choice)
        if self.case == "bad_id":
            choice["target_id"] = 99
        if self.case == "extra":
            choice["vx"] = 1
        if self.case == "bad_plan":
            choice["plan"] = ["search", "land"]
        if self.case == "stop":
            choice = {"tool": "stop"}
        if self.case == "stale":
            response.request_id = "old"
        if self.case == "timeout":
            time.sleep(0.4)
        response.decision_json = json.dumps(choice)
        if self.case == "duplicate":
            response.decision_json = '{"tool":"select_target","target_id":99,"target_id":1}'
        return response


def main(args, history):
    params = ["--ros-args", "-r", "__ns:=" + NS, "-p", "image_topic:=mock_image"]
    document = json.loads((ROOT / "tasks/vision_find_hold.json").read_text())
    if args.clip:
        params.extend(["-p", "semantic_head:=clip", "-p", f"clip_cache_directory:={args.clip}"])
        document["steps"][0]["target"]["label"] = "黄色圆形"
    history.mkdir(exist_ok=True, parents=True)
    task = history / "fixture.json"
    task.write_text(json.dumps(document))
    rclpy.init(args=params)
    camera = Fixture()
    if args.clip:
        # Lazy Torch setup can exceed the frame age limit. Warm up before any mission starts.
        frame = np.zeros((240, 320, 3), np.uint8)
        cv2.circle(frame, (160, 120), 31, (0, 255, 255), -1)
        if not analyze(frame, color="yellow", shape="circle", label="黄色圆形", head=camera.head):
            raise RuntimeError("CLIP warm-up did not recognize the fixture")
    driver = Node("agent_fixture")
    servers = [ActionServer(driver, TrackVelocity, "track_velocity", execute_callback=camera.velocity),
               ActionServer(driver, HoldPosition, "hold_position", execute_callback=camera.hold)]
    statuses = []
    driver.create_subscription(MissionStatus, "mission_status", statuses.append, 128,
                               callback_group=MutuallyExclusiveCallbackGroup())
    exec_ = MultiThreadedExecutor(num_threads=6)
    exec_.add_node(driver)
    exec_.add_node(camera)
    worker = Thread(target=exec_.spin)
    worker.start()
    metrics = []
    service = None
    agent = None

    def run(case, enabled, expected, budget=3):
        camera.reset(case)
        camera.missing = 4
        statuses.clear()
        old = set(history.glob("*.jsonl"))
        config = ["vision.frame:=down", "vision.width:=320", "vision.height:=240",
                  "vision.cx:=160.0", "vision.cy:=120.0", "vision.fx:=200.0", "vision.fy:=200.0",
                  "vision.kp:=1.0", "vision.ki:=0.0", "vision.kd:=0.0", "vision.max_age_sec:=2.0",
                  "agent.enabled:=" + str(enabled).lower(), f"agent.max_decisions:={budget}",
                  "agent.timeout_ms:=" + ("150" if case == "timeout" else "12000"),
                  f"history_dir:={history}"]
        cmd = [str(BIN), str(task), "--ros-args", "-r", "__ns:=" + NS]
        if case == "offline":
            cmd.extend(["-r", "decide_mission:=missing_service"])
        for param in config:
            cmd.extend(["-p", param])
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=40)
        log = result.stdout + result.stderr
        paths = set(history.glob("*.jsonl")) - old
        assert len(paths) == 1, log
        events = replay(paths.pop())
        codes = [e["code"] for e in events]
        end = events[-1]
        success = expected == "MISSION_COMPLETED"
        achieved = end["phase"] == "succeeded"
        assert (result.returncode == 0) == achieved, log
        assert end["completed"] == int(achieved) and end["total"] == 1
        for _ in range(30):
            if statuses and statuses[-1].code == end["code"]:
                break
            time.sleep(0.01)
        assert any(s.run_id == end["run_id"] and s.code == end["code"] for s in statuses), log
        requests = [e for e in events if e["needs_decision"]]
        accepted = [e for e in events if e["code"] in ("TARGET_SELECTED", "PLAN_ACCEPTED")]
        if case in ("A", "B", "C"):
            # Include failed attempts in benchmark statistics even if the model chooses stop.
            answers = [e for e in events if "decision" in e["details"]]
            cost = sum(a["elapsed_ms"] - q["elapsed_ms"] for q, a in zip(requests, answers))
            metrics.append(dict(case=case, agent=enabled, success=achieved, code=end["code"],
                                run_id=end["run_id"], actions=len(camera.actions), decisions=len(answers),
                                decision_ms=cost, elapsed_ms=end["elapsed_ms"]))
            if agent and codes[-1] != expected:
                print(case, "agent" if enabled else "static", codes[-1], end["message"], flush=True)
                return events
        assert codes[-1] == expected and achieved == success, log
        if not agent and case != "offline":
            assert camera.replies == (min(budget, len(requests)) if enabled else 0), log
        if case == "A":
            assert not requests and "TARGET_ACQUIRED" in codes
        if case in ("B", "BC") and enabled:
            chosen = accepted[0]["details"]["decision"]["target_id"]
            x = requests[0]["details"]["context"]["candidates"][chosen - 1]["x"]
            first = next(a for a in camera.actions if isinstance(a, TrackVelocity.Goal))
            assert (x - 160) * first.vy < 0 and "TARGET_CONFIRMED" in codes
        if case == "C":
            order = ["LOCAL_RECOVERY", "HOLD_CONFIRMED", "RECOVERY_FAILED", "TARGET_LOST"]
            if enabled:
                order += ["PLAN_ACCEPTED", "SEARCH_RESTARTED"]
            assert [codes.index(c) for c in order] == sorted(codes.index(c) for c in order)
            assert camera.pulses > 1 if enabled else camera.pulses == 1
            if enabled:
                start = codes.index("SEARCH_RESTARTED")
                acquired = codes.index("TARGET_ACQUIRED", start)
                assert codes[start:acquired].count("SCENE_ANALYZED") == 2
        if case == "brief":
            assert "LOCAL_RECOVERED" in codes and not requests
        if success:
            assert camera.holding and abs(abs(camera.offset) - 75) <= 5, log
        elif case not in ("BC",):
            assert camera.pulses <= int(case in ("C", "bad_plan", "hold_failed", "stop", "never_found")), log
        print(case, "agent" if enabled else "static", expected, end["elapsed_ms"], "ms", flush=True)
        return events

    try:
        if args.endpoint:
            agent = subprocess.Popen([str(BIN.with_name("mission_agent")), "--ros-args", "-r", "__ns:=" + NS,
                                      "-p", "endpoint:=" + args.endpoint, "-p", "model:=" + args.model,
                                      "-p", f"history_dir:={history}"])
            client = driver.create_client(DecideMission, "decide_mission")
            assert client.wait_for_service(timeout_sec=10), "mission_agent unavailable"
        else:
            service = driver.create_service(DecideMission, "decide_mission", camera.respond)
        for _ in range(args.repeat):
            for case in ("A", "B", "C"):
                run(case, False, "MISSION_COMPLETED" if case == "A" else "AGENT_DISABLED")
                events = run(case, True, "MISSION_COMPLETED")
                if case != "A" and events[-1]["phase"] == "succeeded":
                    ctx = next(e["details"]["context"] for e in events if e["needs_decision"])
                    assert experience(history, ctx)[0]["result"] == "succeeded"
        for enabled in (False, True):
            rows = [row for row in metrics if row["agent"] == enabled]
            print("agent" if enabled else "static", sum(r["success"] for r in rows), "/", len(rows),
                  "mean ms", round(statistics.mean(r["elapsed_ms"] for r in rows)),
                  "decisions", sum(r["decisions"] for r in rows))
        (history / "metrics.json").write_text(json.dumps(metrics, indent=2))
        if agent:
            assert all(r["code"] == ("MISSION_COMPLETED" if r["agent"] or r["case"] == "A"
                                     else "AGENT_DISABLED") for r in metrics), "Unexpected outcomes, see metrics.json"
        if not agent:
            run("brief", True, "MISSION_COMPLETED")
            run("BC", True, "MISSION_COMPLETED")
            run("BC", True, "BUDGET_EXHAUSTED", budget=1)
            for case, error in (("bad_id", "INVALID_DECISION"), ("extra", "INVALID_DECISION"),
                                ("bad_plan", "INVALID_DECISION"), ("duplicate", "INVALID_DECISION"),
                                ("stale", "STALE_DECISION"),
                                ("hold_failed", "HOLD_FAILED"), ("stop", "AGENT_STOP"),
                                ("vanished", "STALE_TARGET"), ("never_found", "SEARCH_EXHAUSTED"),
                                ("timeout", "DECISION_TIMEOUT")):
                run(case, True, error)
            run("offline", True, "AGENT_UNAVAILABLE")
    finally:
        if agent:
            agent.terminate()
            agent.wait(timeout=5)
        exec_.shutdown()
        worker.join()
        for server in servers:
            server.destroy()
        if service:
            driver.destroy_service(service)
        camera.destroy_node()
        driver.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--endpoint", help="Use a real schema-capable chat completions service for A/B/C")
    parser.add_argument("--model", default="local")
    parser.add_argument("--clip", type=Path, help="CN-CLIP cache directory")
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--history", type=Path)
    options = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        main(options, (options.history or Path(tmp)).resolve())
