"""Journal and render private H25 SITL observations off the control thread."""

import json
import queue
import threading
import time

from lio_recovery import reply_deadline


def apply_velocity(vehicle, velocity, sample, reply, *, clock=time.monotonic):
    """Measure host setpoint assignment, not delivery to or execution by PX4."""
    if not sample <= reply <= clock():
        raise ValueError("invalid command timeline")
    reply_deadline(sample, clock())
    vehicle.velocity(*velocity)
    assigned = clock()
    try:
        reply_deadline(sample, assigned)
    except TimeoutError:
        vehicle.brake()
        raise
    return dict(
        sample_ns=round(sample * 1e9),
        reply_ns=round(reply * 1e9),
        setpoint_ns=round(assigned * 1e9),
    )


class StationWriter:
    """Single producer, single writer. Only paints may be merged, never journal rows.

    The producer hands off JSON strings. The writer alone owns cells, track,
    and the open files. Never join this thread with the vehicle still armed.
    """

    def __init__(self, folder, render, *, slow=False, limit=512):
        if limit < 1:
            raise ValueError("invalid journal capacity")
        self.folder = folder
        self.render = render
        self.slow = slow
        self.limit = limit
        # Stop accepting control ticks at the soft limit. Keep space for the
        # AUTO.LAND observer (at most 35 s at 25 Hz), plus the end marker.
        self.pending = queue.Queue(maxsize=limit + 901)
        self.thread = None
        self.ready = threading.Event()
        self.closed = False
        self.error = None

    def start(self, plan, blocked):
        if self.thread is not None or self.closed:
            raise RuntimeError("station already started or closed")
        snapshot = json.dumps([plan, blocked], allow_nan=False)
        self.thread = threading.Thread(
            target=self._write, args=(snapshot,), name="h25-station", daemon=True
        )
        self.thread.start()
        if not self.ready.wait(5):
            raise TimeoutError("station writer startup")
        self.check()

    def check(self):
        if self.error is not None:
            raise RuntimeError("station output failed") from self.error
        if self.closed or self.thread is None:
            raise RuntimeError("station not active")
        if self.pending.qsize() >= self.limit:
            raise BufferError("station journal backlog")

    def record(self, row, *, refresh=False):
        if self.closed or self.thread is None:
            raise RuntimeError("station not active")
        text = json.dumps(
            row, ensure_ascii=False, allow_nan=False, separators=(",", ":")
        )
        try:
            self.pending.put_nowait((time.monotonic_ns(), text, refresh))
        except queue.Full as exc:
            self.error = exc
            if row["phase"] != "auto_land":
                raise BufferError("station journal full") from exc

    def close(self, timeout=5):
        if self.closed:
            return
        self.closed = True
        if self.thread is None:
            return
        try:
            self.pending.put_nowait(None)
        except queue.Full as exc:
            raise BufferError("station journal not drained") from exc
        self.thread.join(timeout)
        if self.thread.is_alive():
            raise TimeoutError("station writer did not finish")
        if self.error is not None:
            raise RuntimeError("station output failed") from self.error

    def _write(self, snapshot):
        try:
            with (
                (self.folder / "ground.jsonl").open("x", buffering=1) as journal,
                (self.folder / "station.jsonl").open("x", buffering=1) as trace,
            ):
                self.ready.set()
                self._consume(journal, trace, *json.loads(snapshot))
        except Exception as exc:
            self.error = exc
            self.ready.set()

    def _consume(self, journal, trace, plan, blocked):
        track, cells = [], {}
        total = 0
        stop = False
        while not stop:
            item = self.pending.get()
            if item is None:
                return
            batch = [item]
            # Drain just the backlog at this point. Never starve the display.
            for _ in range(self.pending.qsize()):
                nxt = self.pending.get_nowait()
                if nxt is None:
                    stop = True
                    break
                batch.append(nxt)
            paints = 0
            start = time.monotonic_ns()
            for _, text, refresh in batch:
                journal.write(text + "\n")
                total += 1
                event = json.loads(text)
                if "cell" in event:
                    cells[event["cell"]] = event["objects"]
                    print(
                        "observation",
                        event["cell"],
                        event["objects"],
                        round(event["t"], 2),
                        flush=True,
                    )
                if event.get("lio") and (event["phase"] != "auto_land" or refresh):
                    track.append(event["lio"]["xyz"][:2])
                paints += int(refresh)
            stats = dict(
                rows=total,
                batch=len(batch),
                queued_ns=batch[0][0],
                start_ns=start,
                journal_ns=time.monotonic_ns(),
                requests=paints,
                cells=len(cells),
                seq=event.get("seq"),
                final=bool(
                    event.get("landed")
                    and not event.get("armed")
                    and event["phase"] == "auto_land"
                ),
            )
            if paints and self.error is None:
                # This fixed test pause is private to the worker. Never inject
                # it into sensing, the flight controller or the paired AGX.
                if self.slow and len(cells) == 60 and event["phase"] != "auto_land":
                    self.slow = False
                    stats["pause_ns"] = time.monotonic_ns()
                    time.sleep(1.1)
                    stats["resume_ns"] = time.monotonic_ns()
                try:
                    self.render(self.folder, plan, blocked, cells, track)
                except Exception as exc:
                    # Preserve the failure and keep recording landing telemetry.
                    self.error = exc
                    stats["error"] = str(exc)
            stats["finish_ns"] = time.monotonic_ns()
            trace.write(json.dumps(stats) + "\n")
