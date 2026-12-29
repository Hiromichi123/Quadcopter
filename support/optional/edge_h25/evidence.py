"""H25 observation ledger. No scene labels, evaluator, or Gazebo poses are inputs."""

from collections import Counter
import math
from statistics import median


def distance(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def associate(previous, current, radius):
    """Maximum cardinality, then minimum summed association distance for small ROIs."""
    if len(previous) > 16 or len(current) > 8:
        raise ValueError("too many candidates in a cell")
    # Bits are observations in this frame. Each track may consume at most one.
    states = {0: (0.0, ())}
    for i, old in enumerate(previous):
        snapshot = list(states.items())
        for j, new in enumerate(current):
            if old["name"] != new["name"] or distance(old, new) >= radius:
                continue
            d = distance(old, new)
            for mask, (cost, path) in snapshot:
                if mask & (1 << j):
                    continue
                key = mask | (1 << j)
                option = cost + d, path + ((i, j),)
                if key not in states or option < states[key]:
                    states[key] = option
    return min(states.values(), key=lambda item: (-len(item[1]), item))[1]


class CellVote:
    """At most three real camera exposures. Keep independent evidence for each animal."""

    def __init__(self, cell, radius):
        self.cell, self.radius = cell, radius
        self.frames = []
        self.tracks = []
        self.outside = 0

    def add(self, seq, observations):
        if len(self.frames) >= 3 or (self.frames and seq <= self.frames[-1]):
            raise ValueError("invalid exposure order")
        valid = []
        for item in observations:
            if not all(
                math.isfinite(v)
                for v in (item["x"], item["y"], *item["hit"], *item["local_hit"])
            ):
                raise ValueError("non-finite target")
            if not inside(self.cell, (item["x"], item["y"]), 0.25):
                self.outside += 1
                continue
            valid.append(item)
        pairs = associate([t[-1][1] for t in self.tracks], valid, self.radius)
        self.frames.append(seq)
        for i, j in pairs:
            self.tracks[i].append((seq, valid[j]))
        used = {j for _, j in pairs}
        for j, item in enumerate(valid):
            if j not in used:
                self.tracks.append([(seq, item)])

    def needs_frame(self):
        if len(self.frames) == 1:
            return bool(self.tracks or self.outside)
        return len(self.frames) == 2 and any(len(t) == 1 for t in self.tracks)

    def confirmed(self):
        accepted = []
        for track in self.tracks:
            if len(track) < 2:
                continue
            # Association uses registered map coordinates. Control uses the most
            # recent available local hit. Never average two different LIO frames.
            item = dict(track[-1][1])
            for axis in ("x", "y"):
                item[axis] = round(median(v[axis] for _, v in track), 5)
            item["evidence_frames"] = [seq for seq, _ in track]
            accepted.append(item)
        return accepted


def inside(cell, pt, half):
    return max(abs(int(cell[1]) * 0.5 - pt[0]), abs(int(cell[3]) * 0.5 - pt[1])) < half


class Ledger:
    def __init__(self):
        self.targets = {}
        self.settled = {}
        self.processed = set()
        self.rejected = Counter()

    def commit(self, vote):
        if vote.cell in self.processed or vote.needs_frame():
            raise ValueError("cell already committed or missing independent evidence")
        self.processed.add(vote.cell)
        self.rejected["outside"] += vote.outside
        accepted = vote.confirmed()
        self.rejected["singleton"] += len(vote.tracks) - len(accepted)
        result = []
        for obj in accepted:
            if any(
                old["cell"] != vote.cell
                and old["name"] == obj["name"]
                and distance(old, obj) < 0.06
                for old in self.targets.values()
            ):
                self.rejected["overlap"] += 1
                continue
            tag = f"T{len(self.targets) + 1:03d}"
            obj = dict(obj, target_id=tag, cell=vote.cell)
            self.targets[tag] = obj
            result.append(obj)
        return result

    def finish(self, tag, outcome):
        if (
            tag not in self.targets
            or tag in self.settled
            or outcome not in ("settled", "expired", "outside")
        ):
            raise ValueError("invalid or duplicate indication receipt")
        self.settled[tag] = outcome

    def summary(self):
        if self.targets.keys() != self.settled.keys():
            raise ValueError("missing indication receipts")
        return dict(
            targets=len(self.targets),
            outcomes=dict(Counter(self.settled.values())),
            rejected=dict(self.rejected),
            status=self.settled,
        )


class EmptyReview:
    """Spend a bounded number of extra captures when a blank verdict contradicts image energy."""

    def __init__(self, budget=6):
        if type(budget) is not int or not 0 <= budget <= 12:
            raise ValueError("invalid empty review budget")
        self.budget = budget
        self.selected = []
        self.exhausted = []
        self.visited = set()

    def request(self, cell, detections, ratio):
        if cell in self.visited or not math.isfinite(ratio) or ratio < 0:
            raise ValueError("expected a new cell and a finite residual")
        self.visited.add(cell)
        # Twice the detector's minimum visible foreground energy.
        if detections or ratio < 2.0:
            return False
        if len(self.selected) >= self.budget:
            self.exhausted.append(cell)
            return False
        self.selected.append(cell)
        return True
