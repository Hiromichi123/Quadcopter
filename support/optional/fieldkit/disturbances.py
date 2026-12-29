"""Explicit CLI-only, post-detector disturbances. No labels or scene truth are read."""


def perturb(scenario, completed, trial, candidates):
    if scenario == "blackout":
        return [], "blackout"
    if (
        scenario == "misleading"
        and not completed
        and trial == 0
        and len(candidates) == 1
    ):
        # The false positive is *more* central. Confirmation must still reject it.
        other = 24 if candidates[0]["id"] != 24 else 23
        return [
            dict(candidates[0], offset=0.72),
            dict(id=other, offset=0.01),
        ], "false_centre"
    if scenario == "mixed":
        if len(completed) == 1 and trial == 0 and len(candidates) == 1:
            other = next(
                i
                for i in range(1, 25)
                if str(i) not in completed and i != candidates[0]["id"]
            )
            return [dict(id=other, offset=0.93), *candidates], "distractor"
        if len(completed) == 2 and trial == 0:
            return [dict(id=int(next(iter(completed))), offset=0.02)], "stale"
        if len(completed) == 3 and trial < 3:
            return [], "drop"
    return candidates, ""
