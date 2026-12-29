"""Opt-in test disturbance on the proposal stream, with no access to scene labels."""


class FirstMiss:
    """Suppress one first view each of a single and a multi-candidate cell."""

    def __init__(self):
        self.seen = set()

    def drop(self, proposals, repeat):
        if repeat or not proposals:
            return False
        kind = "single" if len(proposals) == 1 else "multiple"
        if kind in self.seen:
            return False
        self.seen.add(kind)
        return True
