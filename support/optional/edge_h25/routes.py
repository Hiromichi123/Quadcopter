from collections import deque


def key(c):
    return f"A{c[0]}B{c[1]}"


def route(cfg, axis):
    cells = {(x, y) for x in range(1, 10) for y in range(1, 8)}
    free = {p for p in cells if key(p) not in cfg["blocked"]}
    if len(free) != 60 or cfg["start"] != "A9B1" or (9, 1) not in free:
        raise ValueError("invalid competition grid")

    def path(start, end):
        todo = deque([[start]])
        seen = {start}
        while todo:
            track = todo.popleft()
            x, y = track[-1]
            if (x, y) == end:
                return track[1:]
            for n in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]:
                if n in free and n not in seen:
                    seen.add(n)
                    todo.append(track + [n])
        raise ValueError("unreachable cell")

    order = sorted(
        free,
        key=(lambda p: (p[1], p[0] * (-1) ** p[1]))
        if axis == "rows"
        else (lambda p: (-p[0], p[1] * (-1) ** (p[0] + 1))),
    )
    p = [(9, 1)]
    for goal in order:
        if goal not in p:
            p.extend(path(p[-1], goal))
    if not free.issubset(p):
        raise ValueError("incomplete")
    # Select a clear 1.2 m final approach from west or north.
    for endpoint in [(7, 1), (9, 3)]:
        dx, dy = endpoint[0] - 9, endpoint[1] - 1
        if all((9 + dx * i // 2, 1 + dy * i // 2) in free for i in (1, 2)):
            p.extend(path(p[-1], endpoint))
            return p, [4.5 + dx * 0.6, 0.5 + dy * 0.6]
    raise ValueError("approach blocked")


def plan(cfg, axis):
    path, approach = route(cfg, axis)
    return dict(
        axis=axis,
        grid=[key(p) for p in path],
        points=[[x / 2, y / 2] for x, y in path] + [approach, [4.5, 0.5]],
        length=round(0.5 * (len(path) - 1) + 1.4, 2),
    )
