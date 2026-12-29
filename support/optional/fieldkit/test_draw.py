"""Physical print-sheet generation and independent post-flight audit."""

from pathlib import Path
from xml.etree import ElementTree as ET
import json

import cv2 as cv
import pytest

import audit
import rack_draw

SOURCE = Path(rack_draw.__file__).parent / "worlds/nuedc_2024.world"


def generate(out, seed):
    tree = ET.parse(SOURCE)
    rack_draw.build(tree.find("world"), out, seed)
    tree.write(out / "scene.world")
    return tree


def test_printed_order_is_reproducible_but_independent_of_canonical_slots(tmp_path):
    first, second, third = [tmp_path / str(i) for i in range(3)]
    generate(first, 0)
    generate(second, 0)
    generate(third, 2**32 - 1)
    one, names = audit.rack_truth(first)
    two, other = audit.rack_truth(second)
    three, _ = audit.rack_truth(third)
    assert one == two and names == other and one != three
    assert sorted(one.values()) == sorted(three.values()) == list(range(1, 25))
    # Post-flight checks need neither the permutation generator nor a pilot index.
    (first / "draw/fixture.json").unlink()
    assert audit.rack_truth(first)[0] == one
    source = json.loads(audit.TRUTH.read_text())["qr"]
    groups = [{source[face + str(i)] for i in range(1, 7)} for face in "ABCD"]
    assert all({one[f + str(i)] for i in range(1, 7)} not in groups for f in "ABCD")


def test_audit_uses_actual_archived_pixels(tmp_path):
    generate(tmp_path, 17)
    image = next((tmp_path / "draw/textures").glob("*A.png"))
    raw = cv.imread(str(image))
    raw[rack_draw.square(0)] = raw[rack_draw.square(1)]
    assert cv.imwrite(str(image), raw)
    with pytest.raises(ValueError, match="corrupt rack permutation"):
        audit.rack_truth(tmp_path)


def test_rejects_mixed_draw_and_stale_faces(tmp_path):
    tree = generate(tmp_path, 19)
    with pytest.raises(ValueError, match="original face materials"):
        rack_draw.build(tree.find("world"), tmp_path / "other", 20)
    next(
        n
        for n in tree.findall(".//script/name")
        if (n.text or "").startswith("NUEDC/draw_")
    ).text = "NUEDC/rack_A"
    tree.write(tmp_path / "scene.world")
    with pytest.raises(ValueError):
        audit.rack_truth(tmp_path)


def test_default_field_and_legacy_swap(tmp_path):
    tree = ET.parse(SOURCE)
    tree.write(tmp_path / "scene.world")
    expected = json.loads(audit.TRUTH.read_text())["qr"]
    assert audit.rack_truth(tmp_path) == (expected, list("ABCD"))
    for node in tree.findall(".//script/name"):
        if (node.text or "").startswith("NUEDC/rack_"):
            node.text = node.text[:-1] + node.text[-1].translate(
                str.maketrans("ABCD", "CDAB")
            )
    tree.write(tmp_path / "scene.world")
    actual, names = audit.rack_truth(tmp_path)
    assert names == list("CDAB") and actual["A2"] == expected["C2"]


@pytest.mark.parametrize("bad", [-1, 2**32, True, "12"])
def test_invalid_seed_has_no_output(tmp_path, bad):
    with pytest.raises(ValueError):
        generate(tmp_path, bad)
    assert not list(tmp_path.iterdir())


def test_pair_rejects_stale_index_or_correct_ticket_from_different_draw():
    from audit_pair import compare

    truth = json.loads(audit.TRUTH.read_text())["qr"]
    slots = {str(n): s for s, n in truth.items()}
    ask = "12"
    observed = {ask: slots[ask]}
    assert compare(truth, truth, slots, observed, slots, ask) == slots[ask]
    # Same ticket, two unrelated entries stale. Checking only the ticket would miss this.
    stale = dict(slots)
    stale["1"], stale["2"] = stale["2"], stale["1"]
    with pytest.raises(ValueError, match="station index"):
        compare(truth, truth, slots, observed, stale, ask)
    switched = {s: int(n) for n, s in stale.items()}
    with pytest.raises(ValueError, match="changed"):
        compare(truth, switched, slots, observed, slots, ask)
    with pytest.raises(ValueError, match="ticket"):
        compare(truth, truth, slots, {"1": slots["1"]}, slots, ask)
