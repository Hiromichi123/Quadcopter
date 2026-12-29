import pytest

from mb_budget import budget


def test_current_translation_restricts_remaining_budget():
    args = ([110, 0, 115], [5, 5, 5], 54, 5)
    assert budget(*args, "move_down 27")["ruled_out"]
    assert not budget(*args, "move_down 54")["ruled_out"]


def test_relaxation_gives_full_error_credit_and_reserves_submission():
    assert not budget((11.5, 0, 1.5), (0, 0, 0), 10, 2, "move_forward 10")["ruled_out"]
    assert budget((11.6, 0, 0), (0, 0, 0), 10, 2, "move_forward 10")["ruled_out"]
    assert budget((0, 0, 0), (0, 0, 0), 10, 1, "move_up 1")["ruled_out"]
    with pytest.raises(ValueError):
        budget((0, 0, 0), (0, 0, 0), 10, 2, "turn_left 1")
