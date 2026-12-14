"""Label alignment: the shift, the guard that makes it safe, and the CSV round trip.

No decoder and no footage needed: ``align_labels`` takes the decoder's output shape.
"""

from __future__ import annotations

import pytest

from mstt.cv.labels import (
    MATLAB_TO_IMAGE_PX,
    Box,
    LabelAlignmentError,
    align_labels,
    read_labels_csv,
    write_labels_csv,
)


def slots(n_frames: int) -> list[tuple | None]:
    """The decoder's shape: an empty slot, then one box per frame, box k at x = 10 k."""
    return [None] + [(10.0 * k, 5.0, 4.0, 2.0) for k in range(n_frames)]


def test_frame_i_takes_slot_i_plus_one():
    labels = align_labels(slots(3), 3)
    assert [box.x for box in labels] == [10.0 * k + MATLAB_TO_IMAGE_PX for k in range(3)]


def test_matlab_coordinates_move_half_a_pixel():
    """MATLAB puts pixel 1's centre at 1.0; here pixel 0's centre is at 0.5."""
    (box,) = align_labels([None, (1.0, 1.0, 1.0, 1.0)], 1)
    assert (box.x, box.y) == (0.5, 0.5)
    assert box.centre_u == 1.0


def test_an_empty_frame_stays_empty():
    decoded = slots(3)
    decoded[2] = None
    assert align_labels(decoded, 3)[1] is None


@pytest.mark.parametrize("n_frames", [2, 4])
def test_one_slot_too_many_or_too_few_is_refused(n_frames):
    """The decoder drops a cell it does not recognise. A dropped cell shifts every
    later label onto the wrong frame, so the count must be exact."""
    with pytest.raises(LabelAlignmentError, match="expected"):
        align_labels(slots(3), n_frames)


def test_a_filled_first_slot_is_refused():
    decoded = slots(3)
    decoded[0] = (0.0, 0.0, 1.0, 1.0)
    with pytest.raises(LabelAlignmentError, match="first label slot"):
        align_labels(decoded, 3)


def test_box_contains_its_edges_and_not_beyond():
    box = Box(10.0, 20.0, 4.0, 2.0)
    assert box.contains(10.0, 20.0) and box.contains(14.0, 22.0)
    assert not box.contains(14.01, 21.0) and not box.contains(12.0, 19.99)


def test_csv_round_trip_is_exact(tmp_path):
    labels = [Box(0.1 + 0.2, 1.0 / 3.0, 5.0, 6.0), None, Box(1e-9, 2.5, 3.0, 4.0)]
    path = tmp_path / "clip.csv"
    write_labels_csv(path, labels)
    assert read_labels_csv(path) == labels


def test_a_gap_in_the_frame_column_is_refused(tmp_path):
    path = tmp_path / "clip.csv"
    path.write_text("frame,x,y,w,h\n0,1,1,1,1\n2,1,1,1,1\n")
    with pytest.raises(ValueError, match="frame 2 where 1"):
        read_labels_csv(path)
