"""Latest image snapshot, replaced at the camera's own update rate."""

from dataclasses import dataclass

from builtin_interfaces.msg import Time
from numpy import uint8
from numpy.typing import NDArray


@dataclass(frozen=True)
class CameraFrameContext:
    """Created by the image subscription and read by region detection.

    The stamp comes from the camera header. The BGR image is treated as
    read-only while the action holds it. A new callback replaces the snapshot.
    """

    stamp: Time
    image: NDArray[uint8]
