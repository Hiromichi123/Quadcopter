"""Input for one DetectRegion request and its inference pipeline."""

from dataclasses import dataclass

from .camera_frame_context import CameraFrameContext


@dataclass(frozen=True)
class RegionDetectionContext:
    """Binds one request's region ID to the camera frame selected at execution."""

    region_id: int
    frame: CameraFrameContext
