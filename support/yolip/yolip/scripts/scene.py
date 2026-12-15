"""Per-instance segmentation and optional semantic scoring, independent of ROS."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Segment:
    runs: list[int]
    label: str
    color: str
    shape: str
    confidence: float


def encode_runs(mask):
    """Horizontal foreground runs. Row boundaries never share a run."""
    padded = np.pad(mask.astype(np.int8), ((0, 0), (1, 1)))
    edges = np.diff(padded, axis=1)
    rows, start = np.where(edges == 1)
    _, stop = np.where(edges == -1)
    return np.column_stack((rows * mask.shape[1] + start, stop - start)).ravel().tolist()


def color_masks(image):
    h, s, v = cv2.split(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
    saturated = (s >= 80) & (v >= 65)
    return {
        "yellow": saturated & (h >= 20) & (h <= 36),
        "green": saturated & (h >= 37) & (h <= 85),
        "blue": saturated & (h >= 95) & (h <= 135),
        "red": saturated & ((h <= 10) | (h >= 170)),
    }


def shape_of(mask):
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return "other"
    contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(contour)
    perimeter = cv2.arcLength(contour, True)
    if perimeter <= 0 or area <= 0:
        return "other"
    _, (w, h), _ = cv2.minAreaRect(contour)
    fill = area / (w * h)
    if fill >= 0.90:
        return "rectangle"
    if (4 * np.pi * area / perimeter**2 >= 0.80 and min(w, h) >= 0.83 * max(w, h)
            and np.count_nonzero(mask) >= 0.9 * area):
        return "circle"
    return "other"


def color_instances(masks, color):
    for name, binary in masks.items():
        if color and color != name:
            continue
        count, indices, stats, _ = cv2.connectedComponentsWithStats(binary.astype(np.uint8))
        for index in range(1, count):
            if stats[index, cv2.CC_STAT_AREA] >= 16:
                yield indices == index, name, 1.0


class YoloMasks:
    """Load an instance segmentation checkpoint only when explicitly configured."""

    def __init__(self, weights):
        from ultralytics import YOLO
        self.model = YOLO(weights)
        if self.model.task != "segment":
            raise ValueError("segmentation_weights must be an instance segmentation checkpoint")

    def __call__(self, image):
        result = self.model.predict(image, retina_masks=True, verbose=False)[0]
        if result.masks is None:
            if len(result.boxes):
                raise ValueError("detector returned boxes without masks")
            return
        for mask, box in zip(result.masks.data, result.boxes, strict=True):
            yield mask.cpu().numpy() > 0.5, result.names[int(box.cls.item())], float(box.conf.item())


class ClipHead:
    """Compare a masked crop with a positive prompt and explicit distractors."""

    def __init__(self, cache, backbone="RN50"):
        from . import clip
        self.device = clip.device
        self.model, self.preprocess = clip.load_model(cache, backbone)

    def __call__(self, image, masks, label):
        import torch
        from cn_clip.clip import tokenize
        from PIL import Image

        prompts = [label, "背景", "其他物体"]
        if label in prompts[1:]:
            raise ValueError("CLIP label conflicts with a negative prompt")
        text = tokenize(prompts).to(self.device)
        scores = {}
        with torch.inference_mode():
            crops = []
            for mask in masks:
                x, y, w, h = cv2.boundingRect(mask.astype(np.uint8))
                crop = image[y:y+h, x:x+w].copy()
                crop[~mask[y:y+h, x:x+w]] = 127
                rgb = Image.fromarray(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB))
                crops.append(self.preprocess(rgb))
            for start in range(0, len(crops), 8):
                images = torch.stack(crops[start:start+8]).to(self.device)
                logits, _ = self.model.get_similarity(images, text)
                for index, probs in enumerate(logits.softmax(dim=-1).cpu(), start):
                    if int(probs.argmax()) == 0:
                        scores[index] = float(probs[0])
        return scores


def analyze(image, *, color="", shape="", label="", segmenter=None, head=None):
    if not (color or shape or label):
        raise ValueError("empty scene query")
    colors = color_masks(image)
    if color and color not in colors:
        raise ValueError("unsupported color")
    if shape and shape not in ("circle", "rectangle"):
        raise ValueError("unsupported shape")
    if label and segmenter is None and head is None:
        raise ValueError("semantic label requires a segmenter or semantic head")
    source = segmenter(image) if segmenter else color_instances(colors, color)
    masks, candidates = [], []
    for mask, name, confidence in source:
        if mask.shape != image.shape[:2] or mask.dtype != np.bool_:
            raise ValueError("expected full-resolution binary mask")
        if not np.isfinite(confidence) or not 0 <= confidence <= 1:
            raise ValueError("invalid segmentation score")
        area = np.count_nonzero(mask)
        if not area:
            continue
        dominant = next((key for key, pixels in colors.items()
                         if np.count_nonzero(mask & pixels) > 0.5 * area), "other")
        if color and dominant != color:
            continue
        geometry = shape_of(mask)
        if shape and shape != geometry:
            continue
        if label and head is None and label != name:
            continue
        if len(masks) >= 64:
            raise ValueError("too many candidates, refine the query")
        masks.append(mask)
        candidates.append(Segment(encode_runs(mask), name, dominant, geometry, confidence))

    if not (label and head and candidates):
        return candidates
    scores = head(image, masks, label)
    matched = []
    for index, score in scores.items():
        if not 0 <= index < len(masks) or not 0 <= score <= 1:
            raise ValueError("invalid semantic match")
        item = candidates[index]
        item.label = label
        item.confidence = min(item.confidence, score)
        matched.append(item)
    return matched
