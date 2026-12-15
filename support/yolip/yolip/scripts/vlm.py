"""OpenAI-compatible chat completions adapter. The endpoint owns quantization."""

import base64
import json
from urllib.request import Request, urlopen

import cv2
import numpy as np


def complete(url, model, instruction, image=None):
    if not url or not model:
        raise ValueError("provide the full chat completions URL and the served model name")
    parts = [{"type": "text", "text": instruction}]
    if image is not None:
        ok, data = cv2.imencode(".png", image)
        if not ok:
            raise ValueError("could not encode scene")
        encoded = base64.b64encode(data).decode("ascii")
        parts.append({"type": "image_url", "image_url": {"url": "data:image/png;base64," + encoded}})
    payload = dict(model=model, temperature=0, max_tokens=512,
                   messages=[{"role": "user", "content": parts}])
    request = Request(url, data=json.dumps(payload).encode("utf-8"),
                      headers={"Content-Type": "application/json"})
    with urlopen(request, timeout=15) as response:
        content = json.load(response)["choices"][0]["message"]["content"]
    result = json.loads(content)
    if not isinstance(result, dict):
        raise ValueError("VLM must return one JSON object")
    return result


class QwenHead:
    def __init__(self, url, model):
        if not url or not model:
            raise ValueError("qwen requires vlm_url and vlm_model")
        self.url, self.model = url, model

    def __call__(self, image, masks, label):
        overlay = image.copy()
        for index, mask in enumerate(masks):
            x, y, w, h = cv2.boundingRect(mask.astype(np.uint8))
            cv2.rectangle(overlay, (x, y), (x+w-1, y+h-1), (255, 0, 255), 2)
            pos = (x, max(15, y-3))
            cv2.putText(overlay, str(index), pos, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(overlay, str(index), pos, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        prompt = ('只判断图中紫框标号的候选是否符合给定类别。只返回 JSON '
                  '{"matches":[{"id":0,"score":0.95}]}。无符合项时返回空数组。'
                  'score 为 0 至 1 的匹配分。类别为 ' + json.dumps(label, ensure_ascii=False))
        result = complete(self.url, self.model, prompt, overlay)
        if set(result) != {"matches"} or not isinstance(result["matches"], list):
            raise ValueError("expected only a matches array")
        scores = {}
        for match in result["matches"]:
            if not isinstance(match, dict) or set(match) != {"id", "score"}:
                raise ValueError("unsupported VLM response field")
            index, score = match["id"], match["score"]
            if (type(index) is not int or index in scores or not 0 <= index < len(masks)
                    or type(score) not in (int, float) or not 0 <= score <= 1):
                raise ValueError("invalid or duplicate VLM match")
            scores[index] = float(score)
        return scores
