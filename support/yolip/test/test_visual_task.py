import unittest
from unittest.mock import patch

import cv2
import numpy as np

from yolip.scripts.scene import analyze
from yolip.scripts.visual_plan import compile_task, extract
from yolip.scripts.vlm import QwenHead


class VisualTaskTest(unittest.TestCase):
    def setUp(self):
        self.image = np.zeros((200, 300, 3), np.uint8)
        cv2.circle(self.image, (60, 120), 18, (0, 255, 255), -1)
        cv2.circle(self.image, (170, 110), 25, (0, 255, 255), -1)
        cv2.rectangle(self.image, (230, 40), (280, 90), (0, 255, 255), -1)
        cv2.circle(self.image, (240, 140), 15, (0, 0, 255), -1)

    def test_mask_round_trip(self):
        matches = analyze(self.image, color="yellow", shape="circle")
        self.assertEqual(len(matches), 2)
        mask = np.zeros(self.image.shape[:2], np.uint8)
        for item in matches:
            for offset, length in zip(item.runs[::2], item.runs[1::2]):
                mask.flat[offset:offset+length] = 1
        expected = np.zeros_like(mask)
        cv2.circle(expected, (60, 120), 18, 1, -1)
        cv2.circle(expected, (170, 110), 25, 1, -1)
        np.testing.assert_array_equal(mask, expected)
        self.assertFalse(analyze(self.image, color="green"))

    @patch("yolip.scripts.vlm.complete")
    def test_qwen_only_selects_existing_masks(self, complete):
        head = QwenHead("http://localhost", "mock")
        complete.return_value = {"matches": [{"id": 1, "score": 0.85}]}
        matches = analyze(self.image, color="yellow", shape="circle", label="标志", head=head)
        self.assertEqual(len(matches), 1)
        self.assertEqual(matches[0].label, "标志")
        self.assertAlmostEqual(matches[0].confidence, 0.85)
        self.assertEqual(complete.call_args.args[-1].shape, self.image.shape)
        for result in ({"matches": [{"id": 20, "score": 0.9}]},
                       {"matches": [], "action": "land"},
                       {"matches": [{"id": 0, "score": 1}, {"id": 0, "score": 1}]}):
            complete.return_value = result
            with self.assertRaises(ValueError):
                head(self.image, [self.image[:, :, 1] > 0], "标志")

    def test_find_and_hold(self):
        step = compile_task(extract("找到黄色圆形并悬停"))["steps"][0]
        self.assertEqual(step["operation"], "find_and_hold")
        self.assertEqual(step["target"], dict(color="yellow", shape="circle", select="unique"))

    def test_intent_allowlist(self):
        task = compile_task(extract("在画面里最右侧的黄色圆形上方降落"))
        step = task["steps"][0]
        self.assertEqual(step["operation"], "land_on")
        self.assertEqual(step["target"], dict(select="rightmost", color="yellow", shape="circle"))
        self.assertEqual(extract("从黄色物体的右边绕行")["side"], "right")
        self.assertEqual(extract("统计黄色圆形的数量和分布")["operation"], "inspect")
        self.assertEqual(extract("看到「路标」就悬停")["label"], "路标")
        for invalid in ("不要降落到黄色圆形", "对准黄色圆形然后降落", "绕过去"):
            with self.assertRaises(ValueError):
                extract(invalid)
        with self.assertRaises(ValueError):
            compile_task(dict(operation="align", color="yellow", vx=10))
        with self.assertRaises(ValueError):
            compile_task(extract("从黄色物体的右边绕行"))


if __name__ == "__main__":
    unittest.main()
