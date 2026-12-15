import unittest

import numpy as np

from x5_yolo26 import Letterbox, SIZE, STRIDES, decode, prepare


class Yolo26Test(unittest.TestCase):
    def test_six_heads_and_upright_bounds(self):
        """构造跨尺度的重叠目标，检查 one2one 头的排序、类别和 letterbox 逆变换。"""
        outputs = []
        for stride in STRIDES:
            side = SIZE // stride
            outputs.extend((np.full((1, side, side, 80), -20, np.float32),
                            np.zeros((1, side, side, 4), np.float32)))
        fit = Letterbox(320, 160, 0, 160, 2, 2)
        self.assertEqual(decode(outputs, fit), [])
        # 三个尺度各给出网络坐标 [80, 192, 144, 256]。
        for index, (stride, category, logit) in enumerate(zip(STRIDES, (0, 0, 5), (4, 2, 1))):
            col, row = 112 // stride, 224 // stride
            cx, cy = col + 0.5, row + 0.5
            outputs[2 * index][0, row, col, category] = logit
            outputs[2 * index + 1][0, row, col] = (cx - 80 / stride, cy - 192 / stride,
                                                   144 / stride - cx, 256 / stride - cy)
        objects = decode(outputs, fit)
        self.assertEqual([obj['class'] for obj in objects], [0, 0, 5])
        for obj in objects:
            self.assertEqual(obj['bounds'], [40, 16, 72, 48])
        self.assertAlmostEqual(objects[0]['score'], 1 / (1 + np.exp(-4)))

    def test_rotation_and_nv12_planes(self):
        """用有色的左右半幅区分 UV 顺序，并由亮度分布区分顺逆时针旋转。"""
        uyvy = bytes([90, 60, 180, 60, 90, 160, 180, 160] * 2)
        for degrees in (0, 90, 180, 270):
            nv12, fit = prepare({'width': 4, 'height': 2, 'rotate': degrees}, uyvy)
            self.assertEqual(nv12.shape, (SIZE * SIZE * 3 // 2,))
            tall = degrees in (90, 270)
            self.assertEqual((fit.width, fit.height), (2, 4) if tall else (4, 2))
            y = nv12[:SIZE * SIZE].reshape(SIZE, SIZE)
            levels = (y[80, 320], y[560, 320]) if tall else (y[320, 80], y[320, 560])
            self.assertEqual(levels[0] < levels[1], degrees in (0, 90))
            uv = nv12[SIZE * SIZE:].reshape(SIZE // 2, SIZE // 2, 2)
            self.assertLess(uv[160, 160, 0], uv[160, 160, 1])
