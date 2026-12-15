"""X5 YOLO26 Detect。fd 0 是与 webpadd 独享的双向 socket，SDK 可照常打印日志。"""

import json
import socket
import sys
from typing import NamedTuple

import cv2
import numpy as np

SIZE = 640
STRIDES = (8, 16, 32)
LOGIT_THRESHOLD = np.log(0.25 / 0.75)


class Letterbox(NamedTuple):
    width: int
    height: int
    left: int
    top: int
    scale_x: float
    scale_y: float


def load_model(path):
    """不同 YOLO 导出都可能是 .bin，握手前核对 NV12 输入及解码所依赖的六个浮点头。"""
    from hobot_dnn import pyeasy_dnn

    model, = pyeasy_dnn.load(path)
    image, = model.inputs
    props = image.properties
    if props.tensor_type != 'NV12' or tuple(props.shape) != (1, 3, SIZE, SIZE):
        raise ValueError(f'需要 640×640 NV12 输入，实际为 {props.tensor_type} {props.shape}')
    expected = [(1, SIZE // stride, SIZE // stride, channels)
                for stride in STRIDES for channels in (80, 4)]
    actual = [tuple(layer.properties.shape) for layer in model.outputs]
    if actual != expected or any(layer.properties.layout != 'NHWC' or
                                 layer.properties.dtype != 'float32' for layer in model.outputs):
        raise ValueError(f'需要 YOLO26 Detect 三组 NHWC float32 分类头和框头，实际形状为 {actual}')
    return model


def prepare(header, data):
    """在直立画面上做 letterbox，保存取整后的比例，并用 OpenCV 交错色度以减少逐帧开销。"""
    raw = np.frombuffer(data, np.uint8).reshape(header['height'], header['width'], 2)
    image = cv2.cvtColor(raw, cv2.COLOR_YUV2BGR_UYVY)
    turns = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}
    if header['rotate']:
        image = cv2.rotate(image, turns[header['rotate']])
    height, width = image.shape[:2]
    longest = max(width, height)
    fitted_w = max(1, width * SIZE // longest)
    fitted_h = max(1, height * SIZE // longest)
    left, top = (SIZE - fitted_w) // 2, (SIZE - fitted_h) // 2
    if (fitted_w, fitted_h) != (width, height):
        image = cv2.resize(image, (fitted_w, fitted_h))
    padded = cv2.copyMakeBorder(image, top, SIZE - fitted_h - top, left, SIZE - fitted_w - left,
                                cv2.BORDER_CONSTANT, value=(127, 127, 127))
    # OpenCV 的 I420 先存完整 U 再存 V。保留 Y 平面，将色度重排成模型要求的交错 UV。
    packed = cv2.cvtColor(padded, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    chroma = packed[SIZE * SIZE:]
    u, v = chroma.reshape(2, SIZE // 2, SIZE // 2)
    chroma[:] = cv2.merge((u, v)).reshape(-1)
    return packed, Letterbox(width, height, left, top, fitted_w / width, fitted_h / height)


def decode(outputs, fit):
    """one2one 检测头直接给出每个目标的分类 logits 和四边距离，重叠目标可各自保留。"""
    candidates = []
    for stride, logits, distances in zip(STRIDES, outputs[::2], outputs[1::2]):
        peak = logits[0].max(axis=2)
        rows, cols = np.nonzero(np.isfinite(peak) & (peak >= LOGIT_THRESHOLD))
        if not rows.size:
            continue
        classes = logits[0, rows, cols].argmax(axis=1)
        scores = 1.0 / (1.0 + np.exp(-peak[rows, cols]))
        left, top, right, bottom = distances[0, rows, cols].T
        cx, cy = cols + 0.5, rows + 0.5
        boxes = stride * np.column_stack((cx - left, cy - top, cx + right, cy + bottom))
        candidates.append((boxes, scores, classes))
    if not candidates:
        return []

    boxes, scores, classes = (np.concatenate(group) for group in zip(*candidates))
    valid = np.isfinite(boxes).all(axis=1)
    boxes[:, 0::2] = np.clip((boxes[:, 0::2] - fit.left) / fit.scale_x, 0, fit.width)
    boxes[:, 1::2] = np.clip((boxes[:, 1::2] - fit.top) / fit.scale_y, 0, fit.height)
    valid &= (boxes[:, 2] > boxes[:, 0]) & (boxes[:, 3] > boxes[:, 1])
    indices = np.flatnonzero(valid)
    kept = indices[np.argsort(-scores[indices], kind='stable')[:300]]
    return [{'class': int(classes[i]), 'score': float(scores[i]), 'bounds': boxes[i].tolist()}
            for i in kept]


def reply(channel, message):
    """帧头和应答均以换行分隔，及时刷新让 Rust 端可以同步等待本帧结果。"""
    channel.write(json.dumps(message, allow_nan=False, separators=(',', ':')).encode() + b'\n')
    channel.flush()


def serve(path):
    """模型随共享订阅启停，限制 OpenCV 线程数以兼顾图像转换和板上的其他进程。"""
    with socket.socket(fileno=0) as sock, sock.makefile('rwb') as channel:
        try:
            cv2.setNumThreads(2)
            model = load_model(path)
            reply(channel, {'type': 'ready'})
            while line := channel.readline():
                header = json.loads(line)
                data = channel.read(header['bytes'])
                if len(data) != header['bytes']:
                    raise EOFError('UYVY 帧提前结束')
                packed, fit = prepare(header, data)
                outputs = [layer.buffer for layer in model.forward(packed)]
                reply(channel, {'type': 'objects', 'objects': decode(outputs, fit)})
        except Exception as exc:
            reply(channel, {'type': 'error', 'message': str(exc)})
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(serve(sys.argv[1]))
