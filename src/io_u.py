# -*- coding: utf-8 -*-
"""文件 IO：Windows + 中文路径下 OpenCV 的 imread/imwrite 会静默失败，统一在此封装。"""
import json
import os

import cv2
import numpy as np

# 交付版：所有数据写在「最终交付/验收数据」内，整个文件夹可独立拷贝运行
ROOT = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(ROOT, "验收数据")
os.makedirs(DATA_DIR, exist_ok=True)


def imwrite(path, img, ext=None):
    ext = ext or os.path.splitext(path)[1] or ".png"
    ok, buf = cv2.imencode(ext, img)
    if not ok:
        raise RuntimeError(f"图像编码失败: {path}")
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "wb") as fh:
        fh.write(buf.tobytes())
    return path


def imread(path):
    data = np.fromfile(path, dtype=np.uint8)
    img = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"图像解码失败: {path}")
    return img


def save_json(path, obj):
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(obj, fh, ensure_ascii=False, indent=2)
    return path


def load_json(path):
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)


def data_path(name):
    return os.path.join(DATA_DIR, name)
