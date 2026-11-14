#!/usr/bin/env python
# coding=utf-8
"""
红绿灯 / 指示牌检测 —— 独立演示程序

从主控节点 `line_follower_traffic_with_avoid.py` 的 `TrafficDetector` 抽出来，
不依赖 ROS，用来单独验证权重、现场光照和箭头方向判定是否正常。

用法::

    export TRAFFIC_YOLO_ROOT=~/yolov5-v1.0          # 指向你的 yolov5 工程根目录
    python traffic_light_demo.py --weights weights/best_traffic_v5_compat.pt --source test.jpg
    python traffic_light_demo.py --source 0                          # 摄像头实时
    python traffic_light_demo.py --source pics/ --save out/          # 批量跑目录
    python traffic_light_demo.py --source 0 --geom                   # 额外做白箭头几何校验
    python traffic_light_demo.py --source 0 --geom-override          # 几何结果覆盖模型的 left/right

类别映射（与比赛权重一致）：0 left / 1 red / 2 right / 3 straight

双层判定：模型是第一层；第二层是白箭头几何。默认几何只打印（log_only），
比赛最终版就是这个行为；加 --geom-override 恢复「几何覆盖模型」的旧版做法。

注意：本脚本 import 的是 YOLOv5 工程里的工具函数，不复制其源码（GPL-3.0）。
"""

from __future__ import print_function

import argparse
import glob
import os
import sys

import cv2
import numpy as np

TRAFFIC_CLASSES = {0: "left", 1: "red", 2: "right", 3: "straight"}


def letterbox_square(img, size=320, color=114):
    """等比缩放 + 居中填充成正方形，与训练时的预处理保持一致。"""
    shape = img.shape[:2]
    ratio = min(float(size) / shape[0], float(size) / shape[1])
    new_size = (int(round(shape[1] * ratio)), int(round(shape[0] * ratio)))
    resized = cv2.resize(img, new_size, interpolation=cv2.INTER_LINEAR)
    dw = (size - new_size[0]) // 2
    dh = (size - new_size[1]) // 2
    return cv2.copyMakeBorder(
        resized,
        dh, dh + (size - new_size[1]) % 2,
        dw, dw + (size - new_size[0]) % 2,
        cv2.BORDER_CONSTANT,
        value=(color, color, color))


def arrow_geom_label(crop):
    """检测框内的白色箭头方向，返回 (label, score) 或 (None, 0.0)。

    思路：灯面是深色底 + 白色箭头，HSV 取高亮度、低饱和度的像素，
    再看白像素在左右 / 上下三宫格里的分布：
      - 明显偏一侧 → 直接给 left / right
      - 居中 → 用白像素质心的横坐标兜底
    这是纯几何旁证，不训练、不依赖模型，用来交叉验证「灯色对、箭头错」的情况。
    """
    if crop is None or crop.size == 0:
        return None, 0.0
    h, w = crop.shape[:2]
    if h < 12 or w < 12:
        return None, 0.0

    y0, y1 = max(0, int(h * 0.12)), min(h, int(h * 0.88))
    x0, x1 = max(0, int(w * 0.12)), min(w, int(w * 0.88))
    crop = crop[y0:y1, x0:x1]
    h, w = crop.shape[:2]
    if h < 10 or w < 10:
        return None, 0.0

    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, 120), (180, 110, 255))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    ys, xs = np.where(mask > 0)
    if len(xs) < 25:
        return None, 0.0

    left = np.count_nonzero(mask[:, :w // 3])
    right = np.count_nonzero(mask[:, 2 * w // 3:])
    top = np.count_nonzero(mask[:h // 3, :])
    bottom = np.count_nonzero(mask[2 * h // 3:, :])

    lr_score = (right - left) / max(1.0, float(left + right))
    tb_score = (top - bottom) / max(1.0, float(top + bottom))
    if abs(lr_score) > 0.12 and abs(lr_score) > abs(tb_score) * 0.75:
        return ("right" if lr_score > 0 else "left"), abs(lr_score)

    cx = float(xs.mean()) / max(1.0, float(w))
    if cx < 0.44:
        return "left", 0.44 - cx
    if cx > 0.56:
        return "right", cx - 0.56
    return None, 0.0


class TrafficDetector(object):
    def __init__(self, yolo_root, weights, imgsz=320, conf=0.50, flip=True,
                 geom_override=False):
        if yolo_root and yolo_root not in sys.path:
            sys.path.insert(0, yolo_root)

        import torch
        from utils import torch_utils
        from utils.utils import non_max_suppression, scale_coords

        self.torch = torch
        self.nms = non_max_suppression
        self.scale_coords = scale_coords
        self.imgsz = imgsz
        self.conf = conf
        self.flip = flip
        self.geom_override = geom_override
        self.device = torch_utils.select_device("")

        try:
            ckpt = torch.load(weights, map_location=self.device)
        except TypeError:  # torch >= 2.0 的 weights_only 默认值变化
            ckpt = torch.load(weights, map_location=self.device, weights_only=False)
        model = ckpt["model"] if isinstance(ckpt, dict) and "model" in ckpt else ckpt
        self.model = model.float().eval().to(self.device)
        self.model(torch.zeros((1, 3, imgsz, imgsz), device=self.device))  # warmup
        self.names = getattr(self.model, "names", {}) or {}

    def infer(self, frame):
        """返回 [(label, confidence, (x1,y1,x2,y2), geom_label, geom_score), ...]，按置信度降序。"""
        torch = self.torch
        view = cv2.flip(frame, 1) if self.flip else frame

        img = letterbox_square(view, self.imgsz)[:, :, ::-1].transpose(2, 0, 1)
        img = np.ascontiguousarray(img)
        tensor = torch.from_numpy(img).float().to(self.device) / 255.0
        tensor = tensor.unsqueeze(0)

        with torch.no_grad():
            pred = self.model(tensor)[0]
            pred = self.nms(pred, self.conf, 0.45)

        detections = []
        if pred[0] is not None and len(pred[0]):
            det = pred[0].clone()
            det[:, :4] = self.scale_coords(tensor.shape[2:], det[:, :4], view.shape).round()
            for row in det.cpu().numpy():
                x1, y1, x2, y2 = [int(v) for v in row[:4]]
                class_id = int(row[5])
                label = TRAFFIC_CLASSES.get(class_id)
                if label is None:
                    continue
                crop = view[max(0, y1):max(0, y2), max(0, x1):max(0, x2)]
                geom_label, geom_score = arrow_geom_label(crop)
                final_label = label
                if (self.geom_override
                        and label in ("left", "right")
                        and geom_label in ("left", "right")):
                    final_label = geom_label
                detections.append(
                    (final_label, float(row[4]), (x1, y1, x2, y2), geom_label, geom_score))

        detections.sort(key=lambda item: item[1], reverse=True)
        return detections


def iter_frames(source):
    """返回 [(name, frame), ...] 的迭代器；source 可以是图片、目录、或 '0' 表示摄像头。"""
    if source == "0" or source.isdigit():
        cap = cv2.VideoCapture(int(source))
        if not cap.isOpened():
            raise SystemExit("打不开摄像头 %s" % source)
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            yield "camera", frame
        cap.release()
        return

    if os.path.isdir(source):
        files = sorted(glob.glob(os.path.join(source, "*")))
        files = [f for f in files if f.lower().endswith((".jpg", ".jpeg", ".png", ".bmp"))]
        if not files:
            raise SystemExit("目录里没有图片: %s" % source)
    else:
        files = [source]

    for path in files:
        frame = cv2.imread(path)
        if frame is None:
            print("[WARN] 读不到图片: %s" % path)
            continue
        yield path, frame


def draw(frame, detections, show_geom=False):
    for label, confidence, (x1, y1, x2, y2), geom_label, geom_score in detections:
        color = (0, 0, 255) if label == "red" else (0, 255, 0)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        text = "%s %.2f" % (label, confidence)
        if show_geom and geom_label:
            text += " | geom:%s %.2f" % (geom_label, geom_score)
        cv2.putText(frame, text, (x1, max(15, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    return frame


def main():
    parser = argparse.ArgumentParser(description="红绿灯/指示牌检测 demo")
    parser.add_argument("--weights", default=os.environ.get(
        "TRAFFIC_WEIGHTS",
        os.path.join(os.environ.get("TRAFFIC_YOLO_ROOT", "~/yolov5-v1.0"),
                     "weights", "best_traffic_v5_compat.pt")),
        help="红绿灯权重 .pt（默认 $TRAFFIC_WEIGHTS）")
    parser.add_argument("--source", default="0",
                        help="图片 / 目录 / '0' 表示摄像头")
    parser.add_argument("--yolo-root", default=os.environ.get("TRAFFIC_YOLO_ROOT", ""),
                        help="YOLOv5 工程根目录（含 utils/），默认 $TRAFFIC_YOLO_ROOT")
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--conf", type=float, default=0.50)
    parser.add_argument("--no-flip", action="store_true", help="关闭镜像（相机未镜像时用）")
    parser.add_argument("--geom", action="store_true", help="额外打印白箭头几何校验结果")
    parser.add_argument("--geom-override", action="store_true",
                        help="几何结果覆盖模型的 left/right（旧版双层判定行为）")
    parser.add_argument("--save", default="", help="保存标注结果到这个目录")
    parser.add_argument("--no-display", action="store_true", help="不弹窗（服务器/无桌面）")
    args = parser.parse_args()

    weights = os.path.expanduser(args.weights)
    if not os.path.isfile(weights):
        raise SystemExit("找不到权重: %s" % weights)

    detector = TrafficDetector(
        os.path.expanduser(args.yolo_root), weights,
        imgsz=args.imgsz, conf=args.conf, flip=not args.no_flip,
        geom_override=args.geom_override)
    print("[DEMO] weights=%s imgsz=%d conf=%.2f flip=%s geom=%s"
          % (weights, args.imgsz, args.conf, not args.no_flip,
             "override" if args.geom_override else "log_only"))

    if args.save:
        if not os.path.isdir(args.save):
            os.makedirs(args.save)

    for name, frame in iter_frames(args.source):
        detections = detector.infer(frame)
        if detections:
            label, confidence, box, geom_label, geom_score = detections[0]
            line = "[%s] best=%s %.3f" % (name, label, confidence)
            if args.geom:
                line += " | geom=%s %.2f" % (geom_label, geom_score)
            print(line)
        else:
            print("[%s] 无检测" % name)

        out = draw(frame.copy() if args.save else frame, detections, args.geom)
        if args.save:
            out_path = os.path.join(args.save, os.path.basename(name) or "frame.jpg")
            cv2.imwrite(out_path, out)

        if not args.no_display:
            try:
                cv2.imshow("Traffic Demo", out)
                if (cv2.waitKey(1) & 0xFF) == ord("q"):
                    break
            except cv2.error:
                print("[WARN] 无图形界面，已跳过显示（--no-display 可关掉这条提示）")
                args.no_display = True

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()