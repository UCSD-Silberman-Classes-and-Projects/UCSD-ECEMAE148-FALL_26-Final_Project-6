import asyncio
import base64
import json
import time
import cv2
import numpy as np
import depthai as dai
from foxglove_websocket import run_cancellable
from foxglove_websocket.server import FoxgloveServer, FoxgloveServerListener
from foxglove_websocket.types import ChannelId

BLOB_PATH = "/home/projects/shared_models/fredrick_detection.blob"
INPUT_SIZE = (640, 640)
LABELS = ["axolotl", "ball", "cone"]

CLASS_COLORS = {
    "axolotl": (0, 255, 255),  # Yellow
    "cone": (255, 255, 0),     # Cyan
    "ball": (255, 0, 255),     # Magenta
}

CONF_THRESHOLD = 0.40
IOU_THRESHOLD = 0.45

COMPRESSED_IMAGE_SCHEMA = json.dumps({
    "type": "object",
    "properties": {
        "timestamp": {
            "type": "object",
            "properties": {
                "sec": {"type": "integer"},
                "nsec": {"type": "integer"},
            },
        },
        "frame_id": {"type": "string"},
        "data": {"type": "string", "contentEncoding": "base64"},
        "format": {"type": "string"},
    },
})

def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -20, 20)))

def decode_multihead_yolo(in_nn, num_classes, conf_thresh, iou_thresh, img_w, img_h):
    boxes, confidences, class_ids = [], [], []
    layer_names = sorted(in_nn.getAllLayerNames())

    for name in layer_names:
        feat = np.squeeze(in_nn.getTensor(name, dequantize=True))
        if feat.ndim != 3:
            continue

        c, grid_h, grid_w = feat.shape
        stride_x = img_w / grid_w
        stride_y = img_h / grid_h

        feat = np.transpose(feat, (1, 2, 0))
        box_preds = feat[..., :4]
        cls_raw = feat[..., 4:]

        if cls_raw.max() > 1.0 or cls_raw.min() < 0.0:
            cls_raw = sigmoid(cls_raw)

        if cls_raw.shape[-1] == num_classes + 2:
            obj_conf = cls_raw[..., 0:1]
            cls_scores = obj_conf * cls_raw[..., 1:1 + num_classes]
        elif cls_raw.shape[-1] == num_classes + 1:
            obj_conf = cls_raw[..., 0:1]
            cls_scores = obj_conf * cls_raw[..., 1:]
        else:
            cls_scores = cls_raw[..., :num_classes]

        max_scores = np.max(cls_scores, axis=-1)
        ys, xs = np.where(max_scores >= conf_thresh)

        for y, x in zip(ys, xs):
            score = float(max_scores[y, x])
            cls_id = int(np.argmax(cls_scores[y, x]))
            l, t, r, b = box_preds[y, x]

            cx = (x + 0.5) * stride_x
            cy = (y + 0.5) * stride_y
            x1 = int(cx - l * stride_x)
            y1 = int(cy - t * stride_y)
            x2 = int(cx + r * stride_x)
            y2 = int(cy + b * stride_y)

            boxes.append([x1, y1, max(1, x2 - x1), max(1, y2 - y1)])
            confidences.append(score)
            class_ids.append(cls_id)

    indices = cv2.dnn.NMSBoxes(boxes, confidences, conf_thresh, iou_thresh)
    return [(boxes[i], confidences[i], class_ids[i]) for i in indices.flatten()] if len(indices) > 0 else []

async def main():
    class Listener(FoxgloveServerListener):
        async def on_subscribe(self, server: FoxgloveServer, channel_id: ChannelId):
            print("Foxglove client connected!")

        async def on_unsubscribe(self, server: FoxgloveServer, channel_id: ChannelId):
            print("Foxglove unsubscribed.")

    async with FoxgloveServer("0.0.0.0", 8765, "OAK-D Lite YOLOv11") as server:
        server.set_listener(Listener())
        chan_id = await server.add_channel({
            "topic": "/oakd/rgb/compressed",
            "encoding": "json",
            "schemaName": "foxglove.CompressedImage",
            "schema": COMPRESSED_IMAGE_SCHEMA,
        })

        with dai.Pipeline() as pipeline:
            cam = pipeline.create(dai.node.Camera).build()
            cam_out = cam.requestOutput(INPUT_SIZE, type=dai.ImgFrame.Type.RGB888p)

            nn = pipeline.create(dai.node.NeuralNetwork)
            nn.setBlobPath(BLOB_PATH)
            nn.input.setBlocking(False)
            cam_out.link(nn.input)

            q_rgb = nn.passthrough.createOutputQueue(maxSize=4, blocking=False)
            q_nn = nn.out.createOutputQueue(maxSize=4, blocking=False)

            pipeline.start()
            print("Server listening on ws://100.114.135.98:8765")
            last_detections = []

            while pipeline.isRunning():
                in_rgb = q_rgb.tryGet()
                in_nn = q_nn.tryGet()

                if in_nn is not None:
                    last_detections = decode_multihead_yolo(
                        in_nn, len(LABELS), CONF_THRESHOLD, IOU_THRESHOLD, INPUT_SIZE[0], INPUT_SIZE[1]
                    )

                if in_rgb is not None:
                    frame = cv2.cvtColor(in_rgb.getCvFrame(), cv2.COLOR_RGB2BGR)
                    h, w, _ = frame.shape

                    for (x, y, bw, bh), conf, cls_id in last_detections:
                        label = LABELS[cls_id] if cls_id < len(LABELS) else f"class_{cls_id}"
                        color = CLASS_COLORS.get(label, (0, 255, 0))
                        text = f"{label} {conf:.2f}"

                        x1, y1 = max(0, x), max(0, y)
                        x2, y2 = min(w - 1, x + bw), min(h - 1, y + bh)
                        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)

                        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                        tag_y1 = max(0, y1 - th - 8)
                        tag_y2 = max(th + 8, y1)
                        cv2.rectangle(frame, (x1, tag_y1), (min(w - 1, x1 + tw + 6), tag_y2), color, -1)

                        cv2.putText(frame, text, (x1 + 3, tag_y2 - 5),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)

                    success, encoded_jpg = cv2.imencode(".jpg", frame)
                    if success:
                        now = time.time()
                        msg = {
                            "timestamp": {"sec": int(now), "nsec": int((now % 1) * 1e9)},
                            "frame_id": "oakd_frame",
                            "data": base64.b64encode(encoded_jpg.tobytes()).decode("ascii"),
                            "format": "jpeg",
                        }
                        await server.send_message(
                            chan_id,
                            time.time_ns(),
                            json.dumps(msg).encode("utf-8"),
                        )
                await asyncio.sleep(0.02)

if __name__ == "__main__":
    run_cancellable(main())
