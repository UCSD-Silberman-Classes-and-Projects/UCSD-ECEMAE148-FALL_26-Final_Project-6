#!/usr/bin/env python3
"""
Team 6 Autonomous Soccer Bot -- OAK-D detector node.

Runs the trained object model ON the OAK-D (the Pi only reads results), and
publishes every frame:

  /soccer/detections      std_msgs/String   JSON list of detections (see below)
  /oakd/rgb/compressed    sensor_msgs/CompressedImage   annotated preview for
                          Foxglove, throttled to IMAGE_PUBLISH_FPS

JSON format of /soccer/detections:
  {"t": <ros time, s>, "w": <frame w px>, "h": <frame h px>,
   "dets": [{"label": "ball", "conf": 0.81,
             "bbox": [xmin, ymin, xmax, ymax],      # normalized 0..1
             "xyz": [X, Y, Z] or null}]}             # metres, OAK-D frame:
                                                     # X right, Y up, Z forward

An EMPTY list is published when nothing passes the thresholds, so the brain can
tell "nothing seen" apart from "camera dead".

Two back-ends (pick with DETECTOR_BACKEND):
  "blob"      depthai spatial YOLO detection network with a .blob (+ optional .json)
              from tools.luxonis.com (or Roboflow's OAK export). Fully local.
  "roboflow"  the `roboflowoak` package (Roboflow hosted weights, needs an
              API key and internet the first time).

Model: /home/projects/shared_models/fredrick_detection.blob (shared across the
container). If a matching fredrick_detection.json (tools.luxonis.com / Roboflow
export config) sits next to it, labels and anchors are read from it. Without it
the FALLBACK_* values below are used (YOLOv8-style, no anchors).

ASSUMPTIONS (confirm, see FIRST_LAUNCH_CHECKLIST.md):
  * Works with depthai 3.x (container: 3.12.2) and 2.x. The 3.x path for a raw
    .blob is the least certain part: watch the "YOLO setup applied" log line.
  * Class order in the blob is the Roboflow alphabetical order:
    axolotl, ball, cone, goal (as in your oakd_ros_unified.py).
  * The course camera node is OFF (car_config.yaml oakd: 0) so this node can
    open the OAK-D. Only one process can hold the camera.
"""

import json
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import CompressedImage

try:
    import cv2
except ImportError:  # image publishing is optional
    cv2 = None

# =============================================================================
# SETTINGS  (everything you are expected to touch lives here)
# =============================================================================

# "host"     (default) same method as your working oakd_ros_unified.py: plain
#            NeuralNetwork on the OAK-D, YOLO decoded on the Pi with
#            decode_multihead_yolo() from /home/projects/model_test/test_oakd.py
# "blob"     on-device YOLO decoder (did not give correct boxes on depthai 3.12)
# "roboflow" roboflowoak package
DETECTOR_BACKEND = os.environ.get("SOCCER_BACKEND", "host")
_HERE = os.path.dirname(os.path.abspath(__file__))
HOST_DECODER_DIR = _HERE if os.path.isfile(os.path.join(_HERE, "test_oakd.py")) else "/home/projects/model_test"

# ---- "blob" backend files ------------------------------------------------------
BLOB_PATH = os.environ.get("SOCCER_BLOB",
                           "/home/projects/shared_models/fredrick_detection.blob")
BLOB_CONFIG_JSON = os.path.splitext(BLOB_PATH)[0] + ".json"   # optional, used if present

# Used only when there is no .json next to the blob:
FALLBACK_LABELS = ["axolotl", "ball", "cone", "goal"]   # model class order (from oakd_ros_unified.py)
FALLBACK_COORDINATES = 4
FALLBACK_ANCHORS = []          # [] + {} = anchor-free YOLO (v6/v8). YOLOv5/v7 need the anchors from the export.
FALLBACK_ANCHOR_MASKS = {}
# depthai 3 only: YOLO decoder flavour. 3.12 accepts: yolov3, yolov3-tiny, yolov5,
# yolov6, yolov6r1, yolov6r2, yolov8, yolov8n, yolov10, yolov11. The Roboflow export
# is YOLOv11. Launch arg subtype:=yolov8 (etc.) overrides without rebuilding.
YOLO_SUBTYPE = os.environ.get("SOCCER_YOLO_SUBTYPE") or "yolov11"
if YOLO_SUBTYPE.lower() in ("none", "off", ""):
    YOLO_SUBTYPE = None

# ---- "roboflow" backend (ASSUMPTION: fill in from your Roboflow project) ------
ROBOFLOW_MODEL = "team6-soccer"     # project id
ROBOFLOW_VERSION = "1"
ROBOFLOW_API_KEY = os.environ.get("ROBOFLOW_API_KEY", "")

# ---- class names exactly as trained --------------------------------------------
CLASS_BALL = "ball"
CLASS_GOAL = "goal"
CLASS_PLAYER = "cone"              # opposing player (cone)
CLASS_GOALIE = "axolotl"           # marks the goal line (direction check)

# ---- camera -------------------------------------------------------------------
# True = spatial detection (stereo depth gives each box a 3-D position).
# False = plain detection, no stereo; the brain then estimates ball distance from
#         box size and LiDAR gives cone/goal distance. Launch arg: stereo:=false
# Default OFF: on depthai 3.12 the spatial path failed on the robot (depth not aligned
# to the detections). stereo:=true tries the aligned version below.
USE_STEREO = os.environ.get("SOCCER_STEREO", "false").lower() in ("1", "true", "yes")
STEREO_OUTPUT_SIZE = (640, 480)    # depth aligned to RGB; width AND height must be multiples of 16
NN_INPUT_SIZE = None               # None = read from the blob itself; or set e.g. (416, 416)
CAMERA_FPS = 20
IMAGE_PUBLISH_FPS = 15             # Foxglove preview rate (spec: 15-30 fps)
IMAGE_JPEG_QUALITY = 60

# ---- AI model confidence ------------------------------------------------------
#<confidence: "nn_global">
# Lowest score the network itself will return. Keep this <= every per-class
# value below, otherwise the per-class values can never take effect.
NN_CONFIDENCE_FLOOR = 0.25
#<confidence: "nn_iou">
NN_IOU_THRESHOLD = 0.50            # overlap allowed before boxes are merged

#<confidence: "per_class">
# A detection is only published if its score >= the value for its class.
CLASS_CONFIDENCE = {
    CLASS_BALL: 0.45,              #<confidence: "ball">   ball was the least stable class (week 10 slides) - raise if ghosts, lower if it flickers
    CLASS_GOAL: 0.50,              #<confidence: "goal">
    CLASS_PLAYER: 0.50,            #<confidence: "cone">
    CLASS_GOALIE: 0.50,            #<confidence: "axolotl">
}

#<confidence: "spatial_roi">
# Fraction of the bbox (centred) used to average depth. Smaller = less background.
SPATIAL_BBOX_SCALE = 0.4
DEPTH_MIN_MM = 150
DEPTH_MAX_MM = 8000

# Debug: launch arg conf:=0.2 sets EVERY threshold to that value, to see what the
# model finds at all. Leave empty for normal runs.
_DEBUG_CONF = os.environ.get("SOCCER_DEBUG_CONF", "")
if _DEBUG_CONF:
    NN_CONFIDENCE_FLOOR = float(_DEBUG_CONF)
    CLASS_CONFIDENCE = {k: float(_DEBUG_CONF) for k in CLASS_CONFIDENCE}

TOPIC_DETECTIONS = "/soccer/detections"
TOPIC_IMAGE = "/oakd/rgb/compressed"   # same topic seen in the week 10 Foxglove screenshot

COLORS = {CLASS_BALL: (0, 0, 255), CLASS_GOAL: (0, 165, 255),
          CLASS_PLAYER: (255, 0, 0), CLASS_GOALIE: (0, 220, 220)}
# =============================================================================


class BlobBackend:
    """Colour cam + stereo depth -> YOLO spatial detection network, on the OAK-D.
    Builds a depthai 3.x pipeline (the container has 3.12) or a 2.x one."""

    def __init__(self, logger):
        import depthai as dai
        self.dai = dai
        self.log = logger
        self.major = int(dai.__version__.split(".")[0])
        if not os.path.isfile(BLOB_PATH):
            raise FileNotFoundError(f"model not found: {BLOB_PATH}")
        if os.path.isfile(BLOB_CONFIG_JSON):
            with open(BLOB_CONFIG_JSON) as f:
                cfg = json.load(f)
            self.meta = cfg["nn_config"]["NN_specific_metadata"]
            self.labels = cfg["mappings"]["labels"]
            logger.info(f"Using model config {BLOB_CONFIG_JSON}")
        else:
            self.meta = {"classes": len(FALLBACK_LABELS), "coordinates": FALLBACK_COORDINATES,
                         "anchors": FALLBACK_ANCHORS, "anchor_masks": FALLBACK_ANCHOR_MASKS}
            self.labels = FALLBACK_LABELS
            logger.warn(f"No {BLOB_CONFIG_JSON}; using FALLBACK_LABELS {FALLBACK_LABELS} "
                        "and no anchors. Check that boxes land on the right objects.")
        size = NN_INPUT_SIZE or self.blob_input_size(dai, BLOB_PATH)
        self.size = tuple(int(v) for v in size)
        logger.info(f"depthai {dai.__version__} | model {BLOB_PATH} | input "
                    f"{self.size[0]}x{self.size[1]} | labels {self.labels}")
        for needed in (CLASS_BALL, CLASS_GOAL, CLASS_PLAYER, CLASS_GOALIE):
            if needed not in self.labels:
                logger.warn(f"Class '{needed}' is NOT in the model labels - fix CLASS_* names")
        logger.info(f"Building depthai {self.major}.x pipeline")
        if self.major >= 3:
            self.build_v3()
        else:
            self.build_v2()

    # ------------------------------------------------------------ shared helpers
    def configure_yolo(self, nn):
        """Set the YOLO decoding values on whichever object owns each setter.
        In depthai 3 some of these live on the network's detection parser."""
        dai = self.dai
        owners = [nn]
        for attr in ("detectionParser", "parser"):
            sub = getattr(nn, attr, None)
            if sub is not None:
                owners.append(sub)
        if hasattr(nn, "getParser"):
            try:
                owners.append(nn.getParser())
            except Exception:
                pass
        calls = [
            ("setNumClasses", int(self.meta["classes"])),
            ("setCoordinateSize", int(self.meta["coordinates"])),
            ("setAnchors", self.meta.get("anchors") or None),          # skipped when anchor-free
            ("setAnchorMasks", self.meta.get("anchor_masks") or None),
            ("setIouThreshold", NN_IOU_THRESHOLD),
            ("setConfidenceThreshold", NN_CONFIDENCE_FLOOR),
        ]
        if self.major >= 3 and hasattr(dai, "DetectionNetworkType"):
            calls.insert(0, ("setNNFamily", dai.DetectionNetworkType.YOLO))
        if self.major >= 3:
            if YOLO_SUBTYPE and not self.meta.get("anchors"):
                calls.append(("setSubtype", YOLO_SUBTYPE))
        applied, missing = [], []
        calls = [(n, a) for n, a in calls if a is not None]
        for name, arg in calls:
            for o in owners:
                fn = getattr(o, name, None)
                if fn is None:
                    continue
                try:
                    fn(arg)
                    applied.append(name)
                    break
                except Exception as e:
                    self.log.warn(f"{name}({arg!r}) failed: {e}")
            else:
                missing.append(name)
        self.log.info(f"YOLO setup applied: {applied}" + (f" | not available: {missing}" if missing else ""))
        for name, arg in () if not USE_STEREO else (("setBoundingBoxScaleFactor", SPATIAL_BBOX_SCALE),
                          ("setDepthLowerThreshold", DEPTH_MIN_MM),
                          ("setDepthUpperThreshold", DEPTH_MAX_MM)):
            try:
                getattr(nn, name)(arg)
            except Exception as e:
                self.log.warn(f"{name} failed: {e}")

    @staticmethod
    def try_call(obj, name, *args):
        fn = getattr(obj, name, None)
        if fn is None:
            return False
        try:
            fn(*args)
            return True
        except Exception:
            return False

    # ------------------------------------------------------------ depthai 3.x
    def build_v3(self, start=True):
        dai = self.dai
        p = dai.Pipeline() if start else dai.Pipeline(createImplicitDevice=False)
        cam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        # STRETCH keeps the full horizontal FOV, so box x maps straight to bearing
        rgb = cam.requestOutput(self.size, dai.ImgFrame.Type.BGR888p,
                                dai.ImgResizeMode.STRETCH, CAMERA_FPS)
        if USE_STEREO:
            left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
            right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
            stereo = p.create(dai.node.StereoDepth)
            left.requestOutput((640, 400), fps=CAMERA_FPS).link(stereo.left)
            right.requestOutput((640, 400), fps=CAMERA_FPS).link(stereo.right)
        if USE_STEREO:
            presets = dai.node.StereoDepth.PresetMode
            for name in ("DEFAULT", "ROBOTICS", "FAST_DENSITY", "DENSITY"):   # all exist in 3.12.2
                if hasattr(presets, name) and self.try_call(stereo, "setDefaultProfilePreset", getattr(presets, name)):
                    break
            self.try_call(stereo, "setLeftRightCheck", True)
            # Align depth to the exact frame the network sees (same socket, same
            # transform), so the spatial calculator can map boxes onto depth.
            if hasattr(stereo, "inputAlignTo"):
                rgb.link(stereo.inputAlignTo)
            else:
                stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
                stereo.setOutputSize(*STEREO_OUTPUT_SIZE)
            nn = p.create(dai.node.SpatialDetectionNetwork)
        else:
            nn = p.create(dai.node.DetectionNetwork)
        self.log.info(f"Spatial depth: {'ON' if USE_STEREO else 'OFF (distance from box size)'}")
        nn.setBlobPath(BLOB_PATH)
        self.configure_yolo(nn)
        self.try_call(nn, "setNumInferenceThreads", 2)   # a little more fps on the Myriad X
        self.try_call(nn.input, "setBlocking", False)
        self.try_call(nn.input, "setMaxSize", 1)
        rgb.link(nn.input)
        if USE_STEREO:
            stereo.depth.link(nn.inputDepth)

        self.q_det = nn.out.createOutputQueue(maxSize=2, blocking=False)
        self.q_rgb = nn.passthrough.createOutputQueue(maxSize=2, blocking=False)
        self.pipeline = p
        self.device = None
        if start:
            p.start()

    # ------------------------------------------------------------ depthai 2.x
    def build_v2(self):
        dai = self.dai
        p = dai.Pipeline()
        cam = p.create(dai.node.ColorCamera)
        cam.setBoardSocket(dai.CameraBoardSocket.CAM_A)
        cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        cam.setPreviewSize(*self.size)
        cam.setPreviewKeepAspectRatio(False)
        cam.setInterleaved(False)
        cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        cam.setFps(CAMERA_FPS)
        left = p.create(dai.node.MonoCamera)
        right = p.create(dai.node.MonoCamera)
        for m, sock in ((left, dai.CameraBoardSocket.CAM_B), (right, dai.CameraBoardSocket.CAM_C)):
            m.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            m.setBoardSocket(sock)
            m.setFps(CAMERA_FPS)
        stereo = p.create(dai.node.StereoDepth)
        presets = dai.node.StereoDepth.PresetMode
        for name in ("HIGH_DENSITY", "DEFAULT", "FAST_DENSITY"):
            if hasattr(presets, name) and self.try_call(stereo, "setDefaultProfilePreset", getattr(presets, name)):
                break
        stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
        stereo.setOutputSize(left.getResolutionWidth(), left.getResolutionHeight())
        left.out.link(stereo.left)
        right.out.link(stereo.right)
        nn = p.create(dai.node.YoloSpatialDetectionNetwork)
        nn.setBlobPath(BLOB_PATH)
        self.configure_yolo(nn)
        nn.input.setBlocking(False)
        nn.input.setQueueSize(1)
        cam.preview.link(nn.input)
        stereo.depth.link(nn.inputDepth)
        xo_rgb = p.create(dai.node.XLinkOut)
        xo_rgb.setStreamName("rgb")
        nn.passthrough.link(xo_rgb.input)
        xo_det = p.create(dai.node.XLinkOut)
        xo_det.setStreamName("det")
        nn.out.link(xo_det.input)
        self.pipeline = None
        self.device = dai.Device(p)
        self.q_rgb = self.device.getOutputQueue("rgb", maxSize=2, blocking=False)
        self.q_det = self.device.getOutputQueue("det", maxSize=2, blocking=False)

    @staticmethod
    def blob_input_size(dai, path):
        """Read the network's input width/height out of the compiled blob."""
        try:
            blob = dai.OpenVINO.Blob(path)
            info = next(iter(blob.networkInputs.values()))
            dims = [d for d in info.dims if d > 4]          # drop batch / channel dims
            if len(dims) >= 2:
                return (dims[0], dims[1])
        except Exception:
            pass
        raise RuntimeError("Could not read the input size from the blob. "
                           "Set NN_INPUT_SIZE in oakd_detector.py (e.g. (640, 640) or (416, 416)).")

    def read(self):
        """Returns (frame_bgr or None, [ (label, conf, bbox, xyz|None) ])."""
        det_msg = self.q_det.tryGet()
        if det_msg is None:
            return None, None
        rgb = self.q_rgb.tryGet()
        frame = rgb.getCvFrame() if rgb is not None else None
        out = []
        for d in det_msg.detections:
            label = self.labels[d.label] if 0 <= d.label < len(self.labels) else str(d.label)
            sc = getattr(d, "spatialCoordinates", None)
            z = sc.z if sc is not None else 0
            xyz = None
            if z > 0:
                xyz = [d.spatialCoordinates.x / 1000.0,      # right
                       d.spatialCoordinates.y / 1000.0,      # (up in 2.x, down in 3.x; unused)
                       z / 1000.0]                           # forward
            out.append((label, float(d.confidence),
                        [d.xmin, d.ymin, d.xmax, d.ymax], xyz))
        return frame, out

    def close(self):
        try:
            if self.pipeline is not None:
                self.pipeline.stop()
            if self.device is not None:
                self.device.close()
        except Exception:
            pass


class HostDecodeBackend:
    """Exactly the approach of /home/projects/model_test/oakd_ros_unified.py, which
    works with this blob on depthai 3.12: plain NeuralNetwork node, frames and
    raw outputs matched by sequence number, YOLO decoded on the Pi."""

    def __init__(self, logger):
        import sys
        import depthai as dai
        self.log = logger
        if HOST_DECODER_DIR not in sys.path:
            sys.path.insert(0, HOST_DECODER_DIR)
        try:
            import test_oakd
        except Exception as e:
            raise RuntimeError(f"cannot import decode_multihead_yolo from {HOST_DECODER_DIR}/test_oakd.py: {e}")
        self.decode = test_oakd.decode_multihead_yolo
        self.size = tuple(NN_INPUT_SIZE or test_oakd.INPUT_SIZE)
        self.labels = list(FALLBACK_LABELS)
        if os.path.isfile(BLOB_CONFIG_JSON):
            with open(BLOB_CONFIG_JSON) as f:
                self.labels = json.load(f)["mappings"]["labels"]
        logger.info(f"host decode | depthai {dai.__version__} | {BLOB_PATH} | input "
                    f"{self.size[0]}x{self.size[1]} | labels {self.labels}")
        p = dai.Pipeline()
        cam = p.create(dai.node.Camera).build()
        cam_out = cam.requestOutput(self.size, type=dai.ImgFrame.Type.BGR888p)  # same as your script
        nn = p.create(dai.node.NeuralNetwork)
        nn.setBlobPath(BLOB_PATH)
        nn.input.setBlocking(False)
        try:
            nn.setNumInferenceThreads(2)
        except Exception:
            pass
        cam_out.link(nn.input)
        self.q_rgb = nn.passthrough.createOutputQueue(maxSize=4, blocking=False)
        self.q_nn = nn.out.createOutputQueue(maxSize=4, blocking=False)
        self.pipeline = p
        self.frames, self.preds = {}, {}
        p.start()

    def read(self):
        r = self.q_rgb.tryGet()
        n = self.q_nn.tryGet()
        if r is not None:
            self.frames[r.getSequenceNum()] = r
        if n is not None:
            self.preds[n.getSequenceNum()] = n
        matched = sorted(set(self.frames) & set(self.preds))
        if not matched:
            # keep the buffers small if one stream runs ahead
            for buf in (self.frames, self.preds):
                while len(buf) > 8:
                    buf.pop(min(buf))
            return None, None
        seq = matched[-1]
        rgb, inf = self.frames.pop(seq), self.preds.pop(seq)
        for buf in (self.frames, self.preds):          # drop anything older
            for k in [k for k in buf if k < seq]:
                buf.pop(k)
        frame = rgb.getCvFrame()
        W, H = self.size
        out = []
        for box, conf, cls_id in self.decode(inf, len(self.labels), NN_CONFIDENCE_FLOOR,
                                             NN_IOU_THRESHOLD, W, H):
            x, y, bw, bh = box
            x0, y0 = max(0.0, x / W), max(0.0, y / H)
            x1, y1 = min(1.0, (x + bw) / W), min(1.0, (y + bh) / H)
            if x1 <= x0 or y1 <= y0:
                continue
            label = self.labels[cls_id] if 0 <= cls_id < len(self.labels) else f"class_{cls_id}"
            out.append((label, float(conf), [x0, y0, x1, y1], None))
        return frame, out

    def close(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass


class RoboflowBackend:
    """roboflowoak package (the route many 148 teams use for Roboflow models)."""

    def __init__(self, logger):
        from roboflowoak import RoboflowOak
        self.rf = RoboflowOak(model=ROBOFLOW_MODEL, confidence=NN_CONFIDENCE_FLOOR,
                              overlap=NN_IOU_THRESHOLD, version=ROBOFLOW_VERSION,
                              api_key=ROBOFLOW_API_KEY, rgb=True, depth=True,
                              device=None, blocking=True)

    def read(self):
        result, frame, _raw, _depth = self.rf.detect()
        h, w = frame.shape[:2]
        out = []
        for p in result.get("predictions", []):
            j = p.json() if hasattr(p, "json") else p
            cx, cy, bw, bh = j["x"], j["y"], j["width"], j["height"]
            bbox = [(cx - bw / 2) / w, (cy - bh / 2) / h, (cx + bw / 2) / w, (cy + bh / 2) / h]
            depth_mm = j.get("depth") or 0
            xyz = None
            if depth_mm and depth_mm > 0:
                # Only depth is given; X is rebuilt in the brain from the bbox bearing.
                xyz = [None, None, depth_mm / 1000.0]
            out.append((j["class"], float(j["confidence"]), bbox, xyz))
        return frame, out

    def close(self):
        pass


class OakdDetector(Node):
    def __init__(self):
        super().__init__("oakd_detector")
        self.pub_det = self.create_publisher(String, TOPIC_DETECTIONS, 10)
        self.pub_img = self.create_publisher(CompressedImage, TOPIC_IMAGE, qos_profile_sensor_data)
        self.backend = None
        self.last_img_pub = 0.0
        self.frames = 0
        self.t_fps = time.time()
        self.t_last_det = time.time()
        self.t_hint = time.time()
        try:
            if DETECTOR_BACKEND == "host":
                self.backend = HostDecodeBackend(self.get_logger())
            elif DETECTOR_BACKEND == "roboflow":
                self.backend = RoboflowBackend(self.get_logger())
            else:
                self.backend = BlobBackend(self.get_logger())
        except Exception as e:  # make the failure obvious, but keep the node alive
            self.get_logger().error(f"OAK-D backend '{DETECTOR_BACKEND}' failed to start: {e}")
            raise
        self.get_logger().info(f"OAK-D detector running ({DETECTOR_BACKEND}).")
        self.timer = self.create_timer(1.0 / (CAMERA_FPS * 2), self.tick)

    def tick(self):
        frame, dets = self.backend.read()
        if dets is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if dets and time.time() - getattr(self, "t_raw", 0) > 2.0:
            self.t_raw = time.time()
            self.get_logger().info("raw: " + ", ".join(f"{l} {c:.2f}" for l, c, _, _ in dets[:6]))
        kept = []
        for label, conf, bbox, xyz in dets:
            if conf < CLASS_CONFIDENCE.get(label, 1.01):
                continue
            kept.append({"label": label, "conf": round(conf, 3),
                         "bbox": [round(v, 4) for v in bbox],
                         "xyz": None if xyz is None else
                         [None if v is None else round(v, 3) for v in xyz]})
        h, w = frame.shape[:2] if frame is not None else (0, 0)
        self.pub_det.publish(String(data=json.dumps({"t": now, "w": w, "h": h, "dets": kept})))

        if dets:
            self.t_last_det = time.time()
        elif time.time() - self.t_last_det > 10.0 and time.time() - self.t_hint > 10.0:
            self.t_hint = time.time()
            raw = len(dets)
            self.get_logger().warn(
                f"No detections for {time.time() - self.t_last_det:.0f} s (network returned {raw} boxes). "
                "If objects are in view: check the 'YOLO setup applied' line, YOLO_SUBTYPE, "
                "NN_INPUT_SIZE and the confidence values.")

        self.frames += 1
        if time.time() - self.t_fps > 5.0:
            self.get_logger().info(f"detector {self.frames / (time.time() - self.t_fps):.1f} fps")
            self.frames, self.t_fps = 0, time.time()

        if frame is not None and cv2 is not None and \
                time.time() - self.last_img_pub >= 1.0 / IMAGE_PUBLISH_FPS:
            self.last_img_pub = time.time()
            self.publish_image(frame, kept)

    def publish_image(self, frame, kept):
        img = frame.copy()
        h, w = img.shape[:2]
        for d in kept:
            x0, y0, x1, y1 = d["bbox"]
            c = COLORS.get(d["label"], (255, 255, 255))
            cv2.rectangle(img, (int(x0 * w), int(y0 * h)), (int(x1 * w), int(y1 * h)), c, 2)
            z = d["xyz"][2] if d["xyz"] and d["xyz"][2] else None
            txt = f'{d["label"]} {d["conf"]:.2f}' + (f" {z:.2f}m" if z else "")
            cv2.putText(img, txt, (int(x0 * w), max(12, int(y0 * h) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), IMAGE_JPEG_QUALITY])
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "oakd_rgb"
        msg.format = "jpeg"
        msg.data = buf.tobytes()
        self.pub_img.publish(msg)

    def destroy_node(self):
        if self.backend:
            self.backend.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = OakdDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
