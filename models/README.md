# Detection model

The trained model is **not committed** to this repository (`*.blob` is in `.gitignore`).

- **Format:** Luxonis depthai `.blob` (YOLO), run on the OAK-D itself.
- **Location in the course container:** `/home/projects/shared_models/fredrick_detection.blob`. This is the default `blob` argument of `bringup.launch.py`.
- **Classes:** `axolotl` (goalie, marks the goal line), `ball`, `cone` (opposing player), `goal`.
- **Optional config:** if `fredrick_detection.json` sits next to the blob, labels and anchors are read from it.
- **Host decoder:** `oakd_detector.py` imports `decode_multihead_yolo()` from `/home/projects/model_test/test_oakd.py` in the container.
- **Download:** fredrick_detection.blob from the [v1.0-final-demo release](../../releases/tag/v1.0-final-demo).

Use a different model with:
```bash
ros2 launch soccer_bot bringup.launch.py blob:=/path/to/model.blob
```

_TODO: add where the training data and training notebook live (e.g. Roboflow project link), if you want to share them._
