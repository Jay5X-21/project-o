# Ball detector (YOLO) for the child's greyscale camera

A small YOLO model that finds the ball in the child's downward grey camera, trained on
**synthetic images**: the ball drawn (or cut from photos) and pasted onto grass at exactly
the size the child's camera sees it from each height. No hand labelling.

The vision node uses it with `ball_detection: yolo` (see `child_vision` in
`src/opossum_gcs/config/gcs.yaml`). It plugs into the same place as the classic
`CircleDetector`, so the ball's position, the size check against the drone's height, the
debug image and the coordinator all work unchanged.

## Starter model (already in the repo)

`src/opossum_gcs/config/ball_yolo.onnx` was trained on **synthetic images only** (drawn soccer
ball on procedural grass, 2,400 images, 416 px input, 7 epochs on a CPU). On fresh synthetic
test images it scores:

| Test | Found | False balls | Centre error |
|---|---|---|---|
| 2.0 m height, 227 balls (YOLO) | 98% | 3 | 0.8 px |
| 2.0 m height, same images (old CircleDetector) | 0% | 28 | - |
| 0.8-3.5 m heights, 223 balls | 95% | 9 | 0.9 px |
| Whole vision node, drone tilted, 48 balls + 12 empty | 100% | 0 | 0.5 cm on the ground |

(CircleDetector was written for a one-colour ball; the soccer pattern breaks it.)
These are synthetic numbers: retrain with real grass photos and check on real frames before
trusting it in the park. To try it now: `pip install onnxruntime`, set `ball_detection: yolo`
in `child_vision`, rebuild.

## The ball

Use a **classic black-and-white soccer ball, size 5** (22 cm). In grey, white panels are much
brighter than grass and the black pentagons are a pattern nothing else in a park has. A red,
orange or basketball-orange ball turns about the same grey as grass. (`--ball plain` trains
for a one-colour ball instead, but expect it to be much less reliable.)

## Files

| File | What it does |
|---|---|
| `make_dataset.py` | builds the training set (YOLO format) |
| `sprites.py` | draws the soccer ball, the procedural grass, loads cutouts and grass photos |
| `prepare_cutouts.py` | cuts the real ball out of phone photos |
| `train.py` | trains YOLO11n and exports `ball_yolo.onnx` |
| `check_model.py` | scores a model (and the old CircleDetector) on labelled images, with pictures |
| `save_frames.py` | saves frames from the child camera topic during a flight (needs ROS) |

## Steps

```bash
cd ros_workspace/tools/ball_yolo
pip install -r requirements.txt            # training machine only

# 1. (better) real ingredients, optional but recommended
#    ball_photos/:  10-20 phone photos of the ball, different sides, ball filling 1/3+ of frame
#    grass_photos/: 20+ photos of grass taken pointing straight down from standing height,
#                   sun and shade, short and long grass, a few bare patches
python3 prepare_cutouts.py ball_photos/ cutouts/        # then look at cutouts/_check.jpg

# 2. make the dataset (works with nothing: drawn ball + procedural grass)
python3 make_dataset.py --out ball_data --backgrounds grass_photos/ --cutouts cutouts/

# 3. train (Mac with Apple silicon: uses the GPU automatically; ~30-60 min)
python3 train.py ball_data/data.yaml                    # -> ball_yolo.onnx

# 4. check it
python3 check_model.py ball_yolo.onnx ball_data/images/val
python3 check_model.py ball_yolo.onnx real_frames/       # frames saved from the child camera

# 5. use it
cp ball_yolo.onnx ../../src/opossum_gcs/config/
#    gcs.yaml, child_vision:  ball_detection: yolo
#    rebuild (colcon build) so the model is installed with the package
```

On the ground station the model runs with **onnxruntime** (`pip install onnxruntime`, no
PyTorch). Without it, OpenCV 4.8+ also works; Ubuntu 22.04's OpenCV 4.5.4 can't read
YOLOv8/11 models.

## Settings (gcs.yaml, child_vision)

| Setting | Default | Meaning |
|---|---|---|
| `ball_detection` | `shape` | `yolo` to use the model |
| `ball_model` | `ball_yolo.onnx` | model file, relative to the config folder |
| `ball_confidence` | `0.4` | raise if it sees balls that aren't there, lower if it misses the ball |
| `ball_size_tolerance` | `1.5` | detections more than 1.5x too big or small for the height are ignored |
| `ball_diameter` | `0.22` | metres |

## Making it better with real frames

Synthetic data gets most of the way. What it can't copy exactly is your camera's blur,
noise and compression and your park. After the first flight over grass:

1. Save ~100-300 frames with `python3 save_frames.py --out real_frames/` (ball somewhere in view
   in most, some without).
2. Label them (Roboflow or CVAT, one class `ball`, export YOLO) into `real/images` and
   `real/labels`.
3. Add them to training: copy them into `ball_data/images/train` and
   `ball_data/labels/train` (they're worth many synthetic images), retrain starting from the
   previous model: `python3 train.py ball_data/data.yaml --model runs/detect/ball/weights/best.pt`.
4. Keep ~50 real frames out of training and score with `check_model.py`. That number is the
   one to trust.
