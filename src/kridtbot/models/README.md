# Neural network models for the OAK-D S2

`camera_nn.launch.py` runs the weed detector on the camera from
`weeds_yolo11n_640_openvino_2022.1_5shave.blob`: YOLO11n with the 47 OPPD weed classes,
trained on Kaggle at 832 px (`~/results/runs/oppd/weights/best.pt`).

## Making the blob

Convert `best.pt` at https://tools.luxonis.com:

| Setting | Value |
| --- | --- |
| YOLO version | YOLOv11 (detection) |
| Input image shape | `640` |
| Shaves | `5` |
| OpenVINO | default (2022.1) |

Name the `.blob` from the downloaded zip `weeds_yolo11n_640_openvino_2022.1_5shave.blob`, put it in this
folder, and rebuild kridtbot (`colcon build --packages-select kridtbot`).

## Why not 832 px

The model was trained at 832, but the 832 blob crashes on the camera:

```
'softMaxNClasses' 'CMX memory is not enough!'
```

YOLO11's attention block computes a softmax over every position of the smallest feature map
(input / 32 squared: 676 positions at 832, 400 at 640). At 832 it does not fit in the camera chip's
on-chip memory (CMX), and compiling for 8 or 10 shaves instead of 6 did not help either (tested).
A YOLO model runs fine at a smaller input size than it was trained at; small weeds are detected a
little less well. 768 (576 positions) may also fit but has not been tested.

## Changing the model

Put the new blob here, then update three places together:

1. `WEEDS_BLOB_NAME` in `CMakeLists.txt`
2. `input_size` in `config/nn/weeds_yolo11n.json.in` (and labels/classes if they changed)
3. `rgb.i_preview_width` / `i_preview_height` in `config/camera_nn.yaml`
