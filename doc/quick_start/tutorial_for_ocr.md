# Text recognition (OCR) pipelines

The `TextRecognition` inference finds and reads the lines of text in an image with the [PaddleOCR](https://github.com/PaddlePaddle/PaddleOCR) PP-OCRv6 models, which read English, German and 48 more languages. It works in two steps:

1. **Text detection:** a DB model finds the text lines, including rotated ones, and returns the four corners of each line.
2. **Text recognition:** a CTC model reads each line and returns its text and a confidence.

|Sample|Launch file|Input|Result|
|---|---|---|---|
|Full-frame OCR|`pipeline_ocr.launch.py`|First USB camera|`/ros2_openvino_toolkit/recognized_texts` ([TextsStamped](../../object_msgs/msg/TextsStamped.msg))|
|OCR in detected objects|`pipeline_ocr_roi.launch.py`|First USB camera; YOLO26 finds the objects, then the text inside each box is read|`/ros2_openvino_toolkit/detected_objects` ([ObjectsInBoxes](../../object_msgs/msg/ObjectsInBoxes.msg)), `/ros2_openvino_toolkit/recognized_texts`|
|OCR service|`image_text_server.launch.py`|Image file of each request, optionally only some regions|`/openvino_toolkit/service` ([RecognizeText](../../object_msgs/srv/RecognizeText.srv))|

The pipelines also publish the annotated frame on `/ros2_openvino_toolkit/image_rviz`.

## 1. Export the models

```bash
ros2 run openvino_node setup_models.sh --sample pipeline_ocr     # or: export_ppocr.sh
```

The core set of `setup_models.sh` (no options) includes PP-OCRv6 small. `export_ppocr.sh` can also be run directly with these options:

|Option|Values|Default|
|---|---|---|
|`--tier`|`tiny`, `small`, `medium` (larger tiers are more accurate and slower)|`small`|
|`--precision`|`FP32`, `FP16`|`FP16`|

The script downloads the ONNX models from fixed revisions of the PaddlePaddle Hugging Face repositories and converts them to OpenVINO IR in a Python virtual environment with the `openvino` package, in `~/.local/share/openvino_toolkit/venv/ppocr`. The models are stored in `~/.local/share/openvino_toolkit/models/ppocr/PP-OCRv6_<tier>/<precision>/`:

|File|Content|
|---|---|
|`PP-OCRv6_<tier>_det.xml`, `.bin`|Text detection model|
|`PP-OCRv6_<tier>_rec.xml`, `.bin`|Text recognition model|
|`PP-OCRv6_<tier>_rec.labels`|Characters of the recognition model, one per line|

Set `OPENVINO_TOOLKIT_DIR` to use another location, as for `download_models.sh`. `pipeline_ocr_roi.launch.py` also needs the YOLO26 detection model: `ros2 run openvino_node setup_models.sh --sample pipeline_ocr_roi`.

**License:** the PP-OCRv6 models are provided by PaddlePaddle under Apache-2.0. They are downloaded by the script and are not part of this repository or its Debian packages.

## 2. Run a pipeline

```bash
ros2 launch openvino_node pipeline_ocr.launch.py
ros2 launch openvino_node pipeline_ocr_roi.launch.py device:=GPU
ros2 topic echo /ros2_openvino_toolkit/recognized_texts
```

The launch arguments `device`, `viewer` and `yaml_path` work as described in the [getting started guide](./getting_started_with_ros2_ov2.0.md).

Each message holds the lines of one frame in reading order, from top to bottom and from left to right. Each [Text](../../object_msgs/msg/Text.msg) has these fields:

|Field|Content|
|---|---|
|`text`|Recognized text, UTF-8|
|`confidence`|Recognition confidence, 0 to 1|
|`roi`|Upright box around the line, in pixels of the frame|
|`polygon`|Corners of the possibly rotated line: top-left, top-right, bottom-right, bottom-left|
|`source_roi`|Region the line was searched in: the box of the upstream detection, the requested region or the whole frame|

The annotated image draws the text with the OpenCV Hershey fonts, which show characters outside ASCII as `?`. The topic holds the full UTF-8 text.

With `device:=GPU`, `NPU` or any device other than `CPU`, the models get static input shapes: the detection model reads a 960x960 letterboxed frame and the recognition model lines of 480 pixels width, so longer lines are squeezed. The shapes are printed at start-up.

## 3. Read the text of an image with the service

```bash
ros2 launch openvino_node image_text_server.launch.py
ros2 service call /openvino_toolkit/service object_msgs/srv/RecognizeText \
  "{image_path: /path/to/image.png,
    regions: [{x_offset: 470, y_offset: 280, width: 330, height: 170}]}"
```

Without `regions`, the whole image is read. With regions, e.g. the boxes of a detector, only the text inside them is read. The pipeline of the service is in [image_text_server.yaml](../../sample/param/image_text_server.yaml).

## 4. Use OCR in your own pipeline

```yaml
infers:
  - name: TextRecognition
    model: <OPENVINO_NODE_SHARE>/models/ppocr/PP-OCRv6_small/FP16/PP-OCRv6_small_rec.xml
    detection_model: <OPENVINO_NODE_SHARE>/models/ppocr/PP-OCRv6_small/FP16/PP-OCRv6_small_det.xml
    label: <OPENVINO_NODE_SHARE>/models/ppocr/PP-OCRv6_small/FP16/PP-OCRv6_small_rec.labels
    engine: CPU
    batch: 1
    confidence_threshold: 0.5
```

|Field|Meaning for `TextRecognition`|
|---|---|
|`model`|Text recognition model (CTC)|
|`detection_model`|Text detection model (DB). Without it, each input, i.e. the frame or each upstream box, is read as one text line|
|`label`|Character list exported with the recognition model. A list that does not match the model is rejected at start-up|
|`batch`|Inputs read per frame: 1 for the frame, e.g. 16 behind a detector, one per box|
|`confidence_threshold`|Lines with a lower recognition confidence are not reported|

To read the text inside detected objects, connect a detector to `TextRecognition`, as in [pipeline_ocr_roi.yaml](../../sample/param/pipeline_ocr_roi.yaml). A filter reads the boxes of some classes only:

```yaml
connects:
  - left: StandardCamera
    right: [ObjectDetection]
  - left: ObjectDetection
    right: [{TextRecognition: label == book}, RosTopic, RViz]
  - left: TextRecognition
    right: [RosTopic, RViz]
```

Other PP-OCR recognition models with the same input and output, e.g. of another language, can be used with their own character list. See the [YAML configuration guide](./yaml_configuration_guide.md) for the other fields.

## 5. Test

`make test` includes the `unittest_textRecognition` unit test, which reads the sample image [ocr_label.png](../../data/images/ocr_label.png), and `make test-functional` includes the `pipeline_ocr_ci_test.py` pipeline. Both need PP-OCRv6 small FP16 in the model cache `.models/` of the repository and are skipped without it. Copy the exported models into the cache with:

```bash
mkdir -p .models/models && cp -r ~/.local/share/openvino_toolkit/models/ppocr .models/models/
```
