# RDK X5 BPU conversion

This directory converts the existing `models/best2.onnx` SegFormer-B2 model for
the RDK X5 `bayes-e` BPU. The original model is never overwritten.

The original preprocessing is preserved in the mapper configuration:

- source image: OpenCV BGR
- model color order: RGB
- training layout: NCHW
- runtime layout: NHWC uint8 RGB
- resize: 640x640, bilinear
- normalization: `(RGB / 255 - mean) / std`
- mean: `0.485 0.456 0.406`
- std: `0.229 0.224 0.225`

The equivalent mapper values are pixel-domain mean
`123.675 116.28 103.53` and scale
`0.0171247538 0.0175070028 0.0174291939`.

## Calibration

On the RDK X5 board:

```bash
cd ~/ros2_ws/src/washbot_sight
~/.venvs/washbot_sight/bin/python tools/bpu_convert/capture_calibration.py \
  tools/bpu_convert/calibration/images --frames 100
~/.venvs/washbot_sight/bin/python tools/bpu_convert/prepare_calibration.py \
  tools/bpu_convert/calibration/images tools/bpu_convert/calibration/rgb20 \
  --limit 20
```

Copy the calibration directory to the x86_64 conversion host. Conversion uses
OpenExplorer X5 v1.2.8 (`hb_mapper` 1.24.3). The default command uses the
official `openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8` image:

```bash
tools/bpu_convert/convert_model.sh
```

If the toolchain was installed from the official OpenExplorer SDK instead of
Docker, point the script at its Python 3.10 environment:

```bash
RDK_X5_TOOLCHAIN_PYTHON=/path/to/toolchain/bin/python \
  tools/bpu_convert/convert_model.sh
```

The mapper uses `compile_mode: bandwidth` (`hbdk-cc --ddr`). The latency mode
requires about 1.49 GB of model DDR for the final decoder subgraph and cannot
be loaded on this 2.5 GiB board while its desktop services are running.

The board-side model is written to
`models/bpu/segformer_b2_640x640_bayese.bin`. Validate it on the X5 with:

```bash
tools/bpu_convert/verify_model.sh
```

This project can carry the matching OpenExplorer v1.2.8 board libraries under
`.runtime/rdk_x5_dnn_1.24.5/lib`. `run.sh` automatically prepends that directory
to `LD_LIBRARY_PATH`; it does not replace the board's system libraries.
