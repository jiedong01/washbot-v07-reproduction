# Washbot Sight model artifacts

Model binaries are intentionally not stored in the normal Git repository.

**Current default: PIDNet-XL** (640×320). Place files at:

```text
models/pidnet_xl_640x320_opset11.onnx
models/bpu/pidnet_xl_640x320_bayese.bin
```

Placeholder bakeoff weights use **C=19**; production trained weights will be
**merged8 C=8** — update `config.json` labels when swapping.

Historical SegFormer-B2 paths (no longer default):

```text
models/best2.onnx
models/onnx/best2_opset11.onnx
models/bpu/segformer_b2_640x640_bayese.bin
```

Verify local copies with:

```bash
cd src/washbot_sight
sha256sum -c models/SHA256SUMS
```
