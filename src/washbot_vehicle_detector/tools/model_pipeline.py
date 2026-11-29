#!/usr/bin/env python3
"""Reproduce actual single-class adaptation, structured pruning and ONNX export.

Training host only. Requires a YOLOv5 v7.0 checkout; no vendor changes needed.
All checkpoints contain the actual nn.Module (including pruned channel shapes).
"""
import argparse
import copy
import hashlib
import json
import math
import os
import random
import sys
import time
from pathlib import Path

os.environ.setdefault("YOLOv5_AUTOINSTALL", "false")

import cv2
import numpy as np
import torch
import torch.nn as nn
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from washbot_vehicle_detector.preprocessing import letterbox_bgr
from washbot_vehicle_detector.postprocessing import decode_heads


class RawHeads(nn.Module):
    """Same YOLOv5 graph through final convolutions; no decode/NMS in ONNX/BPU."""
    def __init__(self, model):
        super().__init__()
        self.network = model

    def forward(self, image):
        x, saved = image, []
        for layer in self.network.model:
            if layer.f != -1:
                x = saved[layer.f] if isinstance(layer.f, int) else [
                    x if j == -1 else saved[j] for j in layer.f]
            if layer is self.network.model[-1]:
                return tuple(layer.m[i](x[i]).permute(0, 2, 3, 1).contiguous()
                             for i in range(layer.nl))
            x = layer(x)
            saved.append(x if layer.i in self.network.save else None)
        raise RuntimeError("Missing detection head")


def load_model(path):
    checkpoint = torch.load(str(path), map_location="cpu", weights_only=False)
    model = checkpoint.get("ema") or checkpoint["model"]
    return model.float().cpu(), checkpoint


def save_model(model, path, **extra):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".writing")
    torch.save({"model": copy.deepcopy(model).float().cpu().eval(), **extra}, str(temporary))
    temporary.replace(path)


def describe(model, size):
    import torch_pruning as tp
    raw = RawHeads(model.eval())
    macs, params = tp.utils.count_ops_and_params(raw, torch.zeros(1, 3, size, size))
    shapes = {name: {"in": m.in_channels, "out": m.out_channels,
                     "kernel": list(m.kernel_size), "groups": m.groups}
              for name, m in model.named_modules() if isinstance(m, nn.Conv2d)}
    return {"parameters": int(params), "macs": int(macs), "flops": int(2 * macs),
            "flops_convention": "2 * Torch-Pruning counted MACs, batch=1; includes counted BN/activation ops",
            "input_size": size, "conv_shapes": shapes,
            "num_classes": model.model[-1].nc}


def adapt(args):
    model, _ = load_model(args.weights)
    before = describe(model, args.size)
    head = model.model[-1]
    old_no = head.no
    with torch.no_grad():
        for i, old in enumerate(head.m):
            new = nn.Conv2d(old.in_channels, head.na * 6, 1)
            old_w = old.weight.view(head.na, old_no, old.in_channels, 1, 1)
            old_b = old.bias.view(head.na, old_no)
            new_w = new.weight.view(head.na, 6, old.in_channels, 1, 1)
            new_b = new.bias.view(head.na, 6)
            new_w[:, :5].copy_(old_w[:, :5])
            new_b[:, :5].copy_(old_b[:, :5])
            # Standard single-class YOLOv5 learns foreground via objectness.
            # Its class loss is disabled for nc=1, so use a constant near-one class score.
            new_w[:, 5].zero_()
            new_b[:, 5].fill_(8.0)
            head.m[i] = new
    head.nc, head.no = 1, 6
    model.nc, model.names = 1, {0: "vehicle"}
    model.yaml["nc"] = 1
    for p in model.parameters():
        p.requires_grad_(True)
    save_model(model, args.output, stage="one_class_initialization")
    info = {"original": before, "single_class": describe(model, args.size),
            "method": "Replace 255-channel heads by 18-channel heads; copy pretrained box/objectness; constant class logits=8. Supervised vehicle-only objectness fine-tuning is mandatory."}
    args.output.with_suffix(".json").write_text(json.dumps(info, indent=2) + "\n")
    print(json.dumps({k: {a: b for a, b in v.items() if a != "conv_shapes"} if isinstance(v, dict) else v for k, v in info.items()}, indent=2))


def prune(args):
    import torch_pruning as tp
    model, _ = load_model(args.weights)
    for p in model.parameters():
        p.requires_grad_(True)
    before = describe(model, args.size)
    if args.importance == "taylor":
        from utils.loss import ComputeLoss
        model.hyp = yaml.safe_load((args.yolov5 / "data/hyps/hyp.scratch-low.yaml").read_text())
        model.hyp["obj"] = 1.0
        loss_fn = ComputeLoss(model)
        samples = VehicleImages(args.data, "train", args.size, augment=False)
        rng = random.Random(args.seed)
        indices = rng.sample(range(len(samples)), min(96, len(samples)))
        loader = torch.utils.data.DataLoader(torch.utils.data.Subset(samples, indices),
            batch_size=args.batch, shuffle=False, num_workers=0, collate_fn=collate)
        model.eval()
        model.model[-1].train()
        model.zero_grad(set_to_none=True)
        for images, targets in loader:
            loss, _ = loss_fn(model(images.float() / 255.0), targets)
            (loss / len(loader)).backward()
        model.eval()
        importance = tp.importance.GroupTaylorImportance(multivariable=False)
    else:
        importance = tp.importance.GroupMagnitudeImportance(p=2)
    if args.strategy == "bottleneck":
        from models.common import Bottleneck
        roots = {m.cv1.conv for m in model.modules() if isinstance(m, Bottleneck)}
        # C -> K -> C bottleneck compression preserves residual, C3/Concat
        # interfaces and the detection head while physically reducing K.
        ignored = [m for m in model.modules() if isinstance(m, nn.Conv2d) and m not in roots]
    else:
        ignored = list(model.model[-1].m)
        # Keep small feature layers and the RGB stem intact. Final head output
        # axes are protected; their input axes still follow dependency pruning.
        ignored += [m for m in model.modules() if isinstance(m, nn.Conv2d) and m.out_channels <= 16]
    raw = RawHeads(model.eval())
    pruner = tp.pruner.MagnitudePruner(
        raw, torch.zeros(1, 3, args.size, args.size),
        importance=importance,
        pruning_ratio=args.ratio, global_pruning=False,
        ignored_layers=ignored, round_to=8,
    )
    groups = []
    for group in pruner.step(interactive=True):
        groups.append(str(group))
        group.prune()
    after = describe(model, args.size)
    info = {"before": before, "after": after, "strategy": args.strategy,
            "importance": args.importance,
            "requested_channel_ratio": args.ratio, "round_to": 8,
            "parameter_reduction": 1 - after["parameters"] / before["parameters"],
            "flops_reduction": 1 - after["flops"] / before["flops"],
            "groups": groups, "history": pruner.pruning_history()}
    save_model(model, args.output, stage="structured_pruned_before_recovery", pruning=info)
    info["checkpoint_bytes"] = args.output.stat().st_size
    args.output.with_suffix(".json").write_text(json.dumps(info, indent=2) + "\n")
    print(json.dumps({k: v for k, v in info.items() if k not in ("before", "after", "groups", "history")}, indent=2), flush=True)


class VehicleImages(torch.utils.data.Dataset):
    def __init__(self, root, split, size, augment=False):
        self.items = []
        self.is_site = []
        self.size, self.augment = size, augment
        for path in sorted((root / "images" / split).glob("*.jpg")):
            image = cv2.imread(str(path))
            padded, geometry = letterbox_bgr(image, size)
            label_path = root / "labels" / split / (path.stem + ".txt")
            labels = []
            for line in label_path.read_text().splitlines():
                cls, xc, yc, bw, bh = map(float, line.split())
                labels.append([cls, (xc * geometry.resized_width + geometry.left) / size,
                               (yc * geometry.resized_height + geometry.top) / size,
                               bw * geometry.resized_width / size, bh * geometry.resized_height / size])
            self.items.append((padded, np.array(labels, np.float32).reshape(-1, 5)))
            self.is_site.append(path.stem.startswith("site_train_"))
        if not self.items:
            raise ValueError("No training images at " + str(root))

    def __len__(self):
        return len(self.items)

    def __getitem__(self, index):
        image, labels = self.items[index]
        image, labels = image.copy(), labels.copy()
        if self.augment:
            if random.random() < 0.5:
                image = image[:, ::-1]
                labels[:, 1] = 1.0 - labels[:, 1]
            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV).astype(np.float32)
            hsv[:, :, 1] = (hsv[:, :, 1] * random.uniform(0.75, 1.25)).clip(0, 255)
            hsv[:, :, 2] = (hsv[:, :, 2] * random.uniform(0.6, 1.3)).clip(0, 255)
            image = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)
        rgb = np.ascontiguousarray(image[:, :, ::-1].transpose(2, 0, 1))
        return torch.from_numpy(rgb), torch.from_numpy(labels)


def collate(batch):
    images, labels = zip(*batch)
    targets = []
    for i, label in enumerate(labels):
        targets.append(torch.cat((torch.full((len(label), 1), float(i)), label), dim=1))
    return torch.stack(images), torch.cat(targets)


def recalibrate(args):
    """Re-estimate BN statistics using training data, without changing weights."""
    model, checkpoint = load_model(args.weights)
    dataset = VehicleImages(args.data, "train", args.size, augment=False)
    loader = torch.utils.data.DataLoader(dataset, batch_size=args.batch, shuffle=False,
                                         num_workers=0, collate_fn=collate)
    momenta = {}
    for name, layer in model.named_modules():
        if isinstance(layer, nn.BatchNorm2d):
            momenta[name] = layer.momentum
            layer.reset_running_stats()
            layer.momentum = None
    model.train()
    with torch.no_grad():
        for images, _ in loader:
            model(images.float() / 255.0)
    for name, layer in model.named_modules():
        if name in momenta:
            layer.momentum = momenta[name]
    model.eval()
    result = validate(model, args.data, args.size)
    save_model(model, args.output, stage="training_only_bn_recalibration",
               pruning=checkpoint.get("pruning"), validation=result)
    args.output.with_suffix(".validation.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result["metrics"], indent=2), flush=True)


@torch.inference_mode()
def validate(model, root, size, threshold=0.35, split="val"):
    from evaluation import evaluate_records
    model.eval()
    raw = RawHeads(model)
    nc = model.model[-1].nc
    anchors = (model.model[-1].anchors * model.model[-1].stride[:, None, None]).numpy().tolist()
    records = []
    for path in sorted((root / "images" / split).glob("*.jpg")):
        image = cv2.imread(str(path))
        padded, geometry = letterbox_bgr(image, size)
        tensor = torch.from_numpy(np.ascontiguousarray(padded[:, :, ::-1].transpose(2, 0, 1))).float().unsqueeze(0) / 255.0
        start = time.perf_counter()
        heads = [t.numpy() for t in raw(tensor)]
        inference_ms = (time.perf_counter() - start) * 1000
        result = decode_heads(heads, size, geometry, threshold, 0.45,
                              anchors=anchors, num_classes=nc,
                              vehicle_classes=(0,) if nc == 1 else (2, 5, 7))
        labels = []
        height, width = image.shape[:2]
        for line in (root / "labels" / split / (path.stem + ".txt")).read_text().splitlines():
            _, x, y, w, h = map(float, line.split())
            labels.append([(x-w/2)*width, (y-h/2)*height, (x+w/2)*width, (y+h/2)*height])
        records.append({"image": path.name, "ground_truth": labels, "result": result,
                        "inference_ms": inference_ms})
    return {"metrics": evaluate_records(records), "records": records}


def train(args):
    from utils.loss import ComputeLoss
    from utils.torch_utils import ModelEMA
    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)
    cv2.setNumThreads(1)
    model, checkpoint = load_model(args.weights)
    for p in model.parameters():
        p.requires_grad_(True)
    hyp = yaml.safe_load((args.yolov5 / "data/hyps/hyp.scratch-low.yaml").read_text())
    hyp["obj"] = 1.0
    model.hyp, model.nc = hyp, 1
    loss_fn = ComputeLoss(model)
    teacher = None
    if args.teacher:
        teacher_model, _ = load_model(args.teacher)
        if teacher_model.model[-1].nc != 1:
            raise ValueError("Distillation teacher must be the one-class baseline")
        teacher = RawHeads(teacher_model.eval()).eval()
        for p in teacher.parameters():
            p.requires_grad_(False)
    dataset = VehicleImages(args.data, "train", args.size, augment=True)
    sampler = None
    if args.site_weight != 1.0:
        weights = [args.site_weight if flag else 1.0 for flag in dataset.is_site]
        sampler = torch.utils.data.WeightedRandomSampler(weights, num_samples=len(dataset), replacement=True,
            generator=torch.Generator().manual_seed(args.seed+1))
    loader = torch.utils.data.DataLoader(dataset, batch_size=args.batch, shuffle=sampler is None,
                                         sampler=sampler, num_workers=0, collate_fn=collate)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=0.0005)
    ema = ModelEMA(model)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    start = time.perf_counter()
    history, best = [], -1
    for epoch in range(args.epochs):
        model.train()
        lr = args.lr * (0.1 + 0.9 * (1 + math.cos(math.pi * epoch / args.epochs)) / 2)
        for group in optimizer.param_groups:
            group["lr"] = lr
        running = np.zeros(3)
        running_kd = 0.0
        epoch_start = time.perf_counter()
        for images, targets in loader:
            optimizer.zero_grad(set_to_none=True)
            inputs = images.float() / 255.0
            predictions = model(inputs)
            loss, parts = loss_fn(predictions, targets)
            if teacher is not None:
                with torch.no_grad():
                    teacher_heads = teacher(inputs)
                kd = torch.zeros(1)
                for student, teacher_head in zip(predictions, teacher_heads):
                    batch, height, width, channels = teacher_head.shape
                    target = teacher_head.reshape(batch, height, width, 3, 6).permute(0, 3, 1, 2, 4)
                    probability = target[..., 4].sigmoid()
                    weight = 0.05 + 0.95 * (probability > 0.05).float()
                    obj = nn.functional.binary_cross_entropy_with_logits(student[..., 4], probability, reduction="none")
                    obj = (obj * weight).sum() / weight.sum().clamp(min=1)
                    mask = (probability > 0.15).float() * probability
                    regression = nn.functional.smooth_l1_loss(student[..., :4].sigmoid(), target[..., :4].sigmoid(), reduction="none").mean(-1)
                    regression = (regression * mask).sum() / mask.sum().clamp(min=1)
                    kd += obj + 5.0 * regression
                kd = kd / len(predictions)
                loss = loss + args.distill_weight * kd * len(images)
                running_kd += float(kd.detach())
            if not torch.isfinite(loss):
                raise RuntimeError("Training produced nonfinite loss")
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 10.0)
            optimizer.step()
            ema.update(model)
            running += parts.numpy()
        validation = validate(ema.ema, args.data, args.size)
        metrics = validation["metrics"]
        row = {"epoch": epoch + 1, "lr": lr, "loss": (running / len(loader)).tolist(),
               "distillation_loss": running_kd / len(loader),
               "seconds": time.perf_counter() - epoch_start, "metrics": metrics}
        history.append(row)
        print(json.dumps(row), flush=True)
        fitness = metrics["box_f1_iou50"]
        if fitness > best:
            best = fitness
            save_model(ema.ema, args.output, stage="fine_tuned", epoch=epoch+1,
                       source=str(args.weights), validation=validation,
                       pruning=checkpoint.get("pruning"))
        # Checkpoint for continuation after interruptions, optimizer kept separately.
        save_model(ema.ema, args.output.with_name(args.output.stem + "_last.pt"),
                   epoch=epoch+1, pruning=checkpoint.get("pruning"))
        args.output.with_suffix(".training.json").write_text(json.dumps({
            "seed": args.seed, "epochs_requested": args.epochs, "input_size": args.size,
            "optimizer": "AdamW", "lr": args.lr, "weight_decay": 0.0005,
            "batch_size": args.batch, "augmentation": "horizontal flip, saturation and brightness jitter",
            "site_derivative_sampling_weight": args.site_weight,
            "teacher": str(args.teacher) if args.teacher else None,
            "distill_weight": args.distill_weight if teacher else None,
            "train_images": len(dataset), "validation_split": "val (not test)",
            "elapsed_seconds": time.perf_counter() - start, "history": history}, indent=2) + "\n")
    print("BEST " + str(args.output), flush=True)


def export(args):
    import onnx
    import onnxruntime as ort
    model, _ = load_model(args.weights)
    raw = RawHeads(model.eval())
    dummy = torch.rand(1, 3, args.size, args.size)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with torch.no_grad():
        expected = [v.numpy() for v in raw(dummy)]
        torch.onnx.export(raw, dummy, str(args.output), opset_version=11,
                          input_names=["images"], output_names=["small", "medium", "large"],
                          do_constant_folding=True)
    onnx.checker.check_model(onnx.load(str(args.output)))
    options = ort.SessionOptions()
    options.intra_op_num_threads = args.threads
    session = ort.InferenceSession(str(args.output), options, providers=["CPUExecutionProvider"])
    actual = session.run(None, {"images": dummy.numpy()})
    errors = [float(np.max(np.abs(a - b))) for a, b in zip(expected, actual)]
    for a, b in zip(expected, actual):
        np.testing.assert_allclose(a, b, atol=0.0003, rtol=0.0001)
    info = describe(model, args.size)
    head = model.model[-1]
    info.update({"onnx_sha256": hashlib.sha256(args.output.read_bytes()).hexdigest(),
                 "onnx_bytes": args.output.stat().st_size,
                 "onnx_outputs": [list(v.shape) for v in actual], "onnx_opset": 11,
                 "onnx_vs_torch_max_absolute_errors": errors,
                 "anchors": (head.anchors * head.stride[:, None, None]).tolist(),
                 "strides": [int(v) for v in head.stride.tolist()]})
    args.output.with_suffix(".json").write_text(json.dumps(info, indent=2) + "\n")
    print(json.dumps({k: v for k, v in info.items() if k != "conv_shapes"}, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("adapt", "prune", "train", "recalibrate", "export", "evaluate", "describe"))
    parser.add_argument("--yolov5", type=Path, required=True)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--data", type=Path)
    parser.add_argument("--split", default="val")
    parser.add_argument("--size", type=int, default=320)
    parser.add_argument("--ratio", type=float, default=0.125)
    parser.add_argument("--strategy", choices=("dependency", "bottleneck"), default="dependency")
    parser.add_argument("--importance", choices=("magnitude", "taylor"), default="magnitude")
    parser.add_argument("--epochs", type=int, default=12)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--lr", type=float, default=0.0002)
    parser.add_argument("--threads", type=int, default=6)
    parser.add_argument("--seed", type=int, default=20261030)
    parser.add_argument("--threshold", type=float, default=0.35)
    parser.add_argument("--teacher", type=Path)
    parser.add_argument("--distill-weight", type=float, default=0.5)
    parser.add_argument("--site-weight", type=float, default=1.0)
    args = parser.parse_args()
    args.yolov5 = args.yolov5.resolve()
    sys.path.insert(0, str(args.yolov5))
    os.environ.setdefault("YOLOV5_CONFIG_DIR", str(args.output.parent.resolve() / "yolo_config"))
    torch.set_num_threads(args.threads)
    cv2.setNumThreads(1)
    if args.command in ("adapt", "prune", "train", "recalibrate", "export"):
        globals()[args.command](args)
    elif args.command == "evaluate":
        model, _ = load_model(args.weights)
        result = validate(model, args.data, args.size, args.threshold, args.split)
        result.update({"platform": "x86 CPU PyTorch", "input_size": args.size,
                       "threshold": args.threshold, "split": args.split,
                       "model": str(args.weights)})
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result["metrics"], indent=2), flush=True)
    else:
        model, _ = load_model(args.weights)
        info = describe(model, args.size)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(info, indent=2) + "\n")
        print(json.dumps({k: v for k, v in info.items() if k != "conv_shapes"}, indent=2))


if __name__ == "__main__":
    main()
