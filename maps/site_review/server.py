"""Local, file-backed review of the three semantic bay layers."""

import argparse
from collections import OrderedDict
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import mimetypes
import os
from pathlib import Path
import re
import tempfile
from urllib.parse import parse_qs, unquote, urlsplit

import cv2
import numpy as np
import yaml

from maps.site_geometry.grid import OccupancyMap, polygon_iou, quad_metrics
from maps.site_review.planning import (
    LAYOUT_CHECKS_VERSION, align_saved_rear_point, layout_profiles, plan_workpoints,
)
from maps.site_review.vehicles import (
    case_layers, gallery_image, live_scan, vehicle_index, vehicle_observation,
)
from maps.site_vehicle.inputs import bound_bay
from maps.site_vehicle.pipeline import VehiclePipeline
from src.washbot_mapping.washbot_mapping.vehicle_workpoints import (
    load_workpoints, relocate_workpoint, save_workpoints,
)

STATIC = Path(__file__).parent / "web"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_json(path):
    return json.loads(path.read_text())


def json_digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


@contextmanager
def staged_write(path, content):
    f = tempfile.NamedTemporaryFile("wb", dir=path.parent, delete=False)
    temp = Path(f.name)
    try:
        with f:
            f.write(content)
            f.flush()
            os.fsync(f.fileno())
        yield temp
    finally:
        temp.unlink(missing_ok=True)


def atomic_write(path, content):
    with staged_write(path, content) as temp:
        os.replace(temp, path)


def write_yaml(path, value):
    atomic_write(path, yaml.safe_dump(value, allow_unicode=True, sort_keys=False).encode())


class Conflict(ValueError):
    pass


class Review:
    def __init__(self, site, run, state_dir):
        self.root = run.resolve()
        self.path = state_dir / "bays.yaml"
        state_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.site = site
        self.grid = OccupancyMap.load(site / "occupancy/map.yaml")
        self.layout_profiles = layout_profiles(site.name)
        self.workpoint_previews = OrderedDict()
        self.map_hashes = {
            s: digest(site / s) for s in ["occupancy/map.yaml", "occupancy/map.pgm", "SHA256SUMS"]
        }
        self.sources = {}

        def load_layer(key, relative, fallback=None):
            path = self.root / relative
            if fallback is not None and not path.exists():
                return fallback
            content = path.read_bytes()
            checksum = hashlib.sha256(content).hexdigest()
            snapshot = Path("review-sources") / f"{key}-{checksum}.json"
            (self.root / snapshot.parent).mkdir(mode=0o700, exist_ok=True)
            if not (self.root / snapshot).exists():
                atomic_write(self.root / snapshot, content)
            self.sources[key] = dict(path=str(snapshot), generated_path=relative, sha256=checksum)
            return json.loads(content)

        self.geom = load_layer("geometry", "geometry/candidates.json")
        self.sim = read_json(run / "sim/analysis.json")
        self.vision = load_layer("vision", "vision/manifest.json", {})
        self.ai = load_layer("ai", "ai/result.json", {"status": "NOT TESTED", "bays": []})
        expected = {
            "pgm": self.map_hashes["occupancy/map.pgm"],
            "yaml": self.map_hashes["occupancy/map.yaml"],
        }
        for obj in [self.geom, self.sim, self.vision, self.ai]:
            if obj.get("map_id", site.name) != site.name or obj.get("frame_id", "map") != "map":
                raise ValueError("Layer belongs to a different map version or frame")
            if obj.get("map_sha256", expected) != expected:
                raise ValueError("Layer checksums differ from the review map")
        if self.ai.get("response_file"):
            self.sources["ai_response"] = {
                "path": "ai/" + self.ai["response_file"],
                "sha256": digest(run / "ai" / self.ai["response_file"]),
                "image_id": self.ai.get("image_id"),
            }
        self.layers = dict(
            occupancy="sim/layers/occupancy.png",
            laser="sim/layers/laser.png",
            rgbd="sim/layers/rgbd.png",
            free="sim/layers/free.png",
            occupied="sim/layers/occupied.png",
            unknown="sim/layers/unknown.png",
        )
        self.evidence_sheet = None
        self.frames = {}
        self.masks = {}
        self.counts = None
        self.sources_image = None
        if self.vision:
            if self.vision["map_pgm_sha256"] != self.map_hashes["occupancy/map.pgm"]:
                raise ValueError("Orthomosaic source PGM differs from review map")
            for key, manifest_key in [
                ("ortho", "orthomosaic"),
                ("quality", "quality_map"),
                ("observed", "valid_mask"),
            ]:
                self.layers[key] = "vision/" + self.vision[manifest_key]
            self.counts = cv2.imread(
                str(run / "vision" / self.vision["count_map"]), cv2.IMREAD_UNCHANGED
            )
            self.sources_image = cv2.imread(
                str(run / "vision" / self.vision["source_map"]), cv2.IMREAD_UNCHANGED
            )
            for frame in self.vision["frames"]:
                self.frames[frame["id"]] = frame
                self.masks[frame["id"]] = (
                    cv2.imread(str(run / "vision" / frame["ground_mask"]), cv2.IMREAD_GRAYSCALE) > 0
                )
        self.assets = set(self.layers.values()) | {
            "vision/" + f["rgb"] for f in self.frames.values()
        }
        self.assets.update(
            f
            for f in ["ai/comparison.png", "geometry/overlay.png", "sim/collision_comparison.png"]
            if (run / f).is_file()
        )
        batch = self.ai.get("request_dir", "")
        if re.fullmatch(r"requests/[0-9a-f]{64}", batch):
            path = f"ai/{batch}/inputs/evidence_sheet.png"
            if (run / path).is_file():
                self.evidence_sheet = path
                self.assets.add(path)
        self.geo_by_id = {b["id"]: b for b in self.geom["bays"]}
        self.ai_by_id = {b["id"]: b for b in self.ai.get("bays", [])}
        self.initial = []
        for b in self.geom["bays"]:
            ai = self.ai_by_id.get(b["id"], {})
            use_ai = ai.get("usable") and ai.get("corners_m")
            self.initial.append(
                dict(
                    id=b["id"],
                    corners_m=ai["corners_m"] if use_ai else b["corners_m"],
                    source="ai" if use_ai else "geometry",
                )
            )
        # Pending generation never overwrites a prior human revision or a newer tab.
        with self.lock() as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if not self.path.exists():
                write_yaml(self.path, self.document(self.initial, "pending", 0, None))
            previous = self.saved()
            if previous["revision"] == 0 and previous["sources"] != self.sources:
                write_yaml(self.path, self.document(self.initial, "pending", 0, None))

    def lock(self):
        return self.path.with_suffix(".lock").open("a")

    def saved(self):
        doc = yaml.safe_load(self.path.read_text())
        if doc["map_id"] != self.site.name or doc["map_checksums"] != self.map_hashes:
            raise Conflict("保存文件来自不同地图版本，请选择匹配的运行目录。")
        return doc

    def document(self, bays, status, revision, stamp):
        ids = set()
        normalized = []
        for b in bays:
            bid = b["id"]
            if (
                not isinstance(bid, str)
                or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", bid)
                or bid in ids
            ):
                raise ValueError("工位 ID 缺失、重复或含不支持字符")
            ids.add(bid)
            corners = np.asarray(b["corners_m"], dtype=float)
            metrics = quad_metrics(corners)
            coverage = self.grid.coverage(corners)
            source = b.get("source", "human")
            if source not in ["geometry", "ai", "human"]:
                raise ValueError("未知工位来源")
            baseline = (self.geo_by_id if source == "geometry" else self.ai_by_id).get(bid, {})
            if source != "human" and (
                not baseline.get("corners_m") or (source == "ai" and not baseline.get("usable"))
            ):
                raise ValueError("工位来源与实际结果不一致")
            edited = source == "human" or not np.allclose(
                corners, baseline["corners_m"], atol=1e-8, rtol=0
            )
            provenance = dict(
                geometry_candidate=bid if bid in self.geo_by_id else None,
                ai_candidate=bid if bid in self.ai_by_id else None,
                editing_source=source,
                human_edited=bool(edited),
                confirmed_at=stamp if status == "confirmed" else None,
            )
            normalized.append(
                dict(
                    id=bid,
                    status=status,
                    corners_m=corners.tolist(),
                    **metrics,
                    coverage=coverage,
                    source=source,
                    provenance=provenance,
                )
            )
        return dict(
            schema_version=1,
            map_id=self.site.name,
            frame_id="map",
            map_checksums=self.map_hashes,
            sources=self.sources,
            revision=revision,
            confirmation_status=status,
            confirmed_at=stamp if status == "confirmed" else None,
            updated_at=stamp,
            bays=normalized,
        )

    def save(self, data):
        status = data["confirmation_status"]
        if status not in ["confirmed", "pending"] or not isinstance(data["bays"], list):
            raise ValueError("无效的保存状态或工位列表")
        with self.lock() as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            previous = self.saved()
            if previous["revision"] != data["revision"] or data["map_checksums"] != self.map_hashes:
                raise Conflict("另一窗口已保存更新或地图发生变化。请重新载入后核对。")
            result = self.document(
                data["bays"],
                status,
                previous["revision"] + 1,
                datetime.now(timezone.utc).isoformat(),
            )
            content = yaml.safe_dump(result, allow_unicode=True, sort_keys=False).encode()
            request = data.get("workpoint_snapshot")
            if request is None:
                atomic_write(self.path, content)
            else:
                if status != "confirmed":
                    raise ValueError("请确认工位后保存作业点")
                path, packet = self.resolve_workpoint_snapshot(request, previous["revision"])
                bay_id = packet["bay_id"]
                bay = next((b for b in result["bays"] if b["id"] == bay_id), None)
                if request["preview"]:
                    boundary = packet["bay_sha256"]
                else:
                    old_bay = next(b for b in previous["bays"] if b["id"] == bay_id)
                    boundary = json_digest(old_bay["corners_m"])
                if bay is None or boundary != json_digest(bay["corners_m"]):
                    raise Conflict("工位边界已变化，请重新预览作业点")
                # Publish the bay revision after its derived workpoints have been written.
                with staged_write(self.path, content) as temp:
                    save_workpoints(path, dict(
                        packet, bay_revision=result["revision"], bay_source="human_confirmed",
                        bay_sha256=hashlib.sha256(content).hexdigest(),
                    ))
                    os.replace(temp, self.path)
                if request["preview"]:
                    self.workpoint_previews.pop(request["snapshot"])
        return result

    def workpoint_path(self, case, bay_id, *, layout=False):
        if not re.fullmatch(r"V[0-9]{2}|live", case):
            raise ValueError("工况编号无效")
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", bay_id):
            raise ValueError("工位编号无效")
        if layout and case not in self.layout_profiles:
            raise ValueError("该工况没有可用于框选规划的车辆尺寸")
        return self.workpoint_dir(layout) / case / f"{bay_id}.json"

    def workpoint_dir(self, layout):
        folder = "planned-workpoints" if layout else "workpoints"
        return self.path.parent / folder

    def resolve_workpoint_snapshot(self, request, revision):
        case, bay_id, snapshot = (request[k] for k in ("case", "bay_id", "snapshot"))
        layout = request.get("layout", False)
        path = self.workpoint_path(case, bay_id, layout=layout)
        if not request["preview"]:
            packet = self.read_saved_workpoints(case, path, layout=layout)
            if packet is None or json_digest(packet) != snapshot:
                raise Conflict("作业点已更新，请重新载入")
            return path, packet
        entry = self.workpoint_previews.get(snapshot)
        if entry is None:
            raise Conflict("作业点预览已失效，请重新预览")
        cached_case, packet = entry
        if (cached_case, packet["bay_id"], packet["bay_revision"], "layout" in packet) != (
            case, bay_id, revision, layout
        ):
            raise Conflict("作业点与当前工位或观测不一致，请重新预览")
        if not layout and case != "live" and (
            packet["observation_id"] != vehicle_observation(self, case)["observation_id"]
        ):
            raise Conflict("车辆观测已更新，请重新预览作业点")
        return path, packet

    def remember_workpoint_preview(self, case, packet, snapshot):
        self.workpoint_previews[snapshot] = (case, packet)
        # Keep unfinished drafts bounded across tabs and explicit recalculations.
        if len(self.workpoint_previews) > 32:
            self.workpoint_previews.popitem(last=False)

    def calculate_workpoints(self, data):
        case, bay_id = data["case"], data["bay_id"]
        layout = data.get("layout", False)
        path = self.workpoint_path(case, bay_id, layout=layout)
        preview = "corners_m" in data
        with self.lock() as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            saved = self.saved()
            if saved["revision"] != data["revision"]:
                raise Conflict("工位边界已更新，请重新载入后计算")
            if preview:
                corners = np.asarray(data["corners_m"], dtype=float).tolist()
                metrics = quad_metrics(corners)
                bay = dict(
                    id=bay_id, polygon=corners, center=metrics["center_m"],
                    yaw=metrics["yaw_rad"], map_id=self.site.name,
                )
                context = dict(
                    map_id=self.site.name,
                    frame_id="map",
                    map_checksums={
                        k: self.map_hashes[k] for k in ("occupancy/map.yaml", "occupancy/map.pgm")
                    },
                    bay_id=bay_id,
                    bay_revision=saved["revision"],
                    bay_source="human_preview",
                    bay_sha256=json_digest(corners),
                )
                binding = (bay, context, None)
            else:
                binding = bound_bay(self.site, self.root, False, bay_id, bays_path=self.path)
            if layout:
                bay, context, _ = binding
                packet = plan_workpoints(self.grid, bay, context, case, self.layout_profiles[case])
            else:
                observation = vehicle_observation(self, case)
                packet = VehiclePipeline(self.site, self.root, bay_binding=binding).process(observation)
            snapshot = json_digest(packet)
            if preview:
                self.remember_workpoint_preview(case, packet, snapshot)
            else:
                save_workpoints(path, packet)
        return dict(packet, snapshot=snapshot)

    def move_workpoint(self, data):
        snapshot = data["snapshot"]
        with self.lock() as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            revision = self.saved()["revision"]
            if revision != data["revision"]:
                raise Conflict("工位边界已更新，请重新载入后移动作业点")
            path, packet = self.resolve_workpoint_snapshot(data, revision)
            if packet.get("layout", {}).get("body_reason"):
                raise ValueError("请先移动工位，让规划车身完全落在已知自由区")
            updated = relocate_workpoint(packet, self.grid, data["point_id"], data["target_m"])
            if updated is packet:
                return dict(packet, snapshot=snapshot)
            new_snapshot = json_digest(updated)
            if data["preview"]:
                self.workpoint_previews.pop(snapshot)
                self.remember_workpoint_preview(data["case"], updated, new_snapshot)
            else:
                save_workpoints(path, updated)
        return dict(updated, snapshot=new_snapshot)

    def read_saved_workpoints(self, case, path, *, layout=False):
        if not path.is_file():
            return None
        packet = read_json(path)
        if packet["bay_sha256"] != digest(self.path):
            return None
        if layout:
            profile = self.layout_profiles[case]
            stored = packet["layout"]
            if (stored.get("checks_version"), stored["case"], stored["profile_sha256"]) != (
                LAYOUT_CHECKS_VERSION, case, profile["sha256"]
            ):
                return None
        elif case != "live" and packet["observation_id"] != vehicle_observation(self, case)["observation_id"]:
            return None
        packet = load_workpoints(path, self.site / "occupancy/map.yaml", self.path, allow_manual_layout=layout)
        return align_saved_rear_point(packet, self.grid) if layout else packet

    def saved_workpoints(self, case, bay_id, *, layout=False):
        path = self.workpoint_path(case, bay_id, layout=layout)
        with self.lock() as lock:
            fcntl.flock(lock, fcntl.LOCK_SH)
            packet = self.read_saved_workpoints(case, path, layout=layout)
        return None if packet is None else dict(packet, snapshot=json_digest(packet))

    def confirmed_vehicle_results(self, case=None):
        """Read confirmed boundaries and their latest workpoints under the same lock."""
        results = {}
        with self.lock() as lock:
            fcntl.flock(lock, fcntl.LOCK_SH)
            saved = self.saved()
            if saved["confirmation_status"] != "confirmed":
                return results
            bays = {bay["id"]: bay for bay in saved["bays"]}
            pattern = case or "V[0-9][0-9]"
            candidates = [
                (path.stat().st_mtime_ns, layout, path)
                for layout in (False, True)
                for path in self.workpoint_dir(layout).glob(f"{pattern}/*.json")
                if path.stem in bays and (not layout or path.parent.name in self.layout_profiles)
            ]
            for _, layout, path in sorted(candidates, reverse=True):
                case_id = path.parent.name
                if case_id in results:
                    continue
                packet = self.read_saved_workpoints(case_id, path, layout=layout)
                if packet is not None and packet["bay_id"] == path.stem:
                    results[case_id] = bays[path.stem], packet
        return results

    def site_info(self):
        return dict(
            map_id=self.site.name,
            frame_id="map",
            origin=self.grid.origin,
            resolution=self.grid.resolution,
            width=self.grid.width,
            height=self.grid.height,
            layers=self.layers,
            trajectory=self.sim["trajectory_xy_m"],
            geometry=self.geom["bays"],
            layout_vehicles={
                case: {k: profile["dimensions"][k] for k in ("length_m", "width_m")}
                for case, profile in self.layout_profiles.items()
            },
            ai=self.ai,
            evidence_sheet=self.evidence_sheet,
            quality=self.vision.get("quality"),
            vision_frames=len(self.frames),
            assets=sorted(a for a in self.assets if not a.startswith("vision/rgb/")),
            saved=self.saved(),
        )

    def frames_for(self, mask):
        scored = sorted(
            ((int(np.count_nonzero(foot & mask)), i) for i, foot in self.masks.items()),
            reverse=True,
        )
        picked = []
        for overlap, idx in scored:
            if not overlap:
                break
            frame = self.frames[idx]
            if any(
                math.dist(frame["camera_xy_m"], f["camera_xy_m"]) < 0.36
                and abs(math.remainder(frame["yaw_rad"] - f["yaw_rad"], 2 * math.pi)) < 0.35
                for f in picked
            ):
                continue
            picked.append(
                dict(
                    id=idx,
                    rgb="vision/" + frame["rgb"],
                    xy_m=frame["xy_m"],
                    stamp=frame["stamp"],
                    camera_xy_m=frame["camera_xy_m"],
                    yaw_rad=frame["yaw_rad"],
                    overlap_m2=overlap * self.grid.resolution**2,
                )
            )
            if len(picked) >= 6:
                break
        return picked

    def inspect(self, data):
        if "point_m" in data:
            uv = np.rint(self.grid.map_to_pixel([data["point_m"]])[0]).astype(int)
            mask = np.zeros(self.grid.data.shape, np.uint8)
            cv2.circle(mask, tuple(uv), 2, 1, -1)
            return dict(frames=self.frames_for(mask.astype(bool)))
        corners = np.array(data["corners_m"], dtype=float)
        metrics = quad_metrics(corners)
        coverage = self.grid.coverage(corners)
        ret = dict(**metrics, coverage=coverage, changes={})
        for name, group in [("geometry", self.geo_by_id), ("ai", self.ai_by_id)]:
            ref = group.get(data["id"], {})
            if ref.get("corners_m") and (name != "ai" or ref.get("usable")):
                prior = quad_metrics(ref["corners_m"])
                ret["changes"][name] = dict(
                    center_m=math.dist(prior["center_m"], metrics["center_m"]),
                    iou=polygon_iou(corners, ref["corners_m"]),
                    angle_deg=math.degrees(
                        math.remainder(metrics["yaw_rad"] - prior["yaw_rad"], math.pi)
                    ),
                )
        if data.get("evidence", True):
            p = self.grid.map_to_pixel(corners) + 0.5
            mask = np.zeros_like(self.grid.data, np.uint8)
            cv2.fillPoly(mask, [np.rint((p - 0.5) * 256).astype(np.int32)], 1, shift=8)
            frames = self.frames_for(mask.astype(bool))
            evidence = self.ai_by_id.get(data["id"], {}).get("localized_evidence", [])
            ids = list(
                dict.fromkeys(
                    int(e["source_id"][6:])
                    for e in evidence
                    if re.fullmatch(r"frame_\d+", e.get("source_id", ""))
                )
            )
            linked = [
                dict(
                    id=i,
                    rgb="vision/" + self.frames[i]["rgb"],
                    xy_m=self.frames[i]["xy_m"],
                    stamp=self.frames[i]["stamp"],
                    model_used=True,
                )
                for i in ids
                if i in self.frames
            ]
            ret["frames"] = (linked + [f for f in frames if f["id"] not in ids])[:6]
            if self.counts is not None:
                h, w = self.counts.shape
                scale = np.array([w / self.grid.width, h / self.grid.height])
                high = np.zeros((h, w), np.uint8)
                cv2.fillPoly(high, [np.rint((p * scale - 0.5) * 256).astype(np.int32)], 1, shift=8)
                counts = self.counts[high.astype(bool)]
                # Include any area outside the ortho image in the denominator.
                total = max(len(counts), metrics["area_m2"] / (self.vision["resolution_m"] ** 2))
                ret["observation"] = dict(
                    coverage_ratio=float(np.count_nonzero(counts) / total),
                    median_count_observed=float(np.median(counts[counts > 0]))
                    if np.any(counts)
                    else 0.0,
                )
        return ret


class Handler(BaseHTTPRequestHandler):
    def respond(self, code, data, kind="application/json; charset=utf-8"):
        if not isinstance(data, bytes):
            data = json.dumps(data, allow_nan=False, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store" if "json" in kind else "no-cache")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass  # Tab navigated while the local asset was being served.

    def do_GET(self):
        url = urlsplit(self.path)
        path = unquote(url.path)
        review = self.server.review
        if path == "/api/site":
            self.respond(200, review.site_info())
            return
        if path.startswith("/api/bay-workpoints/"):
            try:
                case, bay_id = path.removeprefix("/api/bay-workpoints/").split("/")
                layout = parse_qs(url.query).get("layout") == ["1"]
                self.respond(200, review.saved_workpoints(case, bay_id, layout=layout))
            except (ValueError, KeyError) as exc:
                self.respond(409, {"error": str(exc)})
            return
        if path.startswith(("/api/vehicle", "/vehicle-gallery/")):
            try:
                if path == "/api/vehicles":
                    self.respond(200, vehicle_index(review))
                elif path == "/api/vehicle-scan":
                    self.respond(200, live_scan(review))
                elif path.startswith("/api/vehicles/"):
                    self.respond(200, case_layers(review, path.split("/")[-1]))
                elif path.startswith("/vehicle-gallery/"):
                    file = gallery_image(review, path[len("/vehicle-gallery/"):])
                    self.respond(200, file.read_bytes(), "image/jpeg")
                else:
                    self.respond(404, {"error": "未知接口"})
            except (FileNotFoundError, ValueError, KeyError, StopIteration) as exc:
                self.respond(409, {"error": str(exc) or "工位版本不符"})
            return
        if path in ["/", "/app.js", "/vehicle.js", "/vehicle.css", "/style.css"]:
            file = STATIC / ("index.html" if path == "/" else path[1:])
        elif path.startswith("/assets/") and path[8:] in review.assets:
            file = review.root / path[8:]
        else:
            self.respond(404, {"error": "未找到资源"})
            return
        self.respond(
            200, file.read_bytes(), mimetypes.guess_type(file.name)[0] or "application/octet-stream"
        )

    def do_POST(self):
        try:
            if self.headers.get_content_type() != "application/json":
                raise ValueError("请求需要 JSON")
            origin = self.headers.get("Origin")
            if origin and origin != "http://" + self.headers.get("Host", ""):
                raise ValueError("保存操作需要来自本地编辑页")
            n = int(self.headers.get("Content-Length", 0))
            if not 0 < n <= 512 * 1024:
                raise ValueError("请求长度不正确")
            data = json.loads(self.rfile.read(n))
            if self.path == "/api/inspect":
                result = self.server.review.inspect(data)
            elif self.path == "/api/save":
                result = self.server.review.save(data)
            elif self.path == "/api/bay-workpoints":
                result = self.server.review.calculate_workpoints(data)
            elif self.path == "/api/bay-workpoints/move":
                result = self.server.review.move_workpoint(data)
            else:
                self.respond(404, {"error": "未知接口"})
                return
            self.respond(200, result)
        except Conflict as exc:
            self.respond(409, {"error": str(exc)})
        except (ValueError, KeyError, IndexError, TypeError) as exc:
            self.respond(400, {"error": str(exc)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site", required=True, type=Path)
    parser.add_argument("--run", required=True, type=Path)
    parser.add_argument(
        "--state-dir", type=Path, help="Independent state directory for acceptance fixtures"
    )
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.review = Review(args.site, args.run, args.state_dir or args.run / "review")
    print(
        f"WashBot 工位确认 http://127.0.0.1:{server.server_port}/   {server.review.path}",
        flush=True,
    )
    server.serve_forever()


if __name__ == "__main__":
    main()
