"""Generate or replay the private WashBot bay evidence in the shared map frame."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import resource
import tempfile
import time
import uuid

import cv2
import numpy as np

from maps.site_geometry.grid import OccupancyMap
from . import gateway
from .board import annotated_sheet, answer_schema, evidence_prompt, expand_decision
from .inputs import (
    atlas_to_map,
    digest,
    draw_outline,
    encode_png,
    label,
    map_to_atlas,
    prepare,
    read_json,
)
from .proposal import review, validate_json


def serialize(value):
    return (
        json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False) + "\n"
    ).encode()


def atomic_write(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temp:
        tmp_path = Path(temp.name)
        try:
            temp.write(data)
            temp.flush()
            os.fsync(temp.fileno())
        except BaseException:
            tmp_path.unlink()
            raise
    os.replace(tmp_path, path)


def comparison_image(bays, results, atlas, grid, scale):
    geo, evaluated = atlas.copy(), atlas.copy()
    for bay in bays:
        coords = map_to_atlas(grid, scale, bay["corners_m"])
        draw_outline(geo, coords, (51, 194, 254), bay["id"])
        cv2.polylines(evaluated, [np.rint(coords).astype("int32")], True, (104, 116, 139), 1)
    for bay in results:
        points = bay["corners_m"] or bay["proposed_corners_m"]
        if points:
            color = (125, 230, 45) if bay["usable"] else (60, 100, 245)
            draw_outline(evaluated, map_to_atlas(grid, scale, points), color, bay["id"])
        for e in bay["localized_evidence"]:
            for p, ok in zip(e["points_m"], e["observed"]):
                if p is not None:
                    xy = tuple(np.rint(map_to_atlas(grid, scale, p)).astype("int32"))
                    cv2.drawMarker(
                        evaluated,
                        xy,
                        (240, 200, 50) if ok else (60, 110, 240),
                        cv2.MARKER_CROSS,
                        11,
                        2,
                    )
    image = cv2.copyMakeBorder(
        cv2.hconcat([geo, evaluated]), 40, 0, 0, 0, cv2.BORDER_CONSTANT, value=(37, 32, 28)
    )
    label(image, "Geometry (amber)  /  real ground mosaic", (14, 26))
    label(
        image,
        "Model: " + ", ".join(b["status"] for b in results) + "   /  cyan crosses: visual anchors",
        (geo.shape[1] + 14, 26),
    )
    return encode_png(image)


def save_inputs(folder, pictures, sources, geometry_px, image_id):
    folder.mkdir(parents=True, exist_ok=True)
    meta = {
        "image_id": image_id,
        "pixel_convention": "upper left (0,0) center, x right, y down",
        "geometry_px": geometry_px,
        "images": {},
    }
    for name, raw in pictures.items():
        meta["images"][name] = {"sha256": digest(raw)}
    files = {f"{name}.png": data for name, data in pictures.items()}
    for s in sources:
        mask = encode_png(s.mask)
        files[f"{s.name}_mask.png"] = mask
        meta["images"][s.name].update(
            s.info, width_px=s.image.shape[1], height_px=s.image.shape[0], mask_sha256=digest(mask)
        )
    if (folder / "sources.json").is_file():
        if meta != read_json(folder / "sources.json"):
            raise ValueError(
                "Archived pixels and current calibration differ. Use a separate run directory for new calibration."
            )
        for name, data in files.items():
            if digest((folder / name).read_bytes()) != digest(data):
                raise ValueError(f"Archived evidence changed: {name}")
        return
    for name, data in files.items():
        atomic_write(folder / name, data)
    atomic_write(folder / "sources.json", serialize(meta))


def attempts(out):
    history = []
    for path in sorted((out / "requests").glob("*/*/receipt.json")):
        receipt = read_json(path)
        audit = {k: receipt.get(k) for k in ["started_at", "http_status", "elapsed_s", "cost"]}
        reply_path = path.with_name("response.json")
        if reply_path.stat().st_size > 0:
            try:
                body = read_json(reply_path)
                audit.update(
                    usage=body.get("usage"),
                    response_id=body.get("id"),
                    error=body.get("error"),
                    model_status=body.get("status"),
                )
            except ValueError:
                audit["response_parse_error"] = True
        audit["response_file"] = str(reply_path.relative_to(out))
        history.append(audit)
    return sorted(history, key=lambda row: row["started_at"])


def reconcile_receipts(out, gateway_client):
    # New API inserts the consumption log after finishing the response. A
    # cached run can reconcile a receipt which preceded that insert.
    for path in (out / "requests").glob("*/*/receipt.json"):
        receipt = read_json(path)
        if receipt["http_status"] == 200 and receipt["cost"]["quota_units"] is None:
            charge = gateway_client.billing(receipt)
            if charge["quota_units"] is not None:
                receipt["cost"] = charge
                atomic_write(path, serialize(receipt))


def accounting(history):
    generated = [row for row in history if row.get("usage")]
    costs = [row["cost"]["usd"] for row in generated]
    return {
        "responses_post_attempts": len(history),
        "model_generations_with_usage": len(generated),
        "completed_model_responses": sum(
            row.get("model_status") == "completed" for row in generated
        ),
        "input_tokens": sum(row["usage"]["input_tokens"] for row in generated),
        "output_tokens": sum(row["usage"]["output_tokens"] for row in generated),
        "total_tokens": sum(row["usage"]["total_tokens"] for row in generated),
        "gateway_accounted_usd": round(sum(c for c in costs if c is not None), 6),
        "generations_without_matched_charge": sum(c is None for c in costs),
    }


def verify_anchor_pixels(bays, sources, vision):
    """Independent map-to-image reprojection of actual model-selected anchors."""
    by_name = {source.name: source.info for source in sources}
    residuals = []
    for bay in bays:
        for e in bay["localized_evidence"]:
            info = by_name[e["source_id"]]
            for xy, uv, ok in zip(e["points_m"], e["points_px"], e["observed"]):
                if not ok:
                    continue
                if info["type"] == "orthomosaic":
                    expected = np.asarray(vision["map_to_pixel_center"]) @ [*xy, 1.0]
                    pixel = expected[:2] / expected[2]
                else:
                    nx, ny, nz, offset = info["ground_plane"]
                    z = -(nx * xy[0] + ny * xy[1] + offset) / nz
                    optical = np.linalg.solve(info["map_from_optical"], [*xy, z, 1.0])
                    camera = np.asarray(info["K"]) @ optical[:3]
                    pixel = camera[:2] / camera[2] - info["crop_origin_px"]
                residuals.append(float(np.linalg.norm(pixel - [uv["x"], uv["y"]])))
    return {
        "observed_anchors": len(residuals),
        "max_roundtrip_px": max(residuals, default=None),
        "scope": "Numerical reprojection in the archived camera/map calibration, not absolute accuracy",
    }


def run_inference(site, run, config=None, refresh=False, replay=False):
    cv2.setNumThreads(1)
    out = run / "ai"
    out.mkdir(parents=True, exist_ok=True)
    # Serialize concurrent browser/CLI runs and atomically publish the result.
    with (out / ".inference.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        result = {
            "schema_version": 1,
            "map_id": site.name,
            "frame_id": "map",
            "confirmation_status": "pending",
            "status": "BLOCKED",
            "bays": [],
            "model": None,
            "requests_sent_this_run": 0,
            "used_cached_response": False,
        }
        start = time.monotonic()
        previous = None
        old_overlay = None
        try:
            latest = out / "result.json"
            if latest.is_file():
                previous = read_json(latest)
                if previous.get("status") == "PASS":
                    if replay and (out / "comparison.png").exists():
                        old_overlay = digest((out / "comparison.png").read_bytes())
                    prior = (out / previous["response_file"]).with_name("evaluation.json")
                    if not prior.exists():
                        atomic_write(
                            prior,
                            serialize(
                                {
                                    "bays": previous["bays"],
                                    "image_id": previous["image_id"],
                                    "geometry_validation": previous["geometry_validation"],
                                }
                            ),
                        )
            grid = OccupancyMap.load(site / "occupancy/map.yaml")
            geo = read_json(run / "geometry/candidates.json")
            if geo["map_id"] != site.name or geo["frame_id"] != "map":
                raise ValueError("Geometry does not address this site / map frame")
            result["map_sha256"] = geo["map_sha256"]
            bays = geo["bays"]
            if not bays:
                raise ValueError("No geometry candidate available to correct")
            manifest = read_json(run / "vision/manifest.json")
            if (
                manifest["map_id"] != geo["map_id"]
                or manifest["frame_id"] != geo["frame_id"]
                or manifest["map_pgm_sha256"] != geo["map_sha256"]["pgm"]
                or digest((site / "occupancy/map.yaml").read_bytes()) != geo["map_sha256"]["yaml"]
                or digest((site / "occupancy/map.pgm").read_bytes()) != geo["map_sha256"]["pgm"]
            ):
                raise ValueError("Vision, geometry and map refer to different original assets")
            consistency = manifest["quality"]["consistency"]
            scale, sources, guide, geom_px = prepare(run, grid, bays, manifest)
            corners = np.array(
                [[0, 0], [manifest["width_px"] - 1, 0], [0, manifest["height_px"] - 1]]
            )
            homogeneous = (
                np.column_stack((corners, np.ones(3)))
                @ np.array(manifest["map_from_pixel_center"]).T
            )
            if not np.allclose(
                atlas_to_map(grid, scale, corners), homogeneous[:, :2], atol=1.0e-8, rtol=0
            ):
                raise ValueError("Vision pixel affine differs from the archived map registration")
            pictures = {s.name: encode_png(s.image) for s in sources}
            pictures["guide"] = encode_png(guide)
            sheet, features = annotated_sheet(sources, guide, grid, scale, bays)
            pictures["evidence_sheet"] = encode_png(sheet)
            image_id = "ground_sheet_" + digest(pictures["evidence_sheet"])[:16]
            ids = [b["id"] for b in bays]
            schema = answer_schema(image_id, ids, list(features))
            prompt = evidence_prompt(image_id, bays, features, consistency)
            if replay:
                last = read_json(out / "result.json")
                base, model, effort = last["relay"], last["model"], last["reasoning_effort"]
            else:
                base, model, effort, key = gateway.settings(config)
            result.update(
                model=model,
                reasoning_effort=effort,
                relay=base,
                image_id=image_id,
                input_ids=[s.name for s in sources],
                consistency=consistency,
                completed_at=None,
            )
            ordered = [(image_id, pictures["evidence_sheet"])]
            wire = serialize(gateway.payload(model, effort, prompt, ordered, schema))
            batch = out / "requests" / digest(wire)
            batch.mkdir(parents=True, exist_ok=True)
            result["request_sha256"] = digest(wire)
            result["request_dir"] = str(batch.relative_to(out))
            save_inputs(batch / "inputs", pictures, sources, geom_px, image_id)
            atomic_write(batch / "features.json", serialize(features))
            atomic_write(batch / "request.json", wire)
            cached = batch / "completed.json"
            if not replay:
                client = gateway.Gateway(base, key)
                reconcile_receipts(out, client)
            if cached.is_file() and not refresh:
                receipt = read_json(cached)
                receipt = read_json(batch / receipt["directory"] / "receipt.json")
                result["used_cached_response"] = True
            else:
                if replay:
                    raise ValueError("No archived response for the exact current input")
                check, raw = client.request(base + "/models")
                if check["http_status"] != 200:
                    raise ValueError(
                        f"Cannot list models at configured local relay (HTTP {check['http_status']})"
                    )
                if model not in {m["id"] for m in json.loads(raw)["data"]}:
                    raise ValueError("Configured model is unavailable at the existing relay")
                subdir = batch / uuid.uuid4().hex
                subdir.mkdir()
                result["requests_sent_this_run"] = 1
                http, raw = client.request(base + "/responses", wire)
                atomic_write(subdir / "response.json", raw)
                receipt = {"directory": subdir.name, **http, "cost": client.billing(http)}
                if http["http_status"] != 200:
                    try:
                        failure = json.loads(raw)["error"]
                        receipt["error_code"] = failure.get("code")
                        receipt["message"] = failure.get("message")
                    except (ValueError, KeyError, AttributeError, TypeError):
                        receipt["message"] = http.get(
                            "transport_error", "See archived response body"
                        )
                atomic_write(subdir / "receipt.json", serialize(receipt))
                result.update(
                    receipt=receipt, response_file=str((subdir / "response.json").relative_to(out))
                )
                if http["http_status"] != 200:
                    raise ValueError(f"Responses HTTP {http['http_status']}: {receipt['message']}")
            reply_path = batch / receipt["directory"] / "response.json"
            result.update(receipt=receipt, response_file=str(reply_path.relative_to(out)))
            body = read_json(reply_path)
            result["usage"] = body.get("usage")
            result["response_id"] = body.get("id")
            result["status"] = "FAIL"  # Valid inference still needs a matching structured response.
            document = gateway.response_document(body, model, effort)
            validate_json(document, schema)
            atomic_write(reply_path.parent / "model_output.json", serialize(document))
            expanded = expand_decision(document, features)
            atomic_write(reply_path.parent / "registered_observations.json", serialize(expanded))
            evaluated = review(expanded, bays, sources, grid, scale)
            if consistency["status"] != "usable_for_overlay":
                for bay in evaluated:
                    frame_evidence = any(
                        name.startswith("frame_")
                        for name in bay.get("boundary_support_sources", [])
                    )
                    if bay["usable"] and not frame_evidence:
                        bay["validation_errors"].append(
                            "正射拼接偏差需原帧复核；模型未引用可定位的原帧证据"
                        )
                        bay.update(usable=False, corners_m=[])
            validation = "PASS" if any(b["usable"] for b in evaluated) else "NO_BOUNDARY_PROPOSED"
            if any(b["validation_errors"] for b in evaluated):
                validation = "PENDING"
            result.update(
                status="PASS",
                bays=evaluated,
                geometry_validation=validation,
                coordinate_check=verify_anchor_pixels(evaluated, sources, manifest),
                completed_at=gateway.now(),
                comparison_image="comparison.png",
            )
            for bay in evaluated:
                if bay["proposed_corners_m"]:
                    bay["derived_corners_px"] = map_to_atlas(
                        grid, scale, bay["proposed_corners_m"]
                    ).tolist()
                    bay["polygon_image_id"] = manifest["image_id"]
            atomic_write(
                reply_path.parent / "evaluation.json",
                serialize(
                    {
                        "bays": evaluated,
                        "image_id": image_id,
                        "geometry_validation": result["geometry_validation"],
                    }
                ),
            )
            comparison = comparison_image(bays, evaluated, sources[0].image, grid, scale)
            atomic_write(out / "comparison.png", comparison)
            atomic_write(cached, serialize(receipt))
        except (OSError, ValueError, KeyError, TypeError) as exc:
            result["reason"] = str(exc)
        result["attempts"] = attempts(out)
        result["accounting"] = accounting(result["attempts"])
        result["judgment_files"] = sorted(
            str(p.relative_to(out)) for p in (out / "requests").glob("*/*/evaluation.json")
        )
        if replay and result["status"] == "PASS":
            image_hash = digest((out / "comparison.png").read_bytes())
            same = previous is not None and previous.get("bays") == result["bays"]
            verification = {
                "source_replay": "PASS" if same and old_overlay == image_hash else "FAIL",
                "same_bays": same,
                "comparison_png_sha256": image_hash,
                "same_overlay": old_overlay == image_hash,
                "coordinate_check": result["coordinate_check"],
                "accounting": result["accounting"],
                "request_fingerprint": result["request_sha256"],
            }
            atomic_write(out / "verification.json", serialize(verification))
            if verification["source_replay"] == "FAIL":
                result.update(
                    status="FAIL",
                    reason="Offline replay differs from previous published evaluation",
                )
        result["processing_wall_s"] = time.monotonic() - start
        result["process_maxrss_kib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        atomic_write(out / "result.json", serialize(result))
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site", type=Path, default=Path("maps/real_world/20261124_site_v1"))
    parser.add_argument("--run", type=Path, default=Path("site_runs/20261124_site_v1"))
    parser.add_argument(
        "--client-config", type=Path, help="External WashBot downstream client config"
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--refresh", action="store_true", help="Request and archive a new model judgment"
    )
    mode.add_argument(
        "--replay", action="store_true", help="Verify the exact archived response offline"
    )
    args = parser.parse_args()
    os.umask(0o077)
    result = run_inference(args.site, args.run, args.client_config, args.refresh, args.replay)
    print(
        json.dumps(
            {
                k: result.get(k)
                for k in [
                    "status",
                    "reason",
                    "model",
                    "requests_sent_this_run",
                    "used_cached_response",
                    "geometry_validation",
                    "usage",
                ]
            },
            ensure_ascii=False,
        )
    )
    return 0 if result["status"] == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
