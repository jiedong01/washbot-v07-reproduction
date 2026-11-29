"""Independent fixture geometry and pose comparisons for the A/B experiments."""

import argparse
import copy
import math
import tempfile
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist

from maps.site_geometry.grid import polygon_iou
from washbot_mapping.vehicle_workpoints import generate_workpoints, load_workpoints, save_workpoints
from .inputs import get_json, put_json, digest
from .pipeline import VehiclePipeline


def equivalence(rows):
    return {
        k: v
        for k, v in rows.items()
        if k not in ("generated_at", "generation_ms", "fitting_ms", "processing_ms")
    }


def correspond(first, second):
    a, b = linear_sum_assignment(cdist(first, second))
    return np.asarray(b)[np.argsort(a)]


def oracle(car, config):
    """Derive feature/nozzle/base geometry directly from four Gazebo wheel visuals and hull."""
    center = np.array(car["center_m"])
    yaw = car["yaw_rad"]
    u = np.array([math.cos(yaw), math.sin(yaw)])
    v = np.array([-u[1], u[0]])
    wheels = np.array(car["wheel_centers_m"])
    refs = []
    for w in wheels:
        sign = np.sign((w - center) @ v)
        refs.append((w, center + ((w - center) @ u) * u + sign * car["width_m"] / 2 * v, sign * v))
    for sign in (-1, 1):
        end = center + sign * car["length_m"] / 2 * u
        refs.append((end, end, sign * u))
    targets = []
    tool = config["tool"]
    for feature, surface, normal in refs:
        heading = math.atan2(-normal[1], -normal[0]) - tool["axis_yaw_base_rad"]
        transform = complex(math.cos(heading), math.sin(heading)) * complex(*tool["offset_base_m"])
        base = surface + tool["working_distance_m"] * normal - [transform.real, transform.imag]
        targets.append((base, heading, surface, normal, feature))
    return wheels, targets


def poly_gap(a, b):
    pa, pb = np.float32(a), np.float32(b)
    if cv2.intersectConvexConvex(pa, pb)[0] > 0:
        return 0.0
    vals = [
        -cv2.pointPolygonTest(x, tuple(p), True)
        for x, points in ((pa, pb), (pb, pa))
        for p in points
    ]
    return max(0.0, min(vals))


def metrics(doc, truth, config):
    car = doc["vehicle"]
    real = truth["vehicle"]
    if car is None or real is None:
        return {"detected": car is not None, "reference_present": real is not None}
    wheels, expected = oracle(real, config)
    observed = np.array([w["position_m"] for w in car["wheels"]])
    match = correspond(observed, wheels)
    wheel_err = np.linalg.norm(observed - wheels[match], axis=1)
    all_refs = np.array([s[0] for s in expected])
    points = doc["workpoints"]
    assigned = {}
    for ids, indices in [
        ([i for i, p in enumerate(points) if p["feature"] == "wheel"], range(4)),
        ([i for i, p in enumerate(points) if p["feature"] == "end"], range(4, 6)),
    ]:
        if not ids:
            continue
        bases = [[points[i]["target_pose"][k] for k in ("x", "y")] for i in ids]
        matched = correspond(bases, all_refs[list(indices)])
        assigned.update((original, list(indices)[j]) for original, j in zip(ids, matched))
    errors = []
    for i, p in enumerate(points):
        base, heading, surface, normal, feature = expected[assigned[i]]
        tool = np.array(p["nozzle_position_m"])
        pose = p["target_pose"]
        gap = poly_gap(p["footprint_m"], real["corners_m"])
        solid_gaps = [poly_gap(p["footprint_m"], o["corners_m"]) for o in truth["obstacles"]]
        if p["clearances_m"]["static"] is not None:
            solid_gaps.append(p["clearances_m"]["static"])
        errors.append(
            dict(
                id=p["id"],
                position_error_m=math.dist(base, [pose["x"], pose["y"]]),
                yaw_error_deg=abs(math.degrees(math.remainder(pose["yaw"] - heading, 2 * math.pi))),
                nozzle_to_actual_surface_normal_m=float((tool - surface) @ normal),
                nozzle_to_actual_feature_m=float(np.linalg.norm(tool - feature)),
                true_clearance_m=min([gap, *solid_gaps]),
                reported_clearance_m=p["clearance_m"],
                status=p["status"],
            )
        )
    return dict(
        detected=True,
        reference_present=True,
        center_error_m=math.dist(car["center_m"], real["center_m"]),
        undirected_yaw_error_deg=abs(
            math.degrees(math.remainder(car["yaw_rad"] - real["yaw_rad"], math.pi))
        ),
        length_error_m=car["length_m"] - real["length_m"],
        width_error_m=car["width_m"] - real["width_m"],
        contour_iou=polygon_iou(car["corners_m"], real["corners_m"]),
        wheel_errors_m={w["id"]: float(e) for w, e in zip(car["wheels"], wheel_err)},
        workpoints=errors,
    )


def evaluate(site, run):
    root = run / "vehicle"
    first = get_json(root / "cases/V01/capture.json")
    binding = first["bay_binding"]
    fixture = binding["bay_source"] == "simulation_fixture"
    pipeline = VehiclePipeline(site, run, fixture, binding["bay_id"])
    cases = {}
    for folder in sorted((root / "cases").glob("V[0-9][0-9]")):
        obs = get_json(folder / "observation.json")
        truth = get_json(folder / "truth.json")
        record = get_json(folder / "capture.json")
        if record["bay_binding"] != pipeline.context:
            raise ValueError(f"Capture is bound to a different bay revision: {folder.name}")
        context = {
            **pipeline.context,
            "stamp_ns": obs["stamp_ns"],
            "observation_id": "gazebo-scene-" + record["capture_id"] + "-" + folder.name,
        }
        a = generate_workpoints(
            truth["vehicle"], pipeline.grid, context, pipeline.config, truth["obstacles"]
        )
        b = pipeline.process(obs)
        # Both checks exercise the same installed downstream reader as the next stage.
        reload_match = True
        groups = {}
        for tag, doc in (("A", a), ("B", b)):
            filename = folder / ("workpoints." + tag + ".json")
            save_workpoints(filename, doc)
            read = load_workpoints(
                filename,
                site / "occupancy/map.yaml",
                pipeline.bays_path,
                allow_simulation_fixture=fixture,
            )
            reload_match &= read == doc
            groups[tag] = dict(
                summary=doc["summary"],
                metrics=metrics(doc, truth, pipeline.config),
                generation_ms=doc["generation_ms"],
                fitting_ms=doc.get("fitting_ms"),
                processing_ms=doc.get("processing_ms", doc["generation_ms"]),
            )
        groups["B"]["faces"] = b["vehicle"]["fit_quality"] if b["vehicle"] else None
        groups["B"]["wheel_source"] = b["vehicle"]["wheel_source"] if b["vehicle"] else None
        costmaps = [get_json(run / path / "costmap.json") for path in record["stations"]]
        groups["B"]["novel_lethal_cells"] = [len(m["new_lethal_m"]) for m in costmaps]
        hull = truth.get("vehicle")
        if hull:
            ring = np.float32(hull["corners_m"])
            groups["B"]["lethal_cells_at_vehicle"] = [
                sum(
                    abs(cv2.pointPolygonTest(ring, tuple(pt), True)) <= m["resolution_m"]
                    for pt in m["new_lethal_m"]
                )
                for m in costmaps
            ]
        groups["B"]["status_by_id"] = {
            p["id"]: [p["status"], p["reasons"]] for p in b["workpoints"]
        }
        repeated = equivalence(b) == equivalence(pipeline.process(obs))
        item = dict(
            capture_id=record["capture_id"],
            observation_id=obs["observation_id"],
            label=record["label"],
            stations=len(record["stations"]),
            **groups,
            reloaded=bool(reload_match),
            repeat_matches=repeated,
        )
        put_json(folder / "metrics.json", item)
        cases[folder.name] = item
    if set(cases) != {f"V{i:02}" for i in range(1, 14)}:
        raise ValueError("Expect all 13 captured parking conditions")

    def sensor_result(i):
        return cases[i]["B"]

    def quality(cid):
        m = sensor_result(cid)["metrics"]
        return (
            m.get("detected")
            and m["center_error_m"] <= 0.20
            and m["undirected_yaw_error_deg"] <= 5
            and max(abs(m["length_error_m"]), abs(m["width_error_m"])) <= 0.35
            and m["contour_iou"] >= 0.70
        )

    check = {cid: bool(quality(cid)) for cid in cases if cid not in ("V01", "V10")}
    check["V01"] = (
        not sensor_result("V01")["metrics"]["detected"]
        and sensor_result("V01")["summary"]["generated_count"] == 0
        and not any(sensor_result("V01")["novel_lethal_cells"])
    )
    check["V10"] = bool(
        sensor_result("V10")["faces"]
        and sensor_result("V10")["faces"]["uses_size_prior"]
        and sensor_result("V10")["faces"]["observed_faces"] < 4
    )
    check["V10"] &= (
        "target_face_depends_on_size_prior" in sensor_result("V10")["status_by_id"]["E1"][1]
        and sensor_result("V10")["status_by_id"]["E1"][0] == "unknown"
    )
    check["V11"] &= (
        sensor_result("V13")["status_by_id"]["E1"][0] == "valid"
        and "footprint_touches_dynamic" in sensor_result("V11")["status_by_id"]["E1"][1]
    )
    check["V02"] &= all(sensor_result("V02")["lethal_cells_at_vehicle"])
    check["V11"] &= all(
        sensor_result("V11")["status_by_id"][i][0] == sensor_result("V13")["status_by_id"][i][0]
        for i in ("S1", "S2", "S3", "S4", "E2")
    )
    check["V12"] &= sensor_result("V12")["summary"]["blocked_count"] > 0
    check["V13"] &= sensor_result("V13")["summary"]["unknown_count"] > 0

    def doc(cid):
        return get_json(root / "cases" / cid / "workpoints.B.json")

    standard = doc("V02")
    standard_car = standard["vehicle"]
    side = np.array([-math.sin(pipeline.bay["yaw"]), math.cos(pipeline.bay["yaw"])])
    for cid, sign in (("V03", 1), ("V04", -1)):
        shift = (np.array(doc(cid)["vehicle"]["center_m"]) - standard_car["center_m"]) @ side
        check[cid] &= sign * shift > 0.10
    yaws = [doc(cid)["vehicle"]["yaw_rad"] for cid in ("V02", "V05", "V06")]
    check["V05"] &= abs(math.degrees(math.remainder(yaws[1] - yaws[0], math.pi))) > 3
    check["V06"] &= abs(math.remainder(yaws[2] - yaws[0], math.pi)) < math.radians(1)

    def wheelbase(cid):
        car = doc(cid)["vehicle"]
        pts = {w["id"]: np.array(w["position_m"]) for w in car["wheels"]}
        return float(np.linalg.norm(pts["W2"] - pts["W1"]))

    check["V07"] &= wheelbase("V07") < wheelbase("V02")
    check["V08"] &= wheelbase("V08") > wheelbase("V02")
    check["V09"] &= doc("V09")["vehicle"]["width_m"] > standard_car["width_m"] + 0.12
    bad = copy.copy(get_json(root / "cases/V02/observation.json"))
    bad["map_checksums"] = {}
    try:
        pipeline.process(bad)
    except ValueError as e:
        check["V14"] = "map" in str(e)
    else:
        check["V14"] = False
    # Exercise a mismatched *bay* map binding as well as a mismatched scan binding.
    with tempfile.TemporaryDirectory() as temp:
        folder = Path(temp)
        import yaml

        bay_doc = yaml.safe_load(pipeline.bays_path.read_text())
        bay_doc["map_checksums"]["occupancy/map.pgm"] = "0" * 64
        bad_bays = folder / "wrong_bay.yaml"
        bad_bays.write_text(yaml.safe_dump(bay_doc))
        sample = doc("V02")
        sample["bay_sha256"] = digest(bad_bays.read_bytes())
        target = folder / "workpoints.json"
        save_workpoints(target, sample)
        try:
            load_workpoints(
                target, site / "occupancy/map.yaml", bad_bays, allow_simulation_fixture=True
            )
        except ValueError as exc:
            check["V14"] &= "map checksum" in str(exc)
        else:
            check["V14"] = False
    check["V15"] = all(row["reloaded"] for row in cases.values())
    check["V16"] = all(row["repeat_matches"] for row in cases.values())

    # The evaluation-only solid check also catches false green poses from a hidden car face.
    for cid, item in cases.items():
        points = item["B"]["metrics"].get("workpoints", [])
        check[cid] &= all(p["true_clearance_m"] > 1e-9 for p in points if p["status"] == "valid")

    def oracle_ok(row):
        if not row["metrics"]["reference_present"]:
            return row["summary"]["generated_count"] == 0
        m = row["metrics"]
        return (
            row["summary"]["generated_count"] == 6
            and max(m["wheel_errors_m"].values()) < 1e-8
            and max(max(pt["position_error_m"], pt["yaw_error_deg"]) for pt in m["workpoints"])
            < 1e-8
        )

    out = dict(
        acceptance={k: "PASS" if v else "FAIL" for k, v in sorted(check.items())},
        A_oracle_pass=all(oracle_ok(row["A"]) for row in cases.values()),
        case_results=cases,
        test_bay=pipeline.context,
        sensor_tolerances=dict(center_m=0.20, axis_deg=5, dimension_m=0.35, minimum_iou=0.70),
    )
    put_json(root / "tests.json", out)
    for cid, v in cases.items():
        print(
            cid, v["B"]["summary"], v["B"]["metrics"].get("center_error_m"), out["acceptance"][cid]
        )
    print(
        "A independent oracle",
        out["A_oracle_pass"],
        "V14–16",
        [out["acceptance"][f"V{i}"] for i in range(14, 17)],
    )
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", required=True, type=Path)
    p.add_argument("--run", required=True, type=Path)
    a = p.parse_args()
    result = evaluate(a.site, a.run)
    raise SystemExit(int(not result["A_oracle_pass"] or "FAIL" in result["acceptance"].values()))
