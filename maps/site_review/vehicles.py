"""Read-only vehicle layers for the existing local map reviewer."""

import re
import time

import yaml

from maps.site_vehicle.inputs import get_json, make_observation
from src.washbot_mapping.washbot_mapping.vehicle_workpoints import load_workpoints


def vehicle_index(review):
    root = review.root / "vehicle"
    entries, cases, observations = {}, {}, []
    for path in sorted((root / "cases").glob("V[0-9][0-9]/capture.json")):
        case = path.parent.name
        entry = {"id": case, "label": get_json(path)["label"]}
        entries[case] = entry
        if (path.parent / "observation.json").is_file():
            observations.append(entry)
        if (path.parent / "workpoints.B.json").exists():
            cases[case] = entry
    for case in review.confirmed_vehicle_results():
        entry = entries.get(case, {"id": case, "label": "已确认作业点"})
        cases[case] = dict(entry, confirmed=True)
    report = root / "vision/result.json"
    gallery = get_json(report)["gallery"] if report.exists() else []
    return dict(cases=[cases[case] for case in sorted(cases)], observations=observations, gallery=gallery,
                live=live_scan(review)["active"])


def live_scan(review):
    path = review.root / "vehicle/live/frame.json"
    if not path.exists():
        return {"active": False}
    frame = get_json(path)
    age = time.time() - frame["received_unix_s"]
    if not 0 <= age <= 5 or frame["map_checksums"] != {
        k: review.map_hashes[k] for k in ("occupancy/map.yaml", "occupancy/map.pgm")
    }:
        return {"active": False}
    return {**frame, "active": True, "age_s": age}


def vehicle_observation(review, case):
    if case == "live":
        frame = live_scan(review)
        if not frame["active"]:
            raise ValueError("实时雷达离线，请选择已采集工况")
        return make_observation([frame["scan"]], review.site)
    path = review.root / "vehicle/cases" / case / "observation.json"
    if not path.is_file():
        raise ValueError("所选工况没有车辆雷达观测")
    return get_json(path)


def case_layers(review, case):
    root = review.root / "vehicle"
    live = case == "live"
    if live:
        current = live_scan(review)
        if not current["active"]:
            raise ValueError("实时传感器当前离线")
        case_dir = root / "live"
        info = current["packet"]
        cid = current["case_id"]
        scans = [current["scan"]]
    else:
        if not re.fullmatch(r"V[0-9]{2}", case):
            raise ValueError("工况编号无效")
        cid = case
        case_dir = root / "cases" / case
        confirmed = review.confirmed_vehicle_results(case).get(case)
        if confirmed:
            bay, packet = confirmed
            if packet.get("layout") is not None:
                return vehicle_layers(case, bay, packet, [])
            obs = vehicle_observation(review, case)
            if packet["observation_id"] != obs["observation_id"]:
                raise ValueError("车辆观测已更新，请重新计算作业点")
            truth_path = case_dir / "truth.json"
            return vehicle_layers(
                case, bay, packet, obs["scans"],
                truth=get_json(truth_path) if truth_path.exists() else None,
            )
        info = get_json(case_dir / "workpoints.B.json")
        obs = get_json(case_dir / "observation.json")
        if info["observation_id"] != obs["observation_id"]:
            raise ValueError("新采集尚未完成评价，工况数据等待更新")
        scans = obs["scans"]
    fixture = info["bay_source"] == "simulation_fixture"
    bay_path = root / "test_bay.yaml" if fixture else review.path
    if live:
        from maps.site_vehicle.inputs import digest

        if info["bay_sha256"] != digest(bay_path.read_bytes()):
            raise ValueError("工位版本已更新，需重新定位车辆")
    else:
        info = load_workpoints(
            case_dir / "workpoints.B.json",
            review.site / "occupancy/map.yaml",
            bay_path,
            allow_simulation_fixture=fixture,
        )
    bay = next(b for b in yaml.safe_load(bay_path.read_text())["bays"] if b["id"] == info["bay_id"])
    truth_path = case_dir / "truth.json"
    return vehicle_layers(
        cid, bay, info, scans, live=live,
        truth=get_json(truth_path) if truth_path.exists() else None,
        tour=current.get("tour") if live else None,
        original_bays=current.get("original_bays", []) if live else [],
    )


def vehicle_layers(case, bay, packet, scans, *, live=False, truth=None, tour=None, original_bays=()):
    return dict(
        case_id=case,
        bay=bay,
        packet=packet,
        live=live,
        scans=[{k: s[k] for k in ("points_m", "origin_m", "stamp_ns")} for s in scans],
        truth=truth,
        tour=tour,
        original_bays=list(original_bays),
    )


def gallery_image(review, name):
    root = review.root / "vehicle/vision"
    if not re.fullmatch(r"[a-zA-Z0-9_-]+\.jpg", name):
        raise ValueError("未知图像")
    relative = "gallery/" + name
    if relative not in {r["image"] for r in get_json(root / "result.json")["gallery"]}:
        raise ValueError("图像未列入视觉证据")
    path = (root / relative).resolve()
    if path.parent != (root / "gallery").resolve():
        raise ValueError("未知图像")
    return path
