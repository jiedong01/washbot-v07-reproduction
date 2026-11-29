"""Resolve the DDS writer of every expected dynamic and fixed transform."""

import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def check(site, out):
    raw = subprocess.check_output(["ros2", "run", "carwash_sim", "site_tf_sources"], text=True)
    expected = {("map", "odom"): "amcl", ("odom", "base_footprint"): "ekf_filter_node"}
    for j in ET.parse(site / "calibration/washbot_navigation.urdf").findall("joint[@type='fixed']"):
        expected[(j.find("parent").get("link"), j.find("child").get("link"))] = "site_static_tf"
    seen = {}
    for line in raw.splitlines():
        parent, child, node, gid = line.split("\t")
        seen.setdefault((parent, child), []).append(dict(node=node, writer_gid=gid))
    ok = seen.keys() == expected.keys() and all(
        len(seen[k]) == 1 and seen[k][0]["node"] == name for k, name in expected.items()
    )
    data = dict(
        status="PASS" if ok else "FAIL",
        edges=[dict(parent=a, child=b, writers=v) for (a, b), v in seen.items()],
    )
    out.mkdir(parents=True, exist_ok=True)
    (out / "tf_sources.tsv").write_text(raw)
    (out / "tf.json").write_text(json.dumps(data, indent=2) + "\n")
    if not ok:
        raise ValueError(f"TF topology or authority mismatch: {data}")
    print("PASS", len(seen), "TF edges, one DDS writer per edge")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("site", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    check(args.site, args.out)
