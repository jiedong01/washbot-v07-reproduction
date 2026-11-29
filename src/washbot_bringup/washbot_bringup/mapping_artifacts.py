#!/usr/bin/env python3
# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Create map manifests and validate reviewed mapping acceptance files."""

import argparse
import datetime
import hashlib
import json
import pathlib
import re
import subprocess
import sys
from typing import Dict, Iterable, List, Optional


PARAMETER_FILES = (
    "src/washbot_base_driver/config/base_driver.yaml",
    "src/washbot_bringup/config/ekf_localization.yaml",
    "src/washbot_bringup/config/slam_toolbox_mapping.yaml",
    "src/washbot_bringup/config/slam_toolbox_localization.yaml",
    "src/washbot_bringup/config/nav2_params.yaml",
    "src/washbot_description/urdf/washbot_navigation.urdf.xacro",
)

QUALITY_CASES = (
    "closed_loop_alignment",
    "no_double_wall",
    "no_ghosting",
    "no_map_rotation",
    "no_local_tearing",
    "corner_drift_reviewed",
    "return_to_start_reviewed",
    "no_ultrasonic_stop_map_jump",
)


def sha256_file(path: pathlib.Path) -> str:
    """Return the SHA-256 digest of one file."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def git_output(repository: pathlib.Path, *arguments: str) -> str:
    """Run a read-only git query and return stripped stdout."""
    return subprocess.run(
        ["git", *arguments],
        cwd=repository,
        check=True,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    ).stdout.strip()


def git_is_current_or_ancestor(repository: pathlib.Path, sha: str) -> bool:
    """Return whether sha is the current commit or one of its ancestors."""
    if not re.fullmatch(r"[0-9a-fA-F]{40}", sha):
        return False
    result = subprocess.run(
        ["git", "merge-base", "--is-ancestor", sha, "HEAD"],
        cwd=repository,
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return result.returncode == 0


def artifact_paths(prefix: pathlib.Path) -> List[pathlib.Path]:
    """Return and validate the map, image, and pose-graph artifact set."""
    fixed = [
        pathlib.Path(str(prefix) + ".yaml"),
        pathlib.Path(str(prefix) + ".posegraph"),
        pathlib.Path(str(prefix) + ".data"),
    ]
    images = [
        candidate
        for candidate in (
            pathlib.Path(str(prefix) + ".pgm"),
            pathlib.Path(str(prefix) + ".png"),
        )
        if candidate.is_file()
    ]
    missing = [str(path) for path in fixed if not path.is_file()]
    if not images:
        missing.append(f"{prefix}.pgm or {prefix}.png")
    if missing:
        raise ValueError("缺少地图产物：" + ", ".join(missing))
    return fixed + images


def file_records(paths: Iterable[pathlib.Path]) -> List[Dict[str, object]]:
    """Build size and hash records for files."""
    return [
        {
            "path": str(path.resolve()),
            "bytes": path.stat().st_size,
            "sha256": sha256_file(path),
        }
        for path in paths
    ]


def create_manifest(
    prefix: pathlib.Path,
    repository: pathlib.Path,
    protocol43b_acceptance: pathlib.Path,
    bag_path: Optional[pathlib.Path],
) -> Dict[str, object]:
    """Create a provenance manifest without claiming map-quality PASS."""
    artifacts = artifact_paths(prefix)
    if not protocol43b_acceptance.is_file():
        raise ValueError("Protocol 4.3-B验收文件不存在")
    parameters = [repository / value for value in PARAMETER_FILES]
    missing_parameters = [
        str(path) for path in parameters if not path.is_file()
    ]
    if missing_parameters:
        raise ValueError("缺少参数文件：" + ", ".join(missing_parameters))
    return {
        "schema": "washbot.protocol43.mapping-artifacts.v1",
        "result": "CREATED_NOT_QUALITY_ACCEPTED",
        "created_at": datetime.datetime.now(
            datetime.timezone.utc
        ).astimezone().isoformat(),
        "git": {
            "sha": git_output(repository, "rev-parse", "HEAD"),
            "branch": git_output(
                repository, "rev-parse", "--abbrev-ref", "HEAD"
            ),
            "status_short": git_output(repository, "status", "--short"),
        },
        "prefix": str(prefix.resolve()),
        "artifacts": file_records(artifacts),
        "parameters": file_records(parameters),
        "protocol43b_acceptance": {
            "path": str(protocol43b_acceptance.resolve()),
            "sha256": sha256_file(protocol43b_acceptance),
        },
        "rosbag": str(bag_path.resolve()) if bag_path else "",
        "quality_pass_is_never_inferred_automatically": True,
    }


def load_object(path: pathlib.Path) -> Dict[str, object]:
    """Load a JSON object."""
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path}顶层必须是JSON object")
    return value


def validate_file_records(records: object, failures: List[str]) -> None:
    """Validate every path/hash tuple in a manifest."""
    if not isinstance(records, list) or not records:
        failures.append("manifest文件记录为空")
        return
    for record in records:
        if not isinstance(record, dict):
            failures.append("manifest文件记录格式无效")
            continue
        path = pathlib.Path(str(record.get("path", "")))
        expected = str(record.get("sha256", ""))
        if not path.is_file():
            failures.append(f"manifest记录文件不存在：{path}")
        elif sha256_file(path) != expected:
            failures.append(f"manifest记录文件哈希变化：{path}")


def validate_mapping_acceptance(
    acceptance_path: pathlib.Path,
    repository: pathlib.Path,
) -> Dict[str, object]:
    """Validate a human-reviewed real closed-loop mapping acceptance."""
    failures: List[str] = []
    try:
        acceptance = load_object(acceptance_path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        return {"result": "FAIL", "failures": [str(error)]}
    if acceptance.get("schema") != (
        "washbot.protocol43.mapping-acceptance.v1"
    ):
        failures.append("mapping acceptance schema无效")
    for key in ("real_hardware", "supervised_closed_loop"):
        if acceptance.get(key) is not True:
            failures.append(f"{key}必须为true")
    if acceptance.get("result") != "PASS":
        failures.append("result必须由地图复核人员填写为PASS")
    for key in ("reviewed_by", "reviewed_at"):
        if not str(acceptance.get(key, "")).strip():
            failures.append(f"{key}不能为空")
    cases = acceptance.get("quality_cases")
    if not isinstance(cases, dict):
        failures.append("quality_cases必须是object")
        cases = {}
    for name in QUALITY_CASES:
        if cases.get(name) != "PASS":
            failures.append(f"quality_cases.{name}必须为PASS")
    error_value = acceptance.get("return_to_start_error_m")
    if not isinstance(error_value, (int, float)) or error_value < 0:
        failures.append("return_to_start_error_m必须是非负实测值")

    manifest_path = pathlib.Path(
        str(acceptance.get("map_manifest_file", ""))
    ).expanduser()
    if not manifest_path.is_absolute():
        manifest_path = acceptance_path.parent / manifest_path
    manifest_path = manifest_path.resolve()
    expected_hash = str(acceptance.get("map_manifest_sha256", ""))
    manifest: Dict[str, object] = {}
    if not manifest_path.is_file():
        failures.append(f"map manifest不存在：{manifest_path}")
    elif sha256_file(manifest_path) != expected_hash:
        failures.append("map manifest哈希不匹配")
    else:
        try:
            manifest = load_object(manifest_path)
        except (OSError, ValueError, json.JSONDecodeError) as error:
            failures.append(f"map manifest无法读取：{error}")
    if manifest:
        if manifest.get("schema") != "washbot.protocol43.mapping-artifacts.v1":
            failures.append("map manifest schema无效")
        if manifest.get("result") != "CREATED_NOT_QUALITY_ACCEPTED":
            failures.append("map manifest result无效")
        quality_not_inferred = manifest.get(
            "quality_pass_is_never_inferred_automatically"
        )
        if quality_not_inferred is not True:
            failures.append("map manifest缺少禁止自动推断质量PASS标记")
        validate_file_records(manifest.get("artifacts"), failures)
        validate_file_records(manifest.get("parameters"), failures)
        protocol43b = manifest.get("protocol43b_acceptance", {})
        if not isinstance(protocol43b, dict):
            failures.append("manifest缺少Protocol 4.3-B验收来源")
        else:
            protocol43b_path = pathlib.Path(
                str(protocol43b.get("path", ""))
            )
            protocol43b_hash = str(protocol43b.get("sha256", ""))
            if not protocol43b_path.is_file():
                failures.append("manifest记录的Protocol 4.3-B验收不存在")
            elif sha256_file(protocol43b_path) != protocol43b_hash:
                failures.append("manifest记录的Protocol 4.3-B验收哈希变化")
        git_data = manifest.get("git", {})
        git_sha = str(git_data.get("sha", "")) if isinstance(
            git_data, dict
        ) else ""
        if not git_is_current_or_ancestor(repository, git_sha):
            failures.append("map manifest Git SHA不是当前HEAD或其祖先")
    return {
        "schema": "washbot.protocol43.mapping-acceptance-check.v1",
        "result": "PASS" if not failures else "FAIL",
        "acceptance_file": str(acceptance_path),
        "map_manifest_file": str(manifest_path),
        "map_prefix": str(manifest.get("prefix", "")),
        "failures": failures,
    }


def write_report(value: Dict[str, object], output: pathlib.Path) -> None:
    """Print JSON and optionally persist it."""
    rendered = json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True)
    print(rendered)
    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered + "\n", encoding="utf-8")


def parse_args() -> argparse.Namespace:
    """Parse create/check subcommands."""
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    create = subparsers.add_parser("create")
    create.add_argument("--prefix", type=pathlib.Path, required=True)
    create.add_argument("--repository", type=pathlib.Path, required=True)
    create.add_argument("--protocol43b-acceptance", type=pathlib.Path,
                        required=True)
    create.add_argument("--bag", type=pathlib.Path)
    create.add_argument("--output", type=pathlib.Path, required=True)
    check = subparsers.add_parser("check")
    check.add_argument("--acceptance", type=pathlib.Path, required=True)
    check.add_argument("--repository", type=pathlib.Path, required=True)
    check.add_argument("--output", type=pathlib.Path)
    return parser.parse_args()


def main() -> int:
    """Run manifest creation or quality-acceptance validation."""
    args = parse_args()
    try:
        if args.command == "create":
            report = create_manifest(
                args.prefix.expanduser().resolve(),
                args.repository.expanduser().resolve(),
                args.protocol43b_acceptance.expanduser().resolve(),
                args.bag.expanduser() if args.bag else None,
            )
            write_report(report, args.output.expanduser().resolve())
            print(f"MAP_ARTIFACT_MANIFEST={args.output}")
            return 0
        report = validate_mapping_acceptance(
            args.acceptance.expanduser().resolve(),
            args.repository.expanduser().resolve(),
        )
        write_report(report, args.output)
        if report["result"] == "PASS":
            print("PROTOCOL43_MAPPING_ACCEPTANCE=PASS")
            return 0
        for failure in report["failures"]:
            print(f"[拒绝] {failure}", file=sys.stderr)
        return 1
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print(f"[拒绝] {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
