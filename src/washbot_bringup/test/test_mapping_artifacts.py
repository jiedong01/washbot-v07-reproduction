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

"""Tests for map provenance and reviewed quality gates."""

import json

from washbot_bringup import mapping_artifacts as module


def write_artifacts(prefix):
    """Write the four required artifact formats."""
    for suffix in (".yaml", ".pgm", ".posegraph", ".data"):
        prefix.parent.joinpath(prefix.name + suffix).write_text(
            suffix, encoding="utf-8"
        )


def mapping_acceptance(manifest_path):
    """Return a complete reviewed mapping acceptance object."""
    return {
        "schema": "washbot.protocol43.mapping-acceptance.v1",
        "result": "PASS",
        "real_hardware": True,
        "supervised_closed_loop": True,
        "reviewed_by": "field-reviewer",
        "reviewed_at": "2026-07-31T20:00:00+08:00",
        "map_manifest_file": str(manifest_path),
        "map_manifest_sha256": module.sha256_file(manifest_path),
        "return_to_start_error_m": 0.1,
        "quality_cases": {
            name: "PASS" for name in module.QUALITY_CASES
        },
    }


def test_artifact_set_requires_pose_graph(tmp_path):
    """A raster map alone must not satisfy localization provenance."""
    prefix = tmp_path / "map"
    prefix.with_suffix(".yaml").write_text("yaml", encoding="utf-8")
    prefix.with_suffix(".pgm").write_text("pgm", encoding="utf-8")

    try:
        module.artifact_paths(prefix)
    except ValueError as error:
        assert ".posegraph" in str(error)
        assert ".data" in str(error)
    else:
        raise AssertionError("missing pose graph was accepted")


def test_reviewed_mapping_acceptance_checks_artifact_hashes(
    tmp_path, monkeypatch
):
    """A reviewed acceptance passes only while all hashes are unchanged."""
    prefix = tmp_path / "map"
    write_artifacts(prefix)
    records = module.file_records(module.artifact_paths(prefix))
    protocol43b = tmp_path / "protocol43b.json"
    protocol43b.write_text("{}", encoding="utf-8")
    manifest = {
        "schema": "washbot.protocol43.mapping-artifacts.v1",
        "result": "CREATED_NOT_QUALITY_ACCEPTED",
        "quality_pass_is_never_inferred_automatically": True,
        "artifacts": records,
        "parameters": [records[0]],
        "protocol43b_acceptance": {
            "path": str(protocol43b),
            "sha256": module.sha256_file(protocol43b),
        },
        "git": {"sha": "a" * 40},
    }
    manifest_path = tmp_path / "map.manifest.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    acceptance_path = tmp_path / "acceptance.json"
    acceptance_path.write_text(
        json.dumps(mapping_acceptance(manifest_path)),
        encoding="utf-8",
    )
    monkeypatch.setattr(
        module, "git_is_current_or_ancestor", lambda *_: True
    )

    report = module.validate_mapping_acceptance(
        acceptance_path, tmp_path
    )

    assert report["result"] == "PASS"
    prefix.with_suffix(".data").write_text("changed", encoding="utf-8")
    report = module.validate_mapping_acceptance(
        acceptance_path, tmp_path
    )
    assert report["result"] == "FAIL"
    assert any("哈希变化" in item for item in report["failures"])


def test_not_tested_template_cannot_pass(tmp_path, monkeypatch):
    """The default template is a hard block, never an implied PASS."""
    missing_manifest = tmp_path / "missing.json"
    missing_manifest.write_text("{}", encoding="utf-8")
    acceptance = mapping_acceptance(missing_manifest)
    acceptance["result"] = "NOT_TESTED"
    acceptance["real_hardware"] = False
    acceptance["supervised_closed_loop"] = False
    acceptance_path = tmp_path / "acceptance.json"
    acceptance_path.write_text(json.dumps(acceptance), encoding="utf-8")
    monkeypatch.setattr(
        module, "git_is_current_or_ancestor", lambda *_: True
    )

    report = module.validate_mapping_acceptance(
        acceptance_path, tmp_path
    )

    assert report["result"] == "FAIL"
    assert any("result" in item for item in report["failures"])
    assert any("real_hardware" in item for item in report["failures"])
