#!/usr/bin/env python3
"""Tests for Protocol 4.4 step 4.4 local evidence contracts."""

import importlib.util
import json
from pathlib import Path
import sys


TOOLS = Path(__file__).resolve().parents[1] / "tools"
WORKSPACE = Path(__file__).resolve().parents[3]
TEMPLATE = (
    WORKSPACE / "docs" / "protocol44_step44_review_template.json"
)


def load_tool(name):
    """Import one tool directly from the source tree."""
    path = TOOLS / f"{name}.py"
    specification = importlib.util.spec_from_file_location(
        f"test_{name}", path
    )
    module = importlib.util.module_from_spec(specification)
    assert specification.loader is not None
    sys.modules[specification.name] = module
    specification.loader.exec_module(module)
    return module


checker = load_tool("protocol44_step44_check")


def test_local_acceptance_contract_passes_and_stays_locked():
    """Local implementation evidence cannot claim a real base link."""
    report = checker.build_local_report(WORKSPACE, "test-baseline")

    assert report["result"] == "PASS", report["failures"]
    assert report["protocol44_base_link_accepted"] is False
    assert report["p44_base_ready"] is False
    assert report["real_hardware"] is False
    assert report["real_motion"] is False
    assert report["deployment_locks"]["final_motion_chain_ready"] is False
    assert report["deployment_locks"]["nav2_autostart"] is False
    assert report["content_sha256"] == checker.content_hash(report)


def test_not_tested_template_cannot_pass():
    """The unfilled review template is rejected before any final evidence."""
    report = checker.validate_review(TEMPLATE)

    assert report["result"] == "FAIL"
    assert report["protocol44_base_link_accepted"] is False
    assert report["failures"]


def test_acceptance_recorder_is_read_only_and_bounded():
    """The recorder cannot publish, call services, or grow without bound."""
    source = (
        TOOLS / "protocol44_base_acceptance_recorder.py"
    ).read_text(encoding="utf-8")

    assert "create_publisher" not in source
    assert "create_client" not in source
    assert "subprocess" not in source
    assert "MAX_TRANSITIONS = 10000" in source
    assert '"publishes_velocity": False' in source
    assert '"calls_services": False' in source


def test_local_report_is_json_serializable():
    """Evidence output remains machine-readable for the debug wrapper."""
    report = checker.build_local_report(WORKSPACE, "test-baseline")
    rendered = json.dumps(report, sort_keys=True)

    assert "protocol44-base-acceptance" in rendered or "4.4-local" in rendered
