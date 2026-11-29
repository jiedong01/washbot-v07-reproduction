import json
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.storage import atomic_json, captured_environment


def test_dry_run_records_real_session(planner, registry, root, tmp_path):
    store = SessionStore(tmp_path)
    session = SessionRunner(store).dry_run(planner.plan("48.1"), registry.resolve("48.1"), root, planner.configuration("48.1"))
    path = tmp_path / session.session_id
    assert {"session.json", "profile.yaml", "effective_config.json", "processes.json", "readiness.json", "artifacts.json", "logs"} <= {p.name for p in path.iterdir()}
    assert session.result == "PLAN_ONLY" and session.processes == []
    assert store.listing()[0]["requested_mode"] == "48.1"


def test_secret_redaction(tmp_path):
    atomic_json(tmp_path / "manifest.json", {"api_token": "never-save", "argv": ["--password", "hide-me"], "url": "https://name:hide-me@example.com"})
    content = (tmp_path / "manifest.json").read_text()
    assert "never-save" not in content and "hide-me" not in content


def test_environment_allowlist():
    assert captured_environment({"GITHUB_TOKEN": "secret", "ROS_DOMAIN_ID": "0"}) == {"ROS_DOMAIN_ID": "0"}
