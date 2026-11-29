"""Drive the vehicle view in the existing reviewer and retain actual browser evidence."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

from playwright.sync_api import sync_playwright


@contextmanager
def review_url(site, run, output, external):
    if external:
        yield external.rstrip("/")
        return
    with (
        tempfile.TemporaryDirectory(dir=output) as state,
        (output / "browser-server.log").open("w") as log,
    ):
        command = [
            "/usr/bin/python3",
            "-m",
            "maps.site_review.server",
            "--site",
            str(site),
            "--run",
            str(run),
            "--state-dir",
            state,
            "--port",
            "0",
        ]
        with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=log, text=True) as proc:
            try:
                url = re.search(r"http://127\.0\.0\.1:\d+", proc.stdout.readline())
                if not url:
                    raise RuntimeError(f"Review server failed, see {log.name}")
                yield url.group()
            finally:
                proc.terminate()


def inspect(page, url, output):
    errors = []
    page.on("pageerror", lambda err: errors.append(str(err)))
    page.goto(url + "/?view=vehicle&case=V13")

    def case(key):
        page.locator("#car-case").select_option(key)
        page.wait_for_function(
            "id => carData && (id === 'live' ? carData.live : !carData.live && carData.case_id === id)",
            arg=key,
        )

    case("V13")
    assert page.locator("#car-points button").count() == 6
    assert page.locator("#car-summary").inner_text().replace("\n", " ").count("有效 1") == 1
    assert "独立测试工位" in page.locator("#car-binding").inner_text()
    assert not page.locator("#confirm").is_visible()
    expected = page.evaluate("carData.packet.workpoints.find(p=>p.id==='E1').target_pose")

    def click_map_point(name):
        coords = page.evaluate(
            """id => {
          const p=carData.packet.workpoints.find(p=>p.id===id).target_pose;
          const r=map.getBoundingClientRect(), v=screen([p.x,p.y]);
          return [r.left+v[0],r.top+v[1]];
        }""",
            name,
        )
        page.mouse.click(*coords)
        assert page.locator("#point-detail h3").inner_text().startswith(name)

    click_map_point("E1")
    assert f"{expected['x']:.3f}" in page.locator("#point-detail").inner_text()
    page.wait_for_timeout(900)
    page.screenshot(path=str(output / "vehicle-review.png"))
    click_map_point("S1")
    page.locator("#zoom-in").click()
    r = page.locator("#map").bounding_box()
    page.mouse.move(r["x"] + 36, r["y"] + 36)
    page.mouse.down()
    page.mouse.move(r["x"] + 65, r["y"] + 52, steps=5)
    page.mouse.up()
    click_map_point("E2")
    page.locator("#fit").click()
    page.locator("#layer-car-truth").check()
    page.wait_for_timeout(700)
    page.screenshot(path=str(output / "vehicle-truth-overlay.png"))
    page.locator("#layer-car-truth").uncheck()
    for key in (
        "scans",
        "shape",
        "axis",
        "wheels",
        "points",
        "footprints",
        "bay",
        "obstacles",
        "live",
    ):
        box = page.locator("#layer-car-" + key)
        box.uncheck()
        box.check()
    case("V11")
    page.locator('[data-point="E1"]').click()
    assert "新增障碍" in page.locator("#point-detail").inner_text()
    page.locator("#point-sources summary").click()
    assert "map_differenced_laserscan" in page.locator("#point-sources").inner_text()
    assert "最近新增障碍" in page.locator("#point-sources").inner_text()
    page.wait_for_timeout(650)
    case("V10")
    page.locator('[data-point="E1"]').click()
    assert "未知" in page.locator("#point-detail h3").inner_text()
    assert "尺寸先验" in page.locator("#point-detail").inner_text()
    page.screenshot(path=str(output / "vehicle-occluded.png"))
    page.wait_for_timeout(650)
    case("V01")
    assert page.locator("#car-points button").count() == 0
    assert "没有检出" in page.locator("#car-stats").inner_text()
    case("V07")
    gallery = page.locator("#car-gallery button")
    if gallery.count():
        gallery.first.click()
        page.wait_for_function("document.querySelector('#photo img').naturalWidth>0")
        assert "与当前雷达工况独立" in page.locator("#photo p").inner_text()
        page.wait_for_timeout(700)
        page.locator("#close-photo").click()
    case("V13")
    page.reload()
    page.wait_for_selector('[data-point="E1"]')
    assert page.locator("#car-case").input_value() == "V13"
    live = "OFFLINE"
    if page.evaluate("Boolean(liveFrame?.active)"):
        case("live")
        stamp = page.evaluate("carData.scans[0].stamp_ns")
        page.wait_for_function(
            "stamp => carData?.live && carData.scans[0].stamp_ns>stamp", arg=stamp
        )
        live = "PASS"
        case("V13")
    page.locator("#view-bays").click()
    assert page.locator("#confirm").is_visible()
    page.locator("#view-car").click()
    case("V13")
    page.wait_for_timeout(450)
    assert not errors, errors
    return dict(
        status="PASS",
        screen_pick_after_zoom_pan=True,
        truth_toggle=True,
        checked_vehicle_layers=10,
        cases_checked=["V13", "V11", "V10", "V01", "V07"],
        evidence_images=gallery.count(),
        live_two_stamps=live,
        original_bay_editor_visible=True,
        browser_errors=errors,
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", required=True, type=Path)
    p.add_argument("--run", required=True, type=Path)
    p.add_argument("--url")
    args = p.parse_args()
    output = args.run / "vehicle/evidence"
    output.mkdir(exist_ok=True, parents=True)
    field = args.run / "review/bays.yaml"
    original = hashlib.sha256(field.read_bytes()).hexdigest() if field.exists() else None
    with review_url(args.site, args.run, output, args.url) as url, sync_playwright() as pw:
        browser = pw.chromium.launch(
            headless=True,
            executable_path=os.environ.get("WASHBOT_CHROMIUM"),
            args=["--disable-dev-shm-usage"],
        )
        with tempfile.TemporaryDirectory(dir=output) as temp:
            size = {"width": 1480, "height": 940}
            context = browser.new_context(
                viewport=size, record_video_size=size, record_video_dir=temp, locale="zh-CN"
            )
            page = context.new_page()
            try:
                result = inspect(page, url, output)
            finally:
                context.close()
            page.video.save_as(output / "vehicle-review.webm")
        browser.close()
    if original:
        assert hashlib.sha256(field.read_bytes()).hexdigest() == original
        result["human_file_sha256"] = original
    (output / "browser.json").write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(result)


if __name__ == "__main__":
    main()
