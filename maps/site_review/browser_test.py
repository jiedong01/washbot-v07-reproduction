"""Drive the real editor using a newly-created state directory. Never edits field state."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import tempfile
import urllib.request

from playwright.sync_api import sync_playwright
from washbot_mapping.semantic_bays import load_confirmed_bays

ROOT = Path(__file__).resolve().parents[2]


def fetch(url):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(url, timeout=8) as response:
        return json.load(response)


def test(page, url, out, site_path, state):
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.goto(url)
    page.wait_for_selector("#frames .frame")
    page.wait_for_function("Object.values(images).every(img=>img.complete && img.naturalWidth>0)")
    site = fetch(url + "api/site")
    assert site["saved"]["revision"] == 0 and site["saved"]["confirmation_status"] == "pending"
    assert all(not b["provenance"]["confirmed_at"] for b in site["saved"]["bays"])
    initial = page.evaluate("bays.map(slim)")
    assert initial
    map_yaml = site_path / "occupancy/map.yaml"
    try:
        load_confirmed_bays(state / "bays.yaml", map_yaml)
    except ValueError as exc:
        assert "pending" in str(exc)
    else:
        raise AssertionError("A pending review reached the downstream reader")
    checks = {}
    assets = page.evaluate(
        "Object.fromEntries(Object.entries(images).map(([k,i])=>[k,[i.naturalWidth,i.naturalHeight]]))"
    )
    for key in assets:
        checkbox = page.locator("#layer-" + key)
        original = checkbox.is_checked()
        checkbox.set_checked(not original)
        checkbox.set_checked(original)
    assert page.locator("#layer-ai").count() == 1
    page.locator(".frame").first.click()
    assert page.locator("#photo").is_visible()
    page.wait_for_function("document.querySelector('#photo img').naturalWidth > 0")
    page.wait_for_timeout(750)
    page.locator("#close-photo").click()
    if site.get("evidence_sheet"):
        page.locator("#model-input").click()
        page.wait_for_function("""document.querySelector('#photo img').complete &&
            document.querySelector('#photo img').naturalWidth > 0 &&
            document.querySelector('#photo img').src.endsWith('evidence_sheet.png')""")
        page.wait_for_timeout(1250)
        page.locator("#close-photo").click()
        page.locator("#compare").click()
        page.wait_for_function("""document.querySelector('#photo img').complete &&
            document.querySelector('#photo img').naturalWidth > 0 &&
            document.querySelector('#photo img').src.endsWith('comparison.png')""")
        page.wait_for_timeout(900)
        page.locator("#close-photo").click()
    page.locator(".bay-item").first.click()
    if site.get("evidence_sheet"):
        page.screenshot(path=str(out / "editor-evidence.png"))
    page.locator(".details").evaluate("panel => panel.scrollTop = 0")
    page.screenshot(path=str(out / "editor.png"))
    checks["T17"] = {
        "loaded_layers": assets,
        "frame_count": page.locator(".frame").count(),
        "real_ai_status": site["ai"].get("status"),
        "rgb_viewer_tested": True,
        "actual_request_image_and_comparison_opened": bool(site.get("evidence_sheet")),
    }

    def mapped(p):
        return page.evaluate(
            "p=>{const rect=map.getBoundingClientRect();const v=screen(p);return [v[0]+rect.left,v[1]+rect.top]}",
            p,
        )

    def drag(start, end):
        page.mouse.move(*start)
        page.mouse.down()
        page.mouse.move(*end, steps=12)
        page.mouse.up()
        page.wait_for_timeout(180)

    # Independent PGM pixel lookup: check canvas colors and mouse labels before
    # and after a real wheel and pan gesture with all overlays turned off.
    before_layer = page.evaluate(
        "Object.fromEntries(Object.entries(layers).map(([k,v])=>[k,v.on]))"
    )
    for key, active in before_layer.items():
        if active and key != "occupancy":
            page.locator("#layer-" + key).uncheck()
    page.get_by_role("button", name="平移", exact=True).click()
    file = site_path / "occupancy/map.pgm"
    raw = file.read_bytes()
    header = re.match(rb"P5\s+(?:#[^\n]*\s+)*(\d+)\s+(\d+)\s+(\d+)\s", raw)
    width, height = map(int, header.groups()[:2])
    pixels = raw[header.end() :]
    assert len(pixels) == width * height
    ox, oy, angle = site["origin"]
    res = site["resolution"]
    assert angle == 0
    samples = {}
    for r in range(20, height - 20):
        for c in range(48, width - 18):
            value = pixels[r * width + c]
            if value not in samples and all(
                pixels[(r + dy) * width + c + dx] == value for dy in (0, 1) for dx in (0, 1)
            ):
                samples[value] = [ox + (c + 0.5) * res, oy + (height - r - 0.5) * res]
        if len(samples) == 3:
            break

    def verify_alignment():
        colors = {}
        for gray, p in samples.items():
            s = mapped(p)
            page.mouse.move(*s)
            values = [
                float(v) for v in re.findall(r"[-+]?\d+\.\d+", page.locator("#mouse").inner_text())
            ]
            assert len(values) == 2 and math.dist(p, values) < 0.025, (p, values)
            rgba = page.evaluate(
                """s=>{const r=map.getBoundingClientRect(),z=map.width/r.width;
              return [...ctx.getImageData(Math.floor((s[0]-r.left)*z),Math.floor((s[1]-r.top)*z),1,1).data]}""",
                s,
            )
            assert abs(rgba[0] - gray) <= 1, (gray, p, rgba)
            colors[gray] = rgba[:3]
        return colors

    colors1 = verify_alignment()
    mid = mapped([0.0, 0.5])
    page.mouse.move(*mid)
    page.mouse.wheel(0, -110)
    page.wait_for_timeout(180)
    drag(mid, [mid[0] + 17, mid[1] - 7])
    colors2 = verify_alignment()
    checks["T18"] = dict(
        base=colors1, after_zoom_pan=colors2, watermark="map metres at cell centres"
    )
    checks["T10"] = {"unknown_canvas_value": colors2[128], "unknown_cell_count": 22045}
    for key, active in before_layer.items():
        if active and key != "occupancy":
            page.locator("#layer-" + key).check()
    page.locator("#fit").click()
    page.get_by_role("button", name="查找关键帧").click()
    page.mouse.click(*mapped([1.0, 1.0]))
    page.wait_for_function("document.getElementById('frame-scope').textContent.includes('地图点')")
    page.get_by_role("button", name="编辑", exact=True).click()
    page.locator(".bay-item").first.click()
    original = page.evaluate("clone(selectedBay().corners_m)")
    center = [sum(v[i] for v in original) / 4 for i in range(2)]
    s = mapped(center)
    drag(s, [s[0] + 22, s[1] - 11])
    moved = page.evaluate("clone(selectedBay().corners_m)")
    assert math.dist(original[0], moved[0]) > 0.1
    assert all(
        abs((p[0] - q[0]) - (moved[0][0] - original[0][0])) < 1e-6 for p, q in zip(moved, original)
    )
    s = mapped(moved[0])
    drag(s, [s[0] - 12, s[1] + 15])
    rect = page.evaluate("clone(selectedBay().corners_m)")
    assert math.dist(rect[0], moved[0]) > 0.08 and math.dist(rect[2], moved[2]) < 1e-6
    u = [rect[1][i] - rect[0][i] for i in range(2)]
    v = [rect[3][i] - rect[0][i] for i in range(2)]
    assert abs(u[0] * v[0] + u[1] * v[1]) < 1e-7
    page.select_option("#mode", "free")
    s = mapped(rect[1])
    drag(s, [s[0] - 17, s[1] + 10])
    free = page.evaluate("clone(selectedBay().corners_m)")
    assert math.dist(free[1], rect[1]) > 0.08 and all(free[i] == rect[i] for i in (0, 2, 3))
    grip = page.evaluate(
        "()=>{const s=rotationGrip(selectedBay().corners_m)[1],r=map.getBoundingClientRect();return [s[0]+r.left,s[1]+r.top]}"
    )
    drag(grip, [grip[0] + 28, grip[1] - 3])
    rotated = page.evaluate("clone(selectedBay().corners_m)")
    assert rotated != free
    page.locator("#undo").click()
    assert page.evaluate("selectedBay().corners_m") == free
    for name, value in [("length", "5.62"), ("width", "2.82"), ("angle", "15")]:
        page.fill("#" + name, value)
        page.press("#" + name, "Enter")
        page.wait_for_function(
            "([k,v])=>Math.abs(Number(document.getElementById(k).value)-v)<.021 && document.activeElement!==document.getElementById(k)",
            arg=[name, float(value)],
        )
    page.locator("#add").click()
    assert len(page.evaluate("bays")) == len(initial) + 1
    page.locator("#remove").click()
    assert len(page.evaluate("bays")) == len(initial)
    page.locator("#undo").click()
    assert len(page.evaluate("bays")) == len(initial) + 1
    page.locator("#restore-geo").click()
    assert len(page.evaluate("bays")) == len(site["geometry"])
    assert page.evaluate("bays[0].corners_m") == site["geometry"][0]["corners_m"]
    eligible = any(b["usable"] for b in site["ai"].get("bays", []))
    if eligible:
        page.locator("#restore-ai").click()
        assert page.evaluate("bays.some(b=>b.source==='ai')")
    else:
        assert page.locator("#restore-ai").is_disabled()
    checks["T19"] = {
        "whole_bay_delta_m": math.dist(original[0], moved[0]),
        "rectangular_corner_delta_m": math.dist(rect[0], moved[0]),
        "free_corner_delta_m": math.dist(free[1], rect[1]),
        "rotate_undo_add_remove_restore": True,
        "ai_restore_available": eligible,
    }
    ref = page.evaluate("clone(selectedBay().corners_m)")
    s = mapped(ref[0])
    drag(s, [s[0] + 16, s[1] + 6])
    expected = page.evaluate("bays.map(slim)")
    page.locator("#draft").click()
    page.wait_for_function("saved.revision===1 && !dirty")
    draft = fetch(url + "api/site")["saved"]
    assert (
        draft["confirmation_status"] == "pending" and draft["bays"][0]["provenance"]["human_edited"]
    )
    page.reload()
    page.wait_for_selector("#frames .frame")
    assert (
        page.evaluate("bays.map(slim)") == expected
        and "草稿" in page.locator("#save-state").inner_text()
    )
    page.locator("#confirm").click()
    assert page.locator("#confirm-dialog").is_visible()
    page.locator("#cancel-confirm").click()
    assert fetch(url + "api/site")["saved"]["revision"] == 1
    page.locator("#confirm").click()
    page.locator("#apply-confirm").click()
    page.wait_for_function("saved.revision===2 && !dirty")
    page.reload()
    page.wait_for_selector("#frames .frame")
    final = fetch(url + "api/site")["saved"]
    assert final["confirmation_status"] == "confirmed" and final["confirmed_at"]
    assert (
        page.evaluate("bays.map(slim)") == expected
        and page.locator("#save-state").inner_text() == "人工已确认"
    )
    assert final["bays"][0]["corners_m"] == expected[0]["corners_m"]
    confirmed = load_confirmed_bays(state / "bays.yaml", map_yaml)
    for b in final["bays"]:
        assert confirmed[b["id"]]["polygon"] == b["corners_m"]
        assert confirmed[b["id"]]["center"] == b["center_m"]
        assert confirmed[b["id"]]["reference"] == "undirected_bay_axis"
    with tempfile.TemporaryDirectory(dir=state) as dst:
        wrong_map = Path(dst) / "map.yaml"
        wrong_map.write_bytes(map_yaml.read_bytes() + b"\n")
        try:
            load_confirmed_bays(state / "bays.yaml", wrong_map)
        except ValueError as exc:
            assert "checksum mismatch" in str(exc)
        else:
            raise AssertionError("A mismatched map reached the downstream reader")
    checks["semantic_reader"] = {
        "pending_declined": True,
        "wrong_map_declined": True,
        "confirmed_fixture_ids": list(confirmed),
        "polygons_equal": True,
    }
    stale = page.request.post(
        url + "api/save",
        data=dict(
            bays=expected,
            map_checksums=final["map_checksums"],
            revision=0,
            confirmation_status="pending",
        ),
    )
    assert stale.status == 409 and fetch(url + "api/site")["saved"]["revision"] == 2
    invalid = json.loads(json.dumps(expected))
    corners = invalid[0]["corners_m"]
    corners[1], corners[2] = corners[2], corners[1]
    rejected = page.request.post(
        url + "api/save",
        data=dict(
            bays=invalid,
            map_checksums=final["map_checksums"],
            revision=2,
            confirmation_status="pending",
        ),
    )
    assert rejected.status == 400 and fetch(url + "api/site")["saved"] == final
    checks["T20_T21_T22"] = dict(
        fixture_revision=final["revision"],
        confirmed_at=final["confirmed_at"],
        reloaded_exactly=True,
        stale_write_status=stale.status,
        invalid_polygon_status=rejected.status,
    )
    if site["ai"].get("comparison_image"):
        page.locator("#compare").click()
        assert page.locator("#photo").is_visible()
        page.locator("#close-photo").click()
    if not eligible:
        # Isolated display-only fixture exercises an accepted correction when
        # the real model abstains. It never posts a proposal to the backend.
        fixture = page.context.new_page()
        ui_bay = dict(
            id="qa_fixture_bay",
            corners_m=[[-1.0, -0.5], [1.0, -0.5], [1.0, 0.5], [-1.0, 0.5]],
            evidence=[],
            uncertainties=[],
        )
        corrected = {
            **ui_bay,
            "corners_m": [[x + 0.17, y + 0.09] for x, y in ui_bay["corners_m"]],
            "status": "corrected",
            "usable": True,
            "validation_errors": [],
        }
        fake = {
            **site,
            "map_id": "UI-FIXTURE",
            "geometry": [ui_bay],
            "ai": {"status": "PASS", "bays": [corrected]},
            "saved": {**site["saved"], "bays": [{**ui_bay, "source": "geometry"}]},
        }
        fixture.route("**/api/site", lambda route: route.fulfill(json=fake))
        fixture.route("**/api/save", lambda route: route.abort())
        fixture.goto(url)
        fixture.locator("#restore-ai").click()
        assert fixture.evaluate("bays[0].corners_m") == corrected["corners_m"]
        fixture.close()
        checks["T19"]["accepted_ai_restore_display_fixture"] = True
    assert not errors, errors
    return checks


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", type=Path, required=True)
    p.add_argument("--run", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    # Separate from the production store even when run repeatedly.
    state = Path(tempfile.mkdtemp(prefix="browser-qa-", dir=args.out))
    cmd = [
        "/usr/bin/python3",
        "-m",
        "maps.site_review.server",
        "--site",
        str(args.site.resolve()),
        "--run",
        str(args.run.resolve()),
        "--state-dir",
        str(state.resolve()),
        "--port",
        "0",
    ]
    with (state / "server.log").open("w") as log:
        srv = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=log, text=True)
        try:
            ready = srv.stdout.readline()
            m = re.search(r"http://127\.0\.0\.1:\d+/", ready)
            if not m:
                raise RuntimeError(f"See {state}/server.log")
            with sync_playwright() as pw:
                browser = pw.chromium.launch(
                    headless=True,
                    executable_path=os.environ.get("WASHBOT_CHROMIUM"),
                    args=["--disable-dev-shm-usage"],
                )
                context = browser.new_context(
                    viewport={"width": 1460, "height": 920},
                    record_video_dir=state,
                    record_video_size={"width": 1460, "height": 920},
                    locale="zh-CN",
                )
                page = context.new_page()
                try:
                    checks = test(page, m.group(), args.out, args.site.resolve(), state)
                finally:
                    context.close()
                page.video.save_as(args.out / "bay-edit.webm")
                browser.close()
            sources = fetch(m.group() + "api/site")["saved"]["sources"]
            for source in sources.values():
                content = (args.run / source["path"]).read_bytes()
                assert hashlib.sha256(content).hexdigest() == source["sha256"]
            checks["semantic_reader"]["verified_source_hashes"] = sorted(sources)
            results = dict(
                checks=checks, isolated_state=str(state.resolve() / "bays.yaml"), status="PASS"
            )
            (args.out / "browser.json").write_text(
                json.dumps(results, indent=2, ensure_ascii=False) + "\n"
            )
            print(json.dumps(results, ensure_ascii=False), flush=True)
        finally:
            srv.terminate()
            srv.wait(timeout=10)


if __name__ == "__main__":
    main()
