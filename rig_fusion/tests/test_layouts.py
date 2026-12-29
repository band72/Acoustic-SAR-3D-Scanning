"""Every feature, in a real browser, on a phone, a tablet and a desktop. Needs Playwright and Chrome."""

import contextlib
import json
import re
import shutil

import pytest

from test_program import serve, wait_for  # noqa: F401

sync = pytest.importorskip("playwright.sync_api")
CHROME = shutil.which("google-chrome") or shutil.which("chromium")
SCREENS = {
    "small-phone": (320, 568, True),
    "phone": (390, 844, True),
    "small-phone-sideways": (568, 320, True),
    "phone-sideways": (844, 390, True),
    "tablet": (768, 1024, True),
    "tablet-sideways": (1024, 768, True),
    "laptop": (1280, 720, False),
    "desktop": (1920, 1080, False),
}
SIZES = """() => {
  const seen = e => e.checkVisibility() && e.getBoundingClientRect().width > 0, all = [...document.querySelectorAll('button,.button,select,input:not([type=file])')].filter(seen);
  return {
    wide: document.documentElement.scrollWidth - innerWidth,
    small: all.filter(e => e.getBoundingClientRect().height < (innerHeight < 500 ? 35 : 43)).map(e => e.id || e.textContent),
    text: [...document.querySelectorAll('input:not([type=file]),select')].filter(seen).filter(e => parseFloat(getComputedStyle(e).fontSize) < 16).map(e => e.id),
    out: all.filter(e => { const r = e.getBoundingClientRect(); return r.left < -1 || r.right > innerWidth + 1; }).map(e => e.id || e.textContent),
    over: (() => { const s = document.querySelector('#state').getBoundingClientRect(), w = document.querySelector('#which').getBoundingClientRect(); return w.width > 0 && s.right > w.left && s.left < w.right && s.bottom > w.top && s.top < w.bottom; })(),
    cut: [...document.querySelectorAll('button,.button,dt,dd,h1,h2,#state')].filter(seen).filter(e => e.scrollWidth > e.clientWidth + 1).map(e => e.id || e.textContent),
  };
}"""


@pytest.fixture(scope="module")
def browser():
    with sync.sync_playwright() as p:
        try:
            b = p.chromium.launch(executable_path=CHROME)
        except sync.Error as e:
            pytest.skip(f"No browser: {e.message.splitlines()[0]}")
        yield b
        b.close()


@contextlib.contextmanager
def device(name, browser, client, request):
    """The page on one kind of device, after signing in. Gives the page, how to press things, and a layout check."""
    width, height, touch = SCREENS[name]
    context = browser.new_context(
        viewport={"width": width, "height": height},
        has_touch=touch,
        is_mobile=touch,
        device_scale_factor=2 if touch else 1,
    )
    page = context.new_page()
    page.set_default_timeout(10000)
    problems = []
    page.on("pageerror", lambda e: problems.append(str(e)))
    press = (lambda where: page.locator(where).tap()) if touch else (lambda where: page.locator(where).click())

    def fits(where):
        # Phones and computers use different fonts, so check a wide one as well as this computer's own.
        for font in ("'DejaVu Sans', Verdana", ""):
            page.evaluate("font => { document.body.style.fontFamily = font; }", font)
            got = page.evaluate(SIZES)
            if not touch:
                got["small"] = []
            assert got == {"wide": 0, "small": [], "text": [], "out": [], "over": False, "cut": []}, (where, font)
        if folder := request.config.getoption("--pictures"):
            page.screenshot(path=f"{folder}/{name}-{where}.png")

    page.goto(f"http://127.0.0.1:{client.port}/")
    page.fill("#code", "wrong")
    press("#login button")
    wait_for(lambda: page.evaluate("document.querySelector('#login-error').textContent"))
    page.fill("#code", client.code)
    fits("code")
    press("#login button")
    page.wait_for_selector("#app", state="visible")
    yield page, press, fits
    assert problems == []
    context.close()


@pytest.mark.parametrize("name", SCREENS)
def test_every_feature_on(name, browser, serve, tmp_path, demo_lines, request):  # noqa: F811
    width, height, touch = SCREENS[name]
    with device(name, browser, serve("--host", "0.0.0.0"), request) as (page, press, fits):
        # Run the demo and watch it
        press("#tab-drives")
        fits("drives")
        page.select_option("#speed", "0")
        press("[aria-label='Run demo']")
        wait_for(lambda: page.evaluate("document.querySelector('#state').textContent.includes('finished')"))
        wait_for(
            lambda: page.evaluate("document.querySelector('#found').textContent.includes('Average error, finished')")
        )
        assert "Demo" not in page.inner_text("#state") and "cm" in page.inner_text("#now")
        ink = "() => { const c = document.querySelector('#canvas'), q = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let n = 0; for (let i = 3; i < q.length; i += 4) n += q[i] > 0; return n / (q.length / 4); }"
        wait_for(lambda: page.evaluate(ink) > 0.005)
        box = page.locator("#map").bounding_box()
        assert box["height"] >= 180 and box["width"] >= 260
        fits("map")

        # The map: buttons, dragging, and two fingers
        look = "JSON.stringify([view.x, view.y, view.k])"
        seen = [page.evaluate(look)]
        for button in ("#in", "#out", "#follow", "#fit", "[data-layer=live]", "[data-layer=dots]"):
            press(button)
        press("#in")
        seen.append(page.evaluate(look))
        x, y = box["x"] + box["width"] / 2, box["y"] + box["height"] / 2
        if touch:
            cdp = page.context.new_cdp_session(page)
            spots = lambda gap: [{"x": x - gap, "y": y, "id": 1}, {"x": x + gap, "y": y, "id": 2}]  # noqa: E731
            cdp.send("Input.dispatchTouchEvent", {"type": "touchStart", "touchPoints": spots(20)})
            for gap in (30, 45, 60):
                cdp.send("Input.dispatchTouchEvent", {"type": "touchMove", "touchPoints": spots(gap)})
            cdp.send("Input.dispatchTouchEvent", {"type": "touchEnd", "touchPoints": []})
            wait_for(lambda: json.loads(page.evaluate(look))[2] > 2 * json.loads(seen[1])[2])
        else:
            page.mouse.move(x, y)
            page.mouse.down()
            page.mouse.move(x + 60, y + 20, steps=3)
            page.mouse.up()
            page.mouse.wheel(0, -300)
            wait_for(lambda: json.loads(page.evaluate(look))[2] > json.loads(seen[1])[2])
        assert page.evaluate(look) not in seen

        # Results
        with page.expect_download() as got:
            press("#save-path")
        assert got.value.suggested_filename == "demo-path.csv" and got.value.path().read_text().startswith("t_s,x_cm")
        assert "Average error, finished" in page.inner_text("#found")

        # Add a drive, check it, change a setting
        press("#tab-drives")
        file = tmp_path / "my drive.jsonl"
        file.write_text("\n".join(demo_lines[:20] + demo_lines[22:]) + "\n")
        page.set_input_files("#file", file)
        page.wait_for_selector("[aria-label='Run my drive.jsonl']")
        page.set_input_files("#file", file)
        wait_for(lambda: page.evaluate("document.querySelector('#notice').textContent.includes('already')"))
        fits("added")
        press("#tab-check")
        page.select_option("#check-drive", "my drive.jsonl")
        press("#check-go")
        page.wait_for_selector("#check-result li")
        assert "2 frames are missing" in page.inner_text("#check-result")
        fits("check")
        press("#tab-settings")
        page.fill("#set-rtk_cm", "3")
        fits("settings")
        press("#form button.main")
        wait_for(
            lambda: re.search(
                r"rtk_cm = 3",
                (tmp_path / "data/settings.toml").read_text() if (tmp_path / "data/settings.toml").exists() else "",
            )
        )
        press("#defaults")
        assert page.input_value("#set-rtk_cm") == "1.4"

        # Turning the device keeps everything in reach
        page.set_viewport_size({"width": height, "height": width})
        page.wait_for_timeout(100)
        assert page.evaluate(SIZES)["wide"] == 0
        press("#tab-check")
        assert page.locator("#check-go").is_visible()


@pytest.mark.parametrize("name", SCREENS)
def test_a_drive_is_recorded_on(name, browser, serve, sensor_drive, request):  # noqa: F811
    """The sensors are played from a raw recording. Everything else is as on a real drive."""
    client = serve("--host", "0.0.0.0", "--sensors", sensor_drive)
    with device(name, browser, client, request) as (page, press, fits):
        text = lambda where: page.evaluate("w => document.querySelector(w).textContent", where)  # noqa: E731
        press("#tab-drives")
        wait_for(lambda: page.locator("#record").is_enabled())
        fits("before")
        press("#record")
        wait_for(lambda: re.search(r"\d+ frames.*disk has room", text("#record-note")))
        wait_for(lambda: text("#sensors").count("✓") == 5)
        fits("recording")
        assert text("#record") == "Stop recording" and "✗" not in text("#sensors")
        if page.locator("#tab-map").is_visible():  # wide screens always show the map
            press("#tab-map")
        wait_for(lambda: "cm" in text("#now"))
        fits("live")
        press("#tab-drives")
        press("#record")
        wait_for(lambda: text("#record") == "Start recording")
        wait_for(lambda: page.locator("#list li").count() == 2)  # the demo and the new drive
        fits("recorded")
        assert text("#record-note") == "" and "✗" not in text("#sensors")
