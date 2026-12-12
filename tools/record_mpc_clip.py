"""Record the README clip of the sphere demo (docs/mpc.md, issues #38, #52) from a saved run.

    python examples/mpc_sphere.py [--robot fr3] --out run.json
    python tools/record_mpc_clip.py run.json <out_dir>

It steps examples/mpc_sphere_view.py's viewer through the run frame by frame (real time), screenshots each
frame in headless Chrome (Playwright) once it has rendered, and encodes the frames with their own
durations as <out_dir>/mpc_sphere.webp (animated, 1920 px wide, looping) and <out_dir>/mpc_sphere.jpg
(the first decision's futures, for readers who prefer reduced motion); an FR3 run's are
mpc_sphere_fr3.webp and mpc_sphere_fr3.jpg. The clip does not depend on how fast
this machine runs. Needs the viewer extra, Playwright for Python with Google Chrome, and libwebp's
img2webp. Rendering only: every frame comes from the run's log and traces.
"""

import subprocess
import sys
import tempfile
import time
from pathlib import Path

from PIL import Image
from playwright.sync_api import sync_playwright

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples"))
import mpc_sphere_view as view  # noqa: E402

SIZE, SCALE = (1280, 720), 2  # viewport (CSS pixels) and device pixel ratio: 2560 x 1440 frames
WIDTH = 1920
SETTLE_MS = 150  # after each change, before its screenshot
QUALITY, KMAX = 70, 8


def main():
    run, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    log, arrays = view.load(run)
    robot = log.get("robot", "panda")
    player = view.Player({robot: (log, arrays)}, 0)
    stem = "mpc_sphere" if robot == "panda" else f"mpc_sphere_{robot}"
    url = player.open()
    with tempfile.TemporaryDirectory() as tmp, sync_playwright() as p:
        tmp = Path(tmp)
        browser = p.chromium.launch(channel="chrome",
                                    args=["--enable-gpu", "--ignore-gpu-blocklist"])
        page = browser.new_page(viewport={"width": SIZE[0], "height": SIZE[1]},
                                device_scale_factor=SCALE)
        page.goto(url)
        time.sleep(6.0)  # the scene loads and the control panel finishes opening
        frames, total, still = [], 0.0, None
        first = view.shown_at(player.log["decisions"][0])
        for k, hold in enumerate(player.frames()):
            page.wait_for_timeout(SETTLE_MS)
            page.screenshot(path=str(tmp / f"{k:04d}.png"))
            frames.append((tmp / f"{k:04d}.png", hold))
            if still is None and total * 1000 >= first:  # the first decision's futures shown
                still = len(frames) - 1
            total += hold
        browser.close()
        args = ["img2webp", "-loop", "0", "-lossy", "-q", str(QUALITY), "-m", "6",
                "-kmax", str(KMAX)]
        for path, hold in frames:  # scaled once, with each frame's own duration
            small = path.with_suffix(".small.png")
            with Image.open(path) as im:
                im.resize((WIDTH, round(WIDTH * im.height / im.width)), Image.LANCZOS).save(small)
            args += ["-d", str(round(hold * 1000)), str(small)]
        subprocess.run(args + ["-o", str(out / f"{stem}.webp")], check=True,
                       capture_output=True)
        Image.open(frames[still or 0][0].with_suffix(".small.png")).convert("RGB").save(
            out / f"{stem}.jpg", quality=85)
    print(f"{k + 1} frames, {total:.1f} s")
    for f in (f"{stem}.webp", f"{stem}.jpg"):
        print(f"{f}: {(out / f).stat().st_size / 1024:.0f} KiB")


if __name__ == "__main__":
    main()
