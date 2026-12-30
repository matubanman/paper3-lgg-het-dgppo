"""Render fig1_classic_technical.html to 3200x1800 PNG and vector PDF via Playwright."""

from __future__ import annotations

from pathlib import Path
from playwright.sync_api import sync_playwright

import sys

REV = sys.argv[1] if len(sys.argv) > 1 else "r1"
HERE = Path(__file__).resolve().parent
HTML_PATH = HERE / "fig1_classic_technical.html"
PNG_OUT = HERE / f"fig1_classic_technical_{REV}.png"
PDF_OUT = HERE / f"fig1_classic_technical_{REV}.pdf"

CHROME_CANDIDATES = [
    Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe"),
    Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"),
]


def main() -> None:
    exe = next((str(p) for p in CHROME_CANDIDATES if p.is_file()), None)
    with sync_playwright() as p:
        launch_kwargs = {"headless": True}
        if exe:
            launch_kwargs["executable_path"] = exe
        browser = p.chromium.launch(**launch_kwargs)
        context = browser.new_context(
            viewport={"width": 1600, "height": 900},
            device_scale_factor=2.0,
        )
        page = context.new_page()
        page.goto(HTML_PATH.as_uri(), wait_until="networkidle")
        page.wait_for_timeout(150)
        page.screenshot(path=str(PNG_OUT), full_page=False, omit_background=False)
        page.pdf(
            path=str(PDF_OUT),
            width="1600px",
            height="900px",
            print_background=True,
            margin={"top": "0px", "right": "0px", "bottom": "0px", "left": "0px"},
        )
        browser.close()
    print("Rendered:", PNG_OUT)
    print("Rendered:", PDF_OUT)


if __name__ == "__main__":
    main()
