"""Start the suite: python -m radar_sar_suite"""

import argparse

from .server import serve

ap = argparse.ArgumentParser(prog="python -m radar_sar_suite", description="Radar SAR Suite")
ap.add_argument("--port", type=int, default=8765)
ap.add_argument("--no-browser", action="store_true", help="do not open a browser tab")
a = ap.parse_args()
serve(a.port, not a.no_browser)
