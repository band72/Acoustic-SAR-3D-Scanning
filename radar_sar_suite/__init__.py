"""Radar SAR Suite: plan, read and image slider scans from an AWR2243 radar."""

import os
import sys

# The suite runs its own threads; nested ones inside numpy only get in the way
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(os.path.join(ROOT, "code", "python"))  # radar_range.py, the shared capture reader
