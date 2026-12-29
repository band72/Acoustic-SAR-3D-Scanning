"""Finds a vehicle's path from radar, camera, IMU and RTK readings."""

import os

# Many small matrix products: threads only get in each other's way. This must be set before numpy loads.
for _name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_name, "1")

__version__ = "0.1.0"
