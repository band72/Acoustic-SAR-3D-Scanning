"""Programs for the rig's sensors. They turn raw radar, camera, IMU and RTK data into the rig-log format."""

import os

for _name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):  # each sensor has its own process
    os.environ.setdefault(_name, "1")
