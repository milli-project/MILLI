"""Configure CPU affinity before loading Blender and tracing libraries."""

import faulthandler
import os

faulthandler.enable()
# Keep geometry preprocessing in its Slurm CPU allocation as well.
if hasattr(os, "sched_getaffinity"):
    allowed = sorted(os.sched_getaffinity(0))
    num = max(1, int(os.environ.get("THREADS", "6")))
    offset = int(os.environ.get("FIRST_CORE", "0"))
    os.sched_setaffinity(
        0, [allowed[(offset + i) % len(allowed)] for i in range(min(len(allowed), num))]
    )
