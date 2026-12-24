"""Optional Cycles backend on a scheduler-allocated accelerator."""

import os


def configure(b, scene):
    request = os.getenv("MILLI_CYCLES_DEVICE", "CPU").upper()
    if request == "CPU":
        scene.cycles.device = "CPU"
        return request
    if request not in ("OPTIX", "CUDA", "AUTO"):
        raise ValueError(request)
    if not os.environ.get("CUDA_VISIBLE_DEVICES", "").strip() or os.environ[
        "CUDA_VISIBLE_DEVICES"
    ] in ("-1", "NoDevFiles"):
        raise RuntimeError("Only enable an accelerator in an assigned GPU job.")
    prefs = b.context.preferences.addons["cycles"].preferences
    for api in ("OPTIX", "CUDA") if request == "AUTO" else (request,):
        try:
            prefs.compute_device_type = api
            prefs.refresh_devices()
        except (TypeError, ValueError, RuntimeError):
            continue
        found = []
        for dev in prefs.devices:
            dev.use = dev.type == api
            if dev.use:
                found.append(dev.name)
        if found:
            print(api, found, flush=True)
            scene.cycles.device = "GPU"
            return api
    raise RuntimeError(f"No assigned renderer for {request}")
