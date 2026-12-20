"""Post-run inspection only. Never add the metrology view to agent observations."""
import numpy as np
from .capture import matrix


def mount(config, underside=False):
    # Fixed to the jig, looking in from its free edge. No part tracking.
    target = config.world(np.array([0., 0., -2.] if underside else [-2., 0., 2.6]))
    centre = config.world(np.array([55., -23., -17.] if underside else [85., -42., 52.]))
    back = centre-target
    back /= np.linalg.norm(back)
    right = np.cross([0., 0., 1.], back)
    right /= np.linalg.norm(right)
    return matrix(centre*.001, np.column_stack((right, np.cross(back, right), back)))


def macro(s, eye, underside=False):
    """A fixed pinhole view, 36 mm wide reference sensor, 120 mm lens."""
    d = s.d
    focal = 640.*120./36.
    request = dict(camera='fixture_review', K=[focal, focal, 319.5, 239.5], mount=mount(s.c, underside),
                   transforms={n: matrix(d.body(n).xpos, d.body(n).xmat) for n in eye.names},
                   seq=eye.order)
    request['transforms']['cable'] = eye.plug
    return eye._frame(request), request['mount'], request['K']


def capture(s, trace, folder, shots, width, samples, threads):
    """Render recorded physics states on a separate station in a replay process."""
    from dataclasses import asdict
    from hashlib import sha256
    import json
    import mujoco as mj
    from PIL import Image
    from visual_profile import stamp
    from .capture import eye, render, cams

    if width < 320 or width % 4 or min(samples, threads) < 1:
        raise ValueError('Use a multiple of 4 >= 320 and positive samples and threads')
    selected = {}
    for shot in shots:
        view, phase = shot.split('-', 1)
        if view not in ('macro', 'underside', 'head', 'left_wrist', 'right_wrist'):
            raise ValueError(f'Unknown camera {view}')
        # First guard response is a contact, the last probe may be in free space.
        if phase == 'contact':
            ix = np.flatnonzero((np.linalg.norm(trace['reaction_N'], axis=1) >= .025)
                                & np.isin(trace['phase'], ['probe', 'insert', 'seat']))
        else:
            ix = np.flatnonzero(trace['phase'] == phase)
        if not len(ix):
            raise ValueError(f'No recorded {phase} frame for this trial')
        selected[shot] = view, int(ix[0] if phase == 'contact' else ix[-1])
    folder.mkdir(parents=True, exist_ok=False)
    sensor = eye(s, width, samples, threads)
    try:
        meta = dict(profile=stamp(), width=width, height=width*3//4, samples=samples,
                    model=asdict(s.c), board=sensor.board, frames={})
        for shot, (view, index) in selected.items():
            q = trace['qpos'][index]
            s.d.qpos[:] = q
            mj.mj_forward(s.m, s.d)
            if view in ('macro', 'underside'):
                rgb, pose, K = macro(s, sensor, view == 'underside')
            else:
                rgb = render(s, sensor, view)
                cam = s.d.camera(view)
                pose, K = matrix(cam.xpos, cam.xmat), cams[view]['K']
            path = folder / f'{shot}.png'
            Image.fromarray(rgb).save(path)
            meta['frames'][shot] = dict(
                index=index, phase=str(trace['phase'][index]), time_s=float(trace['time_s'][index]),
                camera=view, robot_view=view in cams, K_640=K, world_from_camera_mm=pose,
                qpos_sha256=sha256(q.tobytes()).hexdigest(), png_sha256=sha256(path.read_bytes()).hexdigest(),
                projection_error_px=sensor.last['projection'])
            print(path, flush=True)
        (folder/'frames.json').write_text(json.dumps(meta, indent=2, allow_nan=False)+'\n')
    finally:
        sensor.close()
