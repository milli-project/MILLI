"""AC-One ICSP micro-registration experiment, deterministic verification and offline optics."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim

VERSION = 'icsp-guarded-1'


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def save(path, trial, outcome, settings):
    path.mkdir(parents=True, exist_ok=False)
    report = trial.result(outcome)
    file = path/'trace.npz'
    np.savez_compressed(file, **trial.arrays())
    report.update(version=VERSION, settings=settings, mujoco=mj.__version__,
                  trace_sha256=digest(file), control_period_s=trial.period)
    (path/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(path, outcome, 'success', report['success'], 'peak N', report['load']['peak_N'],
          'failed gates', report['audit']['fails'], flush=True)


def load(path):
    info = json.loads((path/'report.json').read_text())
    file = path/'trace.npz'
    if info['version'] != VERSION or digest(file) != info['trace_sha256']:
        raise ValueError('Incompatible experiment or trace digest mismatch')
    return info, np.load(file, allow_pickle=False)


def compare(first, second):
    """Check paired interventions before reporting any changes in loads."""
    a, left = load(first)
    with left:
        b, right = load(second)
        with right:
            x, y = [dict(feed_scale=1) | r['settings'] for r in (a, b)]
            diff = [k for k in x.keys() | y.keys() if x.get(k) != y.get(k)]
            if len(diff) != 1 or diff[0] not in ('feed_scale', 'retries'):
                raise ValueError('Change only the retry budget or feed duration in a pair')
            for key in ('model_sha256', 'control_period_s', 'mujoco'):
                if a[key] != b[key]:
                    raise ValueError(f'Different {key} in paired records')
            n = min(len(left['ctrl']), len(right['ctrl']))
            changed = np.flatnonzero((left['ctrl'][:n] != right['ctrl'][:n]).any(axis=1))
            prefix = int(changed[0]) if len(changed) else n
            if prefix < 2:
                raise ValueError('Trials did not share a pickup')
            for key in ('qpos', 'reaction_N', 'time_s'):
                np.testing.assert_array_equal(left[key][:prefix], right[key][:prefix])
            count = round((prefix-1)*a['control_period_s']/a['audit']['dt'])
            np.testing.assert_array_equal(left['pin_N'][:count], right['pin_N'][:count])
    key = diff[0]
    return dict(changed=key, values=[x[key], y[key]], shared_physics_ticks=count,
                success=[r['success'] for r in (a, b)],
                peak_N=[r['load']['peak_N'] for r in (a, b)],
                normal_impulse_mNs=[r['load']['normal_impulse_mNs'] for r in (a, b)],
                failed_gates=[r['audit']['fails'] for r in (a, b)])


def verify(info, data):
    """Rebuild from nominal settings. Only commands enter the integration loop."""
    from throughhole.guarded import Trial, fixture, reaction
    settings = dict(info['settings'])
    settings.pop('yaw_deg')
    settings.pop('retries')
    settings.pop('feed_scale', None)
    trial = Trial(*fixture(**settings))
    s = trial.s
    if sha256(s.xml.encode()).hexdigest() != info['model_sha256']:
        raise ValueError('Incompatible model')
    ctrl, qpos, forces, phases = (data[key] for key in ('ctrl', 'qpos', 'reaction_N', 'phase'))
    if not 1 < len(ctrl) == len(qpos) == len(forces) == len(phases) <= 15001:
        raise ValueError('Invalid trajectory length')
    np.testing.assert_array_equal(qpos[0], s.d.qpos)
    np.testing.assert_array_equal(ctrl[0], s.d.ctrl)
    for i in range(1, len(ctrl)):
        s.d.ctrl[:] = ctrl[i]
        end = trial.cursor+trial.ticks
        trial.meter.interval(trial.raw[trial.cursor:end])
        trial.cursor = end
        force = reaction(s, trial.board, trial.ref.R)
        if not np.array_equal(s.d.qpos, qpos[i]) or not np.array_equal(force, forces[i]):
            raise ValueError(f'Replay diverged at control tick {i}')
        trial.frames.append((phases[i], s.d.qpos.copy(), s.d.ctrl.copy(), force))
    np.testing.assert_array_equal(data['pin_N'], trial.raw[:trial.cursor, 10:16])
    np.testing.assert_array_equal(data['time_s'], np.arange(len(ctrl))*trial.period)
    replay = trial.result(info['outcome'])
    for key in ('audit', 'geometry', 'checks', 'load', 'success', 'withdrawal_lift_um'):
        if replay[key] != info[key]:
            raise ValueError(f'Replay result differs for {key}')
    print(f"{len(ctrl)-1} commands, {trial.cursor} physics ticks, exact state and load replay")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='command', required=True)
    run = sub.add_parser('run', help='Run a continuous physical pickup and insertion')
    run.add_argument('folder', type=Path)
    run.add_argument('--offset-um', nargs=2, type=float, default=(60., 0.), metavar=('X', 'Y'))
    run.add_argument('--variant', choices=('limit', 'tight', 'nominal', 'roomy', 'bent', 'missing'),
                     default='nominal')
    run.add_argument('--step-us', type=float, choices=(50., 25., 12.5), default=25.)
    run.add_argument('--feed-scale', type=int, choices=(1, 2), default=1,
                     help='Duration multiplier for insertion and seating after the probe')
    run.add_argument('--yaw-deg', type=float, default=0.)
    run.add_argument('--retries', type=int, choices=(0, 1, 2), default=2)
    sub.add_parser('verify', help='Replay commands and recompute loads and grade').add_argument('folder', type=Path)
    pair = sub.add_parser('compare', help='Audit matched runs with one control variable changed')
    pair.add_argument('first', type=Path)
    pair.add_argument('second', type=Path)
    review = sub.add_parser('render', help='Render recorded states only, without a live controller')
    review.add_argument('folder', type=Path)
    review.add_argument('out', type=Path)
    review.add_argument('--width', type=int, default=1024)
    review.add_argument('--samples', type=int, default=24)
    review.add_argument('--threads', type=int, default=5)
    review.add_argument('--shots', nargs='+', default=['left_wrist-probe', 'macro-probe', 'macro-verify'])
    args = p.parse_args()
    if args.command == 'compare':
        print(json.dumps(compare(args.first, args.second), indent=2, allow_nan=False))
        return
    folder = args.folder.resolve()
    if args.command == 'render':
        dest = args.out.resolve()
        os.environ.setdefault('MILLI_VISUAL_PROFILE', 'realistic')
    with milli_sim.session():
        if args.command == 'run':
            from throughhole.guarded import Trial, fixture
            if folder.exists():
                raise FileExistsError(folder)
            exp = dict(dx_um=args.offset_um[0], dy_um=args.offset_um[1],
                       variant=args.variant, step_us=args.step_us)
            trial = Trial(*fixture(**exp))
            control = dict(retries=args.retries, yaw_deg=args.yaw_deg, feed_scale=args.feed_scale)
            outcome = trial.run(**control)
            save(folder, trial, outcome, {**exp, **control})
            return
        info, data = load(folder)
        with data:
            if args.command == 'verify':
                verify(info, data)
            else:
                from throughhole.model import Config, Station
                from throughhole.review import capture
                s = Station(Config(**info['model']))
                if sha256(s.xml.encode()).hexdigest() != info['model_sha256']:
                    raise ValueError('Incompatible optical replay model')
                capture(s, data, dest, args.shots, args.width, args.samples, args.threads)


if __name__ == '__main__':
    main()
