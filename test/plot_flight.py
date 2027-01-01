"""Compare a FactorMPC SITL CSV run with its original ENU trajectory."""
import argparse
import csv
from pathlib import Path

import numpy as np
from reference_interval import FIXED_SHIFT_S, reference_path

ROOT = Path(__file__).resolve().parents[1]
REF = dict(color='#1261ad', lw=2.1, ls='--', label='Reference')
FLIGHT = dict(color='#d24a20', lw=1.55, label='Flight estimate')


def latest():
    logs = ROOT.parents[1] / 'log'
    for path in sorted(logs.glob('sitl-*'), key=lambda p: p.stat().st_mtime, reverse=True):
        if all((path / name).is_file() for name in ('csv_track.csv', 'source.txt')):
            return path
    raise ValueError(f'No CSV flight with position data in {logs}')


def load(run, source):
    with (run / 'csv_track.csv').open() as stream:
        rows = [r for r in csv.DictReader(stream) if r['phase'] == 'csv']
    if len(rows) < 2:
        raise ValueError('No CSV playback samples in this run')
    track = np.array([[float(row[k]) for k in
                       ('unix', 't_s', 'rx', 'ry', 'rz', 'x', 'y', 'z')] for row in rows])
    unix, t = track[:, 0], track[:, 1]
    if np.any(np.diff(unix) <= 0):
        raise ValueError('Flight timestamps must increase')
    data = {'Position': (t, track[:, 2:5], t, track[:, 5:8])}
    path = next((run / name for name in ('dfbc.csv', 'mpc.csv') if (run / name).is_file()), None)
    if path is None:
        print('No controller telemetry. Only trajectory and position are available.')
        return data
    telemetry = np.genfromtxt(path, delimiter=',', names=True, ndmin=1)
    # Compare reference(t) with telemetry(t + delay), including the post-playback tail.
    aligned = telemetry['unix'] - FIXED_SHIFT_S
    overlap = (aligned >= unix[0]) & (aligned <= unix[-1])
    telemetry = telemetry[overlap]
    if len(telemetry) < 2:
        raise ValueError('No overlapping controller telemetry during CSV playback')
    # Map wall time to the CSV clock, including negative history timestamps.
    tm = np.interp(aligned[overlap], unix, t)
    ref = np.genfromtxt(source, delimiter=',', names=True, ndmin=1, dtype=None, encoding='utf8')
    mask = ref['t_s'] <= t[-1] + 1e-6

    def columns(data, names):
        return np.column_stack([data[name] for name in names.split()])

    angles = 'roll pitch yaw'
    target = columns(ref, angles)
    if ref['phase'][0] == 'transition':
        # The heading command can differ from Euler yaw during a banked turn.
        from scipy.spatial.transform import Rotation
        target = Rotation.from_quat(columns(ref, 'qx qy qz qw')).as_euler('xyz')
    target = np.unwrap(target, axis=0)
    actual = np.unwrap(columns(telemetry, angles), axis=0)
    # Put equivalent angles on the same 360-degree branch at the first measurement.
    initial = [np.interp(tm[0], ref['t_s'], a) for a in target.T]
    actual += 2*np.pi * np.round((initial - actual[0]) / (2*np.pi))
    return {
        **data,
        'Velocity': (ref['t_s'][mask], columns(ref, 'vx vy vz')[mask], tm, columns(telemetry, 'vx vy vz')),
        'Orientation': (ref['t_s'][mask], np.degrees(target[mask]), tm, np.degrees(actual)),
    }


def plot(data, title, output, show):
    import matplotlib
    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    output.mkdir(parents=True, exist_ok=True)
    axes_xyz = ('X east', 'Y north', 'Z up')
    fig = plt.figure(figsize=(11, 5.5), layout='constrained')
    fig.suptitle(f'{title}   /   Trajectory', weight='bold')
    space = fig.add_subplot(121, projection='3d')
    plan = fig.add_subplot(122)
    _, goal, _, flight = data['Position']
    for points, style in ((flight, FLIGHT), (goal, REF)):
        space.plot(*points.T, **style)
        plan.plot(*points[:, :2].T, **style)
    for ax in (space, plan):
        ax.set(xlabel='East (m)', ylabel='North (m)')
    space.set_title('3D view  ·  Height in metres', fontsize=10)
    space.locator_params(axis='z', nbins=3)
    space.tick_params(labelsize=8)
    space.view_init(elev=28, azim=-55)
    space.set_box_aspect(np.maximum(np.ptp(np.vstack((goal, flight)), axis=0), .5), zoom=.83)
    plan.set_aspect('equal', adjustable='box')
    plan.grid(alpha=.25)
    plan.legend(frameon=False)
    fig.savefig(output / 'trajectory.png', dpi=160)

    for name, labels, unit in [('Position', axes_xyz, 'm'), ('Velocity', axes_xyz, 'm/s'),
                               ('Orientation', ('Roll', 'Pitch', 'Yaw'), '°')]:
        if name not in data:
            continue
        tr, target, tf, measured = data[name]
        fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 7), layout='constrained')
        fig.suptitle(f'{title}   /   {name}', weight='bold')
        style = FLIGHT if name == 'Position' else dict(
            FLIGHT, label=f'Flight estimate (−{FIXED_SHIFT_S * 1000:.0f} ms)')
        for i, ax in enumerate(axes):
            ax.plot(tf, measured[:, i], **style)
            ax.plot(tr, target[:, i], **REF)
            ax.set_ylabel(f'{labels[i]} ({unit})')
            ax.grid(alpha=.22)
            ax.spines[['top', 'right']].set_visible(False)
            if tr[0] < 0 < tr[-1]:
                ax.axvline(0, color='0.5', lw=.8)
        axes[0].legend(ncol=2, frameon=False, loc='lower right', bbox_to_anchor=(1, 1))
        axes[-1].set_xlabel('CSV time (s)')
        fig.savefig(output / f'{name.lower()}.png', dpi=160)
    if show:
        plt.show()
    plt.close('all')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', nargs='?', type=Path, help='SITL directory (default: latest CSV run)')
    parser.add_argument('--source', type=Path, help='Original reference CSV if stored elsewhere')
    parser.add_argument('--output', type=Path, help='Image folder (default: RUN/plots)')
    parser.add_argument('--show', action='store_true', help='Also open interactive Matplotlib windows')
    args = parser.parse_args()
    try:
        run = args.run or latest()
        source = args.source or reference_path(run)
        output = args.output or run / 'plots'
        plot(load(run, source), source.stem, output, args.show)
        print(output.resolve())
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
