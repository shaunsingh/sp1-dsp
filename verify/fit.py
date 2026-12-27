import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.signal import sosfreqz

from oracle import rbj_f64
from match import K, compiled, gain, spectrum

REPO = Path(__file__).resolve().parent.parent
PREAMP_DB = -4
# a light layer of micropore tape already takes part of the treble
SHELF_DB = -4.3
# a peaking band any closer to the shelf only pulls against it
PEAK_HZ = 4650
# zone, oe, harman: one gras rig, no curve crosses rigs or form factors
# above 6 khz no curve is followed: gras and 5128 rigs agree on a broad excess, not on its peaks
# the broad cut makes pink noise quieter than speech, no preset can hold both at the bypass level
PRESETS = [('dyson-neutral', 'ief neutral 2023'), ('dyson-harman', 'harman oe 2018'),
           ('dyson-daybreak', 'physical crinear daybreak 1:1 (dual-rig 20 hz..16 khz)'),
           ('dyson-preference', 'over-ear meta preference (ls 40 +1.25, flat 200-500 hz, 3/4.7 khz presence, 7.45 khz notch matching daybreak 7.0 khz peak, -3.00 db 8.5 khz shelf)')]
KINDS = ['', 'pk', 'ls', 'hs']


def dual_rig_consensus(zone_gras, oe_gras, sg_5128, res_5128_enh, df_5128):
    """mode-matched enhanced+anc consensus: gras+sg below 4.5 khz, dual-lab 5128 above 4.5 khz"""
    delta_gras = norm(zone_gras - oe_gras)
    delta_sg = norm(sg_5128 - df_5128)
    delta_res = norm(res_5128_enh - df_5128)
    delta_5128 = norm(0.5 * (delta_sg + delta_res))
    w_hi = np.clip((np.log2(f) - np.log2(3800)) / (np.log2(5200) - np.log2(3800)), 0.0, 1.0)
    w_hi = 0.5 - 0.5 * np.cos(np.pi * w_hi)
    return norm((1.0 - w_hi) * 0.5 * (delta_gras + delta_sg) + w_hi * delta_5128)


def daybreak_target_delta(daybreak_l, daybreak_r, jm1_5128):
    """physical crinear daybreak 5128 average with 1/12-oct smoothing above 4 khz minus jm-1"""
    raw = norm(0.5 * (daybreak_l + daybreak_r))
    bins_per_oct = (len(f) - 1) / np.log2(f[-1] / f[0])
    sm = gaussian_filter1d(raw, (1.0 / 12.0 * bins_per_oct) / 2.35482)
    w_sm = np.clip((np.log2(f) - np.log2(3500)) / (np.log2(4500) - np.log2(3500)), 0.0, 1.0)
    return norm((1.0 - w_sm) * raw + w_sm * sm - jm1_5128)


def render(presets):
    blocks = []
    for key, preamp, bands in presets:
        rows = [f'({kind} {hz:.0f} {gain:.10g} {q:.10g})' for kind, hz, gain, q in bands]
        blocks.append(f':{key}\n   (peq {preamp} [' + ('\n' + ' ' * 12).join(rows) + '])')
    return '(local presets\n  {' + '\n\n   '.join(blocks) + '})'


def replace_presets_block(old, rendered):
    start = old.find('(local presets')
    if start < 0:
        raise ValueError('could not locate (local presets ...) block in target file')
    depth = 0
    in_comment = False
    for i in range(start, len(old)):
        ch = old[i]
        if in_comment:
            if ch == '\n':
                in_comment = False
        elif ch == ';':
            in_comment = True
        elif ch == '(':
            depth += 1
        elif ch == ')':
            depth -= 1
            if depth == 0:
                end = i + 1
                return old[:start] + rendered.rstrip('\n') + old[end:]
    raise ValueError('unterminated (local presets ...) block in target file')


f = np.geomspace(20, 20000, 481)
mid = (f >= 300) & (f <= 1000)
treble = (f >= 6000) & (f <= 16000)
dip = abs(f - 3200).argmin()
peak = abs(f - 7100).argmin()
z = np.exp(-2j * np.pi * f / 48000)
poly = np.array([z ** 0, z, z ** 2])
weights = np.array([spectrum(f, kind) for kind in ('pink', 'iec', 'ltass')])
weights *= f * abs(sosfreqz(K, f, fs=48000)[1])**2
weights /= weights.sum(axis=1, keepdims=True)


def norm(x):
    return x - x[mid].mean()


def curve(root, pattern, **kwargs):
    x, y = np.loadtxt(next(root.glob(pattern)), usecols=(0, 1), **kwargs).T
    return norm(np.interp(np.log(f), np.log(x), y))


def shelf(hz, db, q):
    return parts(np.array([hz, db, q]), [2])[0]


def bell(hz, db, q):
    return parts(np.array([hz, db, q]), [1])[0]


def targets(oe, harman):
    tilt = norm(-np.log2(f / 1000))
    neutral = norm(oe + .8 * norm(-np.log2(np.maximum(f, 140) / 1000)))
    # a round 5.5 db of bass and a softer upper mid on the slot 2 target, nothing borrowed from an iem
    preference = norm(oe + tilt + shelf(105, 5.5, .707) + bell(3000, -1.25, 1))
    return [neutral, harman, oe + tilt, preference]


def measured(root, over_ear):
    return [curve(root, name, delimiter=',', skiprows=1) for name in ('zone.csv', over_ear, 'harman')]


def stored(path):
    table = np.genfromtxt(path, delimiter=',', names=True)
    assert np.allclose(table['hz'], f)
    return [table[name] for name in ('zone', 'oe', 'target2')]


def types(bands):
    return [2] + [1] * (bands - 2) + [3]


def parts(p, kinds=None):
    p = p.reshape(-1, 3)
    s = np.array([rbj_f64(t, *row) for t, row in zip(kinds or types(len(p)), p)])
    return 20 * np.log10(abs((s[:, :3] @ poly) / (s[:, 3:] @ poly)))


def levels(db):
    return 10 * np.log10(weights @ (10 ** (db / 10)))


def at(hz):
    return abs(f - hz).argmin()


def over(x, limit):
    return np.maximum(x - limit, 0)


def fit(error, low, high, excess, cancel):
    desired = gaussian_filter1d(error, 2)
    trust = np.where(f <= 6000, 1, 0)
    # below 75 hz float32 coefficients can round off by more than 0.01 db
    lo = np.array([[75, -9, .5], *[[80, -6, .6]] * low, *[[1000, -6, .6]] * high, [5500, SHELF_DB - 1e-5, .707]])
    hi = np.array([[220, 9, .703], *[[1000, 6, 2.2]] * low, *[[PEAK_HZ, 6, 2.2]] * high, [7500, SHELF_DB + 1e-5, .7071]])

    # iec and ltass against bypass, the same small window keeps the slots level with each other
    centre = np.array([.31, -.31])
    # what opposite bands may cancel, the 3 khz lift and the shelf always share some
    limit = np.where(f < 2000, cancel, .8)
    # every limit here sits a little inside the one match.py asserts
    def residual(a, hard):
        each = parts(a)
        db = each.sum(axis=0)
        shape = norm(db)
        after = shape - error
        pink, *speech = levels(db)
        fighting = (abs(each).sum(axis=0) - abs(db)) / 2
        return np.r_[trust * (shape - desired), .03 * a[4:-2:3],
                     hard * over(abs(speech - centre), .21), hard * over(abs(pink), 1.2),
                     hard / 3 * over(abs(after[dip]), .79), hard / 3 * over(-after[at(1200)], .6),
                     hard / 3 * over(after[peak], excess), hard / 3 * over(db[(f > 4000) & (f < 6000)], 2),
                     hard / 3 * over(db[treble].mean(), -2.35),
                     hard / 5 * over(abs(a[1::3]).sum(), 1.83 * np.ptp(db)),
                     hard / 5 * over(db.max(), 3.4), hard / 20 * over(fighting, limit)]

    rng = np.random.default_rng(5)
    best = None
    for _ in range(12):
        u = rng.uniform(.1, .9, lo.shape)
        p = lo + u * (hi - lo)
        p[:, 0] = lo[:, 0] * (hi[:, 0] / lo[:, 0]) ** u[:, 0]
        p[:-1, 1] *= .2
        p = p.ravel()
        for hard in (30, 600):
            p = np.clip(p, lo.ravel() + 1e-7, hi.ravel() - 1e-7)
            got = least_squares(residual, p, bounds=(lo.ravel(), hi.ravel()), x_scale='jac', max_nfev=200, args=(hard,))
            p = got.x
        if best is None or got.cost < best.cost:
            best = got
    q = best.x.reshape(-1, 3)
    q[1:-1] = q[1:-1][q[1:-1, 0].argsort()]
    return np.round(q * [1, 256, 256]) / [1, 256, 256]


def main():
    parser = argparse.ArgumentParser(description='Fit the user PEQ presets as idiomatic Fennel for sp.fnl')
    parser.add_argument('root', type=Path, nargs='?', help='directory with the zone and harman curves')
    parser.add_argument('oe', nargs='?', help='file pattern of the over-ear neutral curve inside root')
    parser.add_argument('--from-csv', type=Path, nargs='?', const=REPO / 'verify/response.csv',
                        help='refit from the curves stored in a response table')
    parser.add_argument('--presets', type=Path, default=REPO / 'sp.fnl')
    parser.add_argument('--response', type=Path, default=REPO / 'verify/response.csv')
    args = parser.parse_args()
    if (args.from_csv is None) == (args.root is None) or (args.root is None) != (args.oe is None):
        parser.error('give either root and oe, or --from-csv')

    zone, oe, harman = stored(args.from_csv) if args.from_csv else measured(args.root, args.oe)
    goals = targets(oe, harman)
    errors = [goal - zone for goal in goals]
    # peaks below and above 1 khz, what may stay of the 7.1 khz excess, what opposite bands may cancel
    # more bands than these gain about .02 db rms and only pull against each other
    with ProcessPoolExecutor() as pool:
        fits = list(pool.map(fit, errors, [1, 1, 2, 2], [3, 3, 2, 1], [4.3, 2.95, 4.3, 4.3], [.15, .3, .15, .15]))
    rendered = render([(name, PREAMP_DB, [(KINDS[t], *row) for t, row in zip(types(len(q)), q)])
                       for (name, _), q in zip(PRESETS, fits)])
    old = args.presets.read_text() if args.presets.exists() else rendered + '\n'
    args.presets.write_text(replace_presets_block(old, rendered))

    run = compiled(args.presets)
    table = dict(hz=f, zone=zone, oe=oe)
    for i, (name, label) in enumerate(PRESETS):
        db = gain(run, i, f)
        table[f'target{i+1}'] = goals[i]
        table[f'after{i+1}'] = zone + norm(db)
        print(name, label, 'LU', levels(db - PREAMP_DB).round(3), 'peak', db.max().round(2))
    np.savetxt(args.response, np.array(list(table.values())).T, header=','.join(table), delimiter=',', comments='', fmt='%.8f')


if __name__ == '__main__':
    main()
