import argparse
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.signal import sosfreqz

from oracle import rbj_f64
from match import K, spectrum

REPO = Path(__file__).resolve().parent.parent
PREAMP_DB = -4
PRESETS = [('dyson-neutral', 'IEF Neutral 2023'), ('dyson-harman', 'Harman OE 2018'),
           ('dyson-jm1', 'CrinEar Reference'), ('dyson-preference', 'CrinEar Daybreak')]


def render(presets):
    kind_fn = {'LOW_SHELF': 'ls', 'PEAKING': 'pk', 'HIGH_SHELF': 'hs', 'LOW_PASS': 'lp', 'HIGH_PASS': 'hp'}
    blocks = []
    for (key, _label), preamp, bands in presets:
        rows = [f'         ({kind_fn[kind]} {hz:.0f} {gain:.8g} {q:.8g})' for kind, hz, gain, q in bands]
        head = f'   :{key}\n   (peq {preamp} [' + rows[0].lstrip()
        tail = rows[-1] + '])' if len(rows) > 1 else ''
        mid = rows[1:-1] if len(rows) > 1 else []
        if len(rows) == 1:
            blocks.append(head + '])')
        else:
            blocks.append('\n'.join([head, *mid, tail]))
    return '(local presets\n  {\n' + '\n\n'.join(blocks) + '\n  })\n'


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


def norm(x):
    return x - x[mid].mean()


def curve(root, pattern, **kwargs):
    x, y = np.loadtxt(next(root.glob(pattern)), usecols=(0, 1), **kwargs).T
    return norm(np.interp(np.log(f), np.log(x), y))


def main():
    parser = argparse.ArgumentParser(description='Fit the user PEQ presets as idiomatic Fennel for sp.fnl')
    parser.add_argument('root', type=Path, help='directory with the zone, harman, JM and pref curves')
    parser.add_argument('oe', help='file pattern of the over-ear neutral curve inside root')
    parser.add_argument('--presets', type=Path, default=REPO / 'sp.fnl')
    parser.add_argument('--response', type=Path, default=REPO / 'verify/response.csv')
    args = parser.parse_args()
    root = args.root

    zone = curve(root, 'zone.csv', delimiter=',', skiprows=1)
    harman = curve(root, 'harman', delimiter=',', skiprows=1)
    jm = curve(root, 'JM*')
    oe = curve(root, args.oe, delimiter=',', skiprows=1)
    pref = curve(root, 'pref', delimiter=',')
    tilt = norm(-np.log2(f / 1000))
    neutral = norm(oe + .8 * norm(-np.log2(np.maximum(f, 140) / 1000)))
    targets = [neutral, harman, oe + tilt, norm(oe + pref - jm)]
    cols = dict(hz=f, zone=zone, oe=oe, jm=jm, pref=pref)
    types = [2] + [1] * 7 + [3]
    kinds = ['', 'PEAKING', 'LOW_SHELF', 'HIGH_SHELF']
    z = np.exp(-2j * np.pi * f / 48000)
    poly = np.array([z ** 0, z, z ** 2])

    def sections(p):
        return np.array([rbj_f64(t, *row) for t, row in zip(types, p.reshape(-1, 3))])

    def response(p):
        s = sections(p)
        return 20 * np.log10(abs((s[:, :3] @ poly) / (s[:, 3:] @ poly))).sum(axis=0)

    weights = np.array([spectrum(f, kind) for kind in ('pink', 'iec', 'ltass')])
    weights *= f * abs(sosfreqz(K, f, fs=48000)[1])**2
    weights /= weights.sum(axis=1, keepdims=True)

    def levels(db):
        return 10 * np.log10(weights @ (10 ** (db / 10)))

    fits = []
    for i, target in enumerate(targets):
        desired = gaussian_filter1d(target - zone, 4)
        trust = 1 / (1 + (f / 6500)**10)
        p = np.array([[fc, 1., .7 if t != 1 else 1.5] for t, fc in
                      zip(types, [100, 70, 200, 480, 970, 1800, 2900, 4400, 6000])]).ravel()
        bounds = (np.tile([40, -10, .45], 9), np.tile([7000, 10, 2.5], 9))
        bounds[1][2] = bounds[1][-1] = .706

        def residual(a):
            db = response(a)
            lu = levels(db)
            cost = abs(a[1::3]).sum() - 1.96 * np.ptp(db)
            return np.r_[trust * (norm(db) - desired), .7 * (1-trust) * (db - db[-1]),
                         .18 * a[1::3], 20 * max(0, cost), 80 * np.maximum(abs(lu) - .187, 0),
                         10 * max(0, db.max() - 6)]

        p = least_squares(residual, p, bounds=bounds, x_scale='jac', max_nfev=280).x
        q = np.round(p.reshape(-1, 3) * [1, 256, 256]) / [1, 256, 256]
        db = response(q)
        after = zone + norm(db)
        cols[f'target{i+1}'] = target
        cols[f'after{i+1}'] = after
        rms = np.mean((after - target)[f < 8000] ** 2) ** .5
        ratio = abs(q[:, 1]).sum() / np.ptp(db)
        print(PRESETS[i][1], 'LU', levels(db), 'peak', db.max(), 'RMSE', rms, 'ratio', ratio)
        fits.append((q, db, rms, ratio))

    for q, db, rms, ratio in fits:
        assert ratio <= 2 and rms < 1.5 and db.max() <= 6 and abs(levels(db)).max() < .24
    rendered = render([
        (name, PREAMP_DB, [(kinds[t], *row) for t, row in zip(types, q)]) for name, (q, *_) in zip(PRESETS, fits)])
    if args.presets.exists():
        args.presets.write_text(replace_presets_block(args.presets.read_text(), rendered))
    else:
        args.presets.write_text(rendered)
    np.savetxt(args.response, np.array(list(cols.values())).T, header=','.join(cols), delimiter=',', comments='', fmt='%.8f')


if __name__ == '__main__':
    main()
