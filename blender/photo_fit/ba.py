"""Symmetric bundle adjustment for the Roadster reference photos.

Model frame (mm): x = 0 at the nose, + toward the tail; y = 0 centreline, the car's LEFT side is -y; z = 0 ground.
A landmark is stored once for the half car as (x, |y|, z); its L / R / C instances are (x, -|y|, z), (x, +|y|, z), (x, 0, z).
Camera: pinhole, axes x right, y down, z forward.  u = cx + f * Xc / Zc, v = cy + f * Yc / Zc, Xcam = R (X - C).

Run with Blender's Python (it has numpy):  python3.13 ba.py problem.json out.json
"""
import json, sys, math
import numpy as np


def rodrigues(w):
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)


def look_at(C, target, up=(0, 0, 1)):
    """Rotation whose rows are the camera axes (x right, y down, z forward) in world coordinates."""
    C = np.asarray(C, float); t = np.asarray(target, float)
    z = t - C; z /= np.linalg.norm(z)
    x = np.cross(z, np.asarray(up, float)); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.vstack([x, y, z])


class BA:
    def __init__(self, prob):
        self.prob = prob
        self.lm_names = sorted(prob['landmarks'])
        self.cam_names = sorted(prob['cams'])
        self.lm = {}
        for n in self.lm_names:
            d = prob['landmarks'][n]
            self.lm[n] = dict(p=np.array(d['init'], float), p0=np.array(d['init'], float), sig0=d.get('sig0', [8.0, 8.0, 8.0]), centre=bool(d.get('centre', False)),
                              fix=list(d.get('fix', [False, False, False])),
                              prior=d.get('prior'))  # prior: [[axis, value, sigma], ...]
        self.cam = {}
        for n in self.cam_names:
            d = prob['cams'][n]
            C = np.array(d['C'], float)
            R0 = look_at(C, d['target'], d.get('up', (0, 0, 1)))
            self.cam[n] = dict(R0=R0, w=np.zeros(3), C=C.copy(), C0=C.copy(), lf=math.log(d['f']), lf0=math.log(d['f']),
                               pp=np.array(d['pp'], float), pp0=np.array(d['pp'], float),
                               sig_pp=d.get('sig_pp', 400.0), sig_lf=d.get('sig_lf', 1.0), fix_pp=bool(d.get('fix_pp', False)))
        self.obs = []
        for o in prob['obs']:
            if o['photo'] not in self.cam or o['lm'] not in self.lm:
                continue
            self.obs.append((o['photo'], o['lm'], o.get('side', 'L'), float(o['u']), float(o['v']), float(o.get('sigma', 3.0)), o.get('src', '')))
        self.used_cams = sorted({o[0] for o in self.obs})
        self.build_index()

    # ---- parameter vector ----
    def build_index(self, freeze_lm=False, freeze_cam=False):
        self.slots = []            # (kind, name, sub-index)
        for n in ([] if freeze_lm else self.lm_names):
            L = self.lm[n]
            for a in range(3):
                if L['fix'][a] or (a == 1 and L['centre']):
                    continue
                self.slots.append(('lm', n, a))
        for n in ([] if freeze_cam else self.used_cams):
            for a in range(3): self.slots.append(('w', n, a))
            for a in range(3): self.slots.append(('C', n, a))
            self.slots.append(('lf', n, 0))
            if not self.cam[n]['fix_pp']:
                for a in range(2): self.slots.append(('pp', n, a))

    def get(self):
        x = np.zeros(len(self.slots))
        for i, (k, n, a) in enumerate(self.slots):
            if k == 'lm': x[i] = self.lm[n]['p'][a]
            elif k == 'lf': x[i] = self.cam[n]['lf']
            else: x[i] = self.cam[n][k][a]
        return x

    def set(self, x):
        for i, (k, n, a) in enumerate(self.slots):
            if k == 'lm': self.lm[n]['p'][a] = x[i]
            elif k == 'lf': self.cam[n]['lf'] = x[i]
            else: self.cam[n][k][a] = x[i]

    # ---- projection ----
    def world(self, n, side):
        p = self.lm[n]['p']
        y = 0.0 if (side == 'C' or self.lm[n]['centre']) else (-abs(p[1]) if side == 'L' else abs(p[1]))
        return np.array([p[0], y, p[2]])

    def project(self, cam, X):
        c = self.cam[cam]
        R = rodrigues(c['w']) @ c['R0']
        Xc = (np.atleast_2d(X) - c['C']) @ R.T
        f = math.exp(c['lf'])
        return np.stack([c['pp'][0] + f * Xc[:, 0] / Xc[:, 2], c['pp'][1] + f * Xc[:, 1] / Xc[:, 2]], 1), Xc[:, 2]

    def residuals(self, x=None, raw=False):
        if x is not None: self.set(x)
        r = []
        for cam in self.used_cams:
            idx = [i for i, o in enumerate(self.obs) if o[0] == cam]
            X = np.array([self.world(self.obs[i][1], self.obs[i][2]) for i in idx])
            uv, _ = self.project(cam, X)
            for j, i in enumerate(idx):
                o = self.obs[i]
                r.append((i, (uv[j, 0] - o[3]) / (1.0 if raw else o[5]), (uv[j, 1] - o[4]) / (1.0 if raw else o[5])))
        r.sort()
        res = np.array([[a, b] for _, a, b in r]).ravel()
        if raw: return res
        pri = []
        for n in self.lm_names:
            L = self.lm[n]
            for (a, val, sig) in (L['prior'] or []):
                pri.append((L['p'][a] - val) / sig)
            for a in range(3):
                if L['sig0'][a] and not (a == 1 and L['centre']):
                    pri.append((L['p'][a] - L['p0'][a]) / L['sig0'][a])
        for n in self.used_cams:
            c = self.cam[n]
            pri.append((c['lf'] - c['lf0']) / c['sig_lf'])
            if not c['fix_pp']:
                pri += list((c['pp'] - c['pp0']) / c['sig_pp'])
        return np.concatenate([res, np.array(pri)])

    def solve(self, iters=60, huber=3.0, verbose=True, freeze_lm=False, freeze_cam=False):
        self.build_index(freeze_lm, freeze_cam)
        x = self.get(); n_obs2 = 2 * len(self.obs)
        lam = 1e-2
        def cost(r):
            a = np.abs(r[:n_obs2]); h = np.where(a <= huber, 0.5 * a * a, huber * (a - 0.5 * huber))
            return float(h.sum() + 0.5 * (r[n_obs2:] ** 2).sum())
        r = self.residuals(x); c0 = cost(r)
        for it in range(iters):
            J = np.zeros((len(r), len(x)))
            for j in range(len(x)):
                h = 1e-4 * max(1.0, abs(x[j])) if self.slots[j][0] != 'w' else 1e-6
                xp = x.copy(); xp[j] += h
                J[:, j] = (self.residuals(xp) - r) / h
            w = np.ones(len(r)); a = np.abs(r[:n_obs2]); w[:n_obs2] = np.where(a <= huber, 1.0, huber / np.maximum(a, 1e-9))
            Jw = J * np.sqrt(w)[:, None]; rw = r * np.sqrt(w)
            A = Jw.T @ Jw; g = Jw.T @ rw
            improved = False
            for _ in range(12):
                try:
                    dx = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -g)
                except np.linalg.LinAlgError:
                    lam *= 10; continue
                rn = self.residuals(x + dx); cn = cost(rn)
                if cn < c0:
                    x = x + dx; r = rn; improved = True
                    gain = c0 - cn; c0 = cn; lam = max(lam / 3, 1e-7)
                    break
                lam *= 5
            if verbose and (it % 5 == 0 or not improved):
                print(f'  it {it:3d} cost {c0:10.3f} lam {lam:.1e}')
            if not improved or gain < 1e-6 * max(c0, 1.0):
                break
        self.set(x)
        return c0

    # ---- reporting ----
    def report(self, top=25):
        raw = self.residuals(raw=True).reshape(-1, 2)
        e = np.hypot(raw[:, 0], raw[:, 1])
        out = dict(landmarks={}, cams={}, obs=[])
        print(f'observations {len(self.obs)}   RMS {math.sqrt((e ** 2).mean()):.2f} px   median {np.median(e):.2f} px   max {e.max():.1f} px')
        per_cam = {}
        for i, o in enumerate(self.obs): per_cam.setdefault(o[0], []).append(e[i])
        for cn in self.used_cams:
            c = self.cam[cn]; R = rodrigues(c['w']) @ c['R0']; f = math.exp(c['lf'])
            d = float(np.linalg.norm(c['C'] - np.array([100.0, 0.0, 25.0])))
            ee = np.array(per_cam[cn])
            print(f'  {cn:4s} n={len(ee):3d} rms={math.sqrt((ee ** 2).mean()):5.2f} max={ee.max():5.1f}  C=({c["C"][0]:8.1f},{c["C"][1]:8.1f},{c["C"][2]:7.1f}) dist={d:7.1f} f={f:8.1f} px/mm@dist={f / d:5.2f} pp=({c["pp"][0]:.0f},{c["pp"][1]:.0f})')
            out['cams'][cn] = dict(R=R.tolist(), C=c['C'].tolist(), f=f, pp=c['pp'].tolist())
        order = np.argsort(-e)
        print('  worst observations:')
        for i in order[:top]:
            o = self.obs[i]
            print(f'    {o[0]:4s} {o[1]:10s} {o[2]}  err {e[i]:6.1f} px  (du {raw[i, 0]:+6.1f}, dv {raw[i, 1]:+6.1f})  {o[6]}')
        cnt = {}
        for i, o in enumerate(self.obs):
            cnt.setdefault(o[1], []).append((o[0], o[2], float(e[i])))
        for n in self.lm_names:
            p = self.lm[n]['p']
            out['landmarks'][n] = dict(p=[round(float(p[0]), 3), round(abs(float(p[1])), 3) if not self.lm[n]['centre'] else 0.0, round(float(p[2]), 3)],
                                       views=sorted({c for c, _, _ in cnt.get(n, [])}), n_obs=len(cnt.get(n, [])),
                                       rms=round(math.sqrt(sum(q[2] ** 2 for q in cnt[n]) / len(cnt[n])), 2) if n in cnt else None)
        for i, o in enumerate(self.obs):
            out['obs'].append(dict(photo=o[0], lm=o[1], side=o[2], u=o[3], v=o[4], err=round(float(e[i]), 2), du=round(float(raw[i, 0]), 2), dv=round(float(raw[i, 1]), 2)))
        return out


if __name__ == '__main__':
    prob = json.load(open(sys.argv[1]))
    ba = BA(prob)
    print(f'{len(ba.lm_names)} landmarks, {len(ba.used_cams)} cameras, {len(ba.obs)} observations, {len(ba.slots)} parameters')
    stages = prob.get('stages') or [dict(iters=60, huber=3.0)]
    for s in stages:
        print('stage', s)
        ba.solve(iters=s.get('iters', 60), huber=s.get('huber', 3.0), freeze_lm=s.get('freeze_lm', False), freeze_cam=s.get('freeze_cam', False))
    out = ba.report(top=int(prob.get('report_top', 25)))
    json.dump(out, open(sys.argv[2], 'w'), indent=1)
    print('landmarks (x, |y|, z):')
    for n in ba.lm_names:
        L = out['landmarks'][n]
        print(f'  {n:10s} {L["p"][0]:7.2f} {L["p"][1]:6.2f} {L["p"][2]:6.2f}   obs {L["n_obs"]}  views {",".join(L["views"])}  rms {L["rms"]}')
