import json, sys, math
PPSIG = float(sys.argv[3]) if len(sys.argv) > 3 else 250.0
sys.path.insert(0, '.')
from obs_main import LM, OBS
from obs_p4 import OBS_P4
extra = []
try:
    from obs_extra import OBS_EXTRA, LM_EXTRA
    extra = OBS_EXTRA; LM.update(LM_EXTRA)
except ImportError:
    pass
CENTRE = {'N0', 'H0', 'R0'}
# how far each landmark may drift from its starting guess (mm): tight on axes that the first photo measures well
SIDE_ONLY = ['DF','DB','DS','L1T','RP','BPT','BPB','DRS','DRB','QK','QT','SE','TT','TL','TK1','TK2','TK3','AFf','AFt','AFr','ARf','ARt','ARr','WF','WR','GF','GR','MKf','MKr']
SIG0 = {n: [3.0, 8.0, 3.0] for n in SIDE_ONLY}
SIG0.update({n: [12.0, 2.5, 6.0] for n in ['RWt','RWm','RWb','VB','DCi','LB','PLt','PLb','NZ1','NZ2','FNo']})
SIG0.update({'NC': [8.0, 3.0, 3.0], 'NB': [8.0, 3.0, 3.0], 'AB': [3.0, 4.0, 3.0], 'HR': [10.0, 3.0, 6.0], 'H0': [10.0, 0, 6.0], 'N0': [8.0, 0, 3.0], 'RC': [15.0, 4.0, 5.0], 'R0': [20.0, 0, 4.0]})
landmarks = {}
for n, (p, desc) in LM.items():
    d = dict(init=list(p), centre=n in CENTRE, desc=desc)
    pri = []
    if n in ('GF', 'GR'): pri.append([2, 0.0, 0.05])          # tyres stand on the ground
    if n == 'N0': pri.append([0, 0.0, 0.3])                    # gauge: nose centre is x = 0
    if n == 'TT': pri.append([0, 199.5, 0.5])                  # gauge: tail top corner at the rear end
    d['prior'] = pri
    d['sig0'] = SIG0.get(n, [6.0, 6.0, 6.0])
    landmarks[n] = d
SIZE = {'P1': (3440, 1024), 'P2': (2200, 1040), 'P3': (4200, 1698), 'P4': (2800, 2074), 'P5': (2200, 1040), 'P6': (2200, 1782), 'P7': (2200, 1040)}
def cam(C, target, f, pp, **kw):
    d = dict(C=C, target=target, f=f, pp=pp); d.update(kw); return d
D = 900.0
cams = {
    'P1': cam([100, -D, 25], [100, 0, 25], 9.73 * D, [2311, 602]),
    'P2': cam([-D, 0, 25], [100, 0, 25], 9.5 * (D + 100), [1105, 550]),
    'P3': cam([200 + D, 40, 60], [100, 0, 30], 7.72 * D, [2482, 600]),
    'P4': cam([-468, -362, 161], [90, 0, 20], 6000, [1400, 1037]),
    'P5': cam([-600, 0, 560], [90, 0, 20], 6000, [1100, 520]),
    'P6': cam([430, -700, 60], [110, 0, 25], 5000, [1100, 890]),
    'P7': cam([330, -160, 260], [185, -30, 40], 5000, [1100, 520]),
}
for k, c in cams.items():
    c['pp'] = [SIZE[k][0] / 2, SIZE[k][1] / 2]; c['sig_pp'] = PPSIG
obs = [dict(photo=p, lm=l, side=s, u=u, v=v, sigma=sg, src='main') for (p, l, s, u, v, sg) in OBS + OBS_P4 + list(extra) if not (p == 'P4' and l == 'RC')]
use = set(sys.argv[2].split(',')) if len(sys.argv) > 2 else None
if use: obs = [o for o in obs if o['photo'] in use]
json.dump(dict(landmarks=landmarks, cams=cams, obs=obs, stages=[dict(iters=40, huber=8.0, freeze_lm=True), dict(iters=60, huber=5.0), dict(iters=80, huber=2.5)], report_top=18), open(sys.argv[1], 'w'), indent=1)
print(len(obs), 'observations')
