#!/usr/bin/env python3
"""Slice the printed parts headlessly with Bambu Studio (H2S, 0.4 nozzle, Bambu PETG HF, textured PEI plate)
and report print time, filament and warnings.  Nothing is sent to a printer.

Usage:  python3 blender/slice_check.py            # the recommended set
        python3 blender/slice_check.py shell      # only jobs whose name contains "shell"

Run blender/build_roadster.py and blender/export_print_stl.py in Blender first (stl/ holds print-oriented STLs).
Results (project .3mf + g-code) go to print/work/<job>/.
"""
import json, os, subprocess, re, glob, hashlib, sys
B = '/Applications/BambuStudio.app/Contents'; PR = B + '/Resources/profiles/BBL'
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORK = ROOT + '/print/work'; STL = ROOT + '/stl/'

def flat(kind, name, over=None):
    """System presets inherit from each other; the CLI wants one complete file."""
    d = json.load(open(f'{PR}/{kind}/{name}.json')); chain = [d]
    while chain[-1].get('inherits'):
        chain.append(json.load(open(f"{PR}/{kind}/{chain[-1]['inherits']}.json")))
    out = {}
    for c in reversed(chain): out.update(c)
    out.pop('inherits', None); out.update(over or {})
    if kind == 'process': out['curr_bed_type'] = 'Textured PEI Plate'      # PETG is refused on the default Cool Plate
    h = hashlib.md5(json.dumps(over or {}, sort_keys=True).encode()).hexdigest()[:8]
    p = f"{WORK}/_{kind}_{re.sub(r'[^A-Za-z0-9]+', '_', name)}_{h}.json"
    json.dump(out, open(p, 'w'), indent=1); return p

NOSUP = {'enable_support': '0'}                       # the parts are designed to print without supports
P16, P20, P24 = ('0.16mm Standard @BBL H2S', '0.20mm Standard @BBL H2S', '0.24mm Standard @BBL H2S')
SMALL = ['chassis', 'mist_core', 'plenum_cap', 'wheel_front_x2', 'wheel_front_x2', 'wheel_rear_x2', 'wheel_rear_x2']
JOBS = [  # name, process preset, overrides, STL files
    ('shell_0.16mm',                 P16, dict(NOSUP, brim_type='outer_only', brim_width='8'), ['shell']),
    ('shell_fast_0.20mm',            P20, dict(NOSUP, brim_type='outer_only', brim_width='8'), ['shell']),
    ('small_parts_one_plate_0.24mm', P24, dict(NOSUP, sparse_infill_density='10%'), SMALL),
    ('chassis_0.24mm',               P24, dict(NOSUP, sparse_infill_density='10%'), ['chassis']),
    ('mist_core_0.20mm',             P20, dict(NOSUP), ['mist_core']),
    ('plenum_cap_0.24mm',            P24, dict(NOSUP), ['plenum_cap']),
    ('wheel_front_0.20mm',           P20, dict(NOSUP, sparse_infill_density='10%'), ['wheel_front_x2']),
    ('wheel_rear_0.20mm',            P20, dict(NOSUP, sparse_infill_density='10%'), ['wheel_rear_x2']),
]

def run(name, process, over, parts):
    out = f'{WORK}/{name}'; os.makedirs(out, exist_ok=True)
    for f in glob.glob(out + '/*'): os.remove(f)
    cmd = [B + '/MacOS/BambuStudio', '--debug', '2'] + (['--arrange', '1'] if len(parts) > 1 else []) + ['--slice', '0',
           '--load-settings', flat('machine', 'Bambu Lab H2S 0.4 nozzle') + ';' + flat('process', process, over),
           '--load-filaments', flat('filament', 'Bambu PETG HF @BBL H2S'),
           '--outputdir', out, '--export-3mf', 'out.3mf'] + [STL + p + '.stl' for p in parts]
    try: r = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
    except subprocess.TimeoutExpired: return dict(err='timeout')
    try: res = json.load(open(out + '/result.json'))
    except Exception: return dict(err=(r.stdout + r.stderr)[-300:])
    if res.get('return_code', 1) != 0: return dict(err=res.get('error_string'))
    pl = res['sliced_plates'][0]
    g = open(out + '/plate_1.gcode', errors='ignore').read(200000)
    return dict(t=pl['total_predication'], g=float(re.search(r'total filament weight \[g\] : ([\d.]+)', g).group(1)),
                layers=int(re.search(r'total layer number: (\d+)', g).group(1)), warn=pl.get('warning_message') or '', out=out + '/out.3mf')

if __name__ == '__main__':
    os.makedirs(WORK, exist_ok=True)
    for name, process, over, parts in JOBS:
        if sys.argv[1:] and not any(a in name for a in sys.argv[1:]): continue
        r = run(name, process, over, parts)
        if 'err' in r: print(f'{name:30s} FAILED: {r["err"]}'); continue
        t = r['t']
        print(f"{name:30s} {int(t//3600)}h{int(t%3600//60):02d}m  {r['g']:6.1f} g  {r['layers']:5d} layers  {('warning: ' + r['warn']) if r['warn'] else ''}")
        if os.path.exists(r['out']):
            os.replace(r['out'], f'{ROOT}/print/{name}.3mf')
