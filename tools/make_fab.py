"""Writes the files a board house needs into fab/: Gerber + drill (zipped), BOM and placement list.

usage: python tools/make_fab.py            (any Python 3; needs KiCad 10's kicad-cli)

The BOM and the placement list use the column names of the assembly service this board targets
(Comment / Designator / Footprint / LCSC Part #, and Designator / Mid X / Mid Y / Layer / Rotation).
Rotations are KiCad's; they are not corrected for the service's own part orientations.
"""
import csv, os, re, shutil, subprocess, sys, zipfile

PRJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAME = 'lr4-crossover'
CLI = os.environ.get('KICAD_CLI') or shutil.which('kicad-cli') or r'C:\Program Files\KiCad\10.0\bin\kicad-cli.exe'
FAB = os.path.join(PRJ, 'fab')
GER = os.path.join(FAB, 'gerber')
PCB = os.path.join(PRJ, NAME + '.kicad_pcb')
SCH = os.path.join(PRJ, NAME + '.kicad_sch')

def run(*a):
    r = subprocess.run([CLI, *a], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if r.returncode: sys.exit('kicad-cli %s failed:\n%s%s' % (' '.join(a[:3]), r.stdout, r.stderr))

shutil.rmtree(FAB, ignore_errors=True); os.makedirs(GER)
run('pcb', 'export', 'gerbers', '-o', GER + os.sep, '--no-x2', '--subtract-soldermask', '--check-zones',
    '-l', 'F.Cu,B.Cu,F.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts', PCB)
run('pcb', 'export', 'drill', '-o', GER + os.sep, '--format', 'excellon', '--excellon-units', 'mm',
    '--excellon-oval-format', 'alternate', '--excellon-separate-th', '--drill-origin', 'absolute', PCB)
with zipfile.ZipFile(os.path.join(FAB, NAME + '-gerber.zip'), 'w', zipfile.ZIP_DEFLATED) as z:
    for f in sorted(os.listdir(GER)):
        if not f.endswith('.gbrjob'): z.write(os.path.join(GER, f), f)

# placement list
pos = os.path.join(FAB, 'pos.csv')
run('pcb', 'export', 'pos', '-o', pos, '--format', 'csv', '--units', 'mm', '--side', 'front', '--exclude-dnp', PCB)
rows = list(csv.DictReader(open(pos, encoding='utf-8')))
with open(os.path.join(FAB, NAME + '-cpl.csv'), 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f); w.writerow(['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'])
    for r in rows:
        w.writerow([r['Ref'], '%.4fmm' % float(r['PosX']), '%.4fmm' % float(r['PosY']), 'Top', '%g' % (float(r['Rot']) % 360)])
os.remove(pos)

# BOM, grouped by part number, from the schematic
net = os.path.join(FAB, 'netlist.net')
run('sch', 'export', 'netlist', '--format', 'kicadsexpr', '-o', net, SCH)
t = open(net, encoding='utf-8').read(); os.remove(net)
groups = {}
skipped = []
for blk in re.findall(r'\(comp\s.*?\(tstamps', t, re.S):
    g = lambda k: (re.search(r'\(%s "([^"]*)"\)' % k, blk) or [None, ''])[1]
    if re.search(r'\(property\s*\(name "(dnp|exclude_from_bom)"\)', blk):     # pads only (not fitted) and test points
        skipped.append(g('ref')); continue
    lcsc = (re.search(r'\(property\s*\(name "LCSC"\)\s*\(value "([^"]*)"\)', blk) or [None, ''])[1]
    key = (g('value'), g('footprint').split(':')[-1], lcsc)
    groups.setdefault(key, []).append(g('ref'))
nat = lambda s: [int(x) if x.isdigit() else x for x in re.split(r'(\d+)', s)]
missing = [refs for (v, fp, l), refs in groups.items() if not l]
with open(os.path.join(FAB, NAME + '-bom.csv'), 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f); w.writerow(['Comment', 'Designator', 'Footprint', 'LCSC Part #'])
    for (v, fp, l), refs in sorted(groups.items(), key=lambda kv: nat(sorted(kv[1], key=nat)[0])):
        w.writerow([v, ','.join(sorted(refs, key=nat)), fp, l])
placed = {r['Ref'] for r in rows}; inbom = {x for refs in groups.values() for x in refs}
print('gerber files:', len(os.listdir(GER)), '| BOM lines:', len(groups), '| parts:', len(inbom), '| placements:', len(placed))
print('not fitted / not in the BOM:', len(skipped))
if missing: print('no part number:', missing)
if placed != inbom: print('BOM / placement mismatch:', sorted(placed ^ inbom, key=nat))
