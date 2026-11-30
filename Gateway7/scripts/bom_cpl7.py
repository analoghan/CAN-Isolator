# JLC BOM + CPL from the rev C1 board. Hand-soldered parts (DTM pins J1-J6) are excluded via their footprint attributes.
import csv, sys, collections, pcbnew
G = __import__('os').path.dirname(__import__('os').path.abspath(__file__)) + '/../'
b = pcbnew.LoadBoard(G + 'DTM4CanGateway7.kicad_pcb')
fps = [f for f in b.GetFootprints() if not (f.GetAttributes() & pcbnew.FP_EXCLUDE_FROM_BOM)]

groups = collections.OrderedDict(); vals = {}
missing = []
for f in sorted(fps, key=lambda f: (f.GetFieldText('LCSC') or 'zz', f.GetReference())):
    lcsc = f.GetFieldText('LCSC') if f.HasField('LCSC') else ''
    if not lcsc: missing.append(f.GetReference())
    key = (str(f.GetFPID().GetLibItemName()), lcsc)
    groups.setdefault(key, []).append(f.GetReference())
    vals.setdefault(key, []).append(f.GetValue())
def natkey(r):
    import re
    m = re.match(r'([A-Z]+)(\d+)', r); return (m.group(1), int(m.group(2))) if m else (r, 0)
with open(G + 'fab/DTM4CanGateway7_rC1_BOM_JLC.csv', 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['Comment', 'Designator', 'Footprint', 'LCSC Part #'])
    for (fp, lcsc), refs in groups.items():
        val = ' / '.join(dict.fromkeys(vals[(fp, lcsc)]))
        w.writerow([val, ','.join(sorted(refs, key=natkey)), fp, lcsc])

# CPL. JLC wants bottom-side rotations as seen from the bottom: 180 - KiCad's angle (as Fabrication Toolkit and
# JLCKicadTools do), plus a correction where JLC's library part is turned relative to KiCad's footprint.
# SOT-23: the two tools' tables disagree (180 / -90), so check those parts in JLC's preview.
CORRECTION = [('SOIC-', 270), ('SOT-23', 180), ('SOP-4_', 0), ('USB_C_Receptacle_HRO_TYPE-C-31-M-12', 180)]
def corr(pkg): return next((r for p, r in CORRECTION if pkg.startswith(p)), 0)
rows = list(csv.DictReader(open(sys.argv[1])))
keep = {f.GetReference() for f in fps}
with open(G + 'fab/DTM4CanGateway7_rC1_CPL_JLC.csv', 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'])
    for r in sorted(rows, key=lambda r: natkey(r['Ref'])):
        if r['Ref'] not in keep: continue
        w.writerow([r['Ref'], '%.4fmm' % float(r['PosX']), '%.4fmm' % float(r['PosY']), 'Bottom', '%g' % ((180 - float(r['Rot']) + corr(r['Package'])) % 360)])
top = [f.GetReference() for f in fps if not f.IsFlipped()]
print('BOM lines', len(groups), 'parts', sum(len(v) for v in groups.values()), '| CPL rows', len([r for r in rows if r['Ref'] in keep]),
      '| missing LCSC', missing, '| top-side assembled parts', top)
