# Shared helpers for gen_pcb7.py (rev C1). Run under KiCad's bundled python.
import json, os, pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
G = os.path.dirname(HERE) + '/'
SYSFP = '/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints/'
BASE = HERE + '/x5_base.kicad_pcb'     # five-port starting board: DTM footprints and board setup
SCH = 'DTM4CanGateway7.kicad_sch'
mm = pcbnew.FromMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
F, B = pcbnew.F_Cu, pcbnew.B_Cu
io = pcbnew.PCB_IO_KICAD_SEXPR()


class Board:
    def __init__(self):
        data = json.load(open(HERE + '/gen_parts7.json'))
        self.parts = {p['ref']: p for p in data['parts'] if not p['ref'].startswith('#')}
        b = pcbnew.LoadBoard(BASE)
        for t in list(b.GetTracks()): b.Remove(t)
        for z in list(b.Zones()): b.Remove(z)
        for f in list(b.GetFootprints()):
            if 'DTM4' not in str(f.GetFPID().GetLibItemName()): b.Remove(f)
        nets = sorted({n for p in self.parts.values() for n in p['nets'].values()})
        for n in nets: b.Add(pcbnew.NETINFO_ITEM(b, n))
        self.b = b
        self.fps = {}

    def setup_rules(self):
        ds = self.b.GetDesignSettings()
        ds.m_CopperEdgeClearance = mm(0.3)
        ds.m_MinSilkTextHeight = mm(0.6)
        ns = ds.m_NetSettings
        d = ns.GetDefaultNetclass(); d.SetTrackWidth(mm(0.25)); d.SetClearance(mm(0.2)); d.SetViaDiameter(mm(0.6)); d.SetViaDrill(mm(0.3))
        ns.ClearNetclassPatternAssignments()
        for name, w, nets in [('PWR12', 1.0, ['+12V']), ('Power', 0.5, ['+3V3', 'VIN_L', 'VIN_B', 'VIN_F', 'VBUS', 'BUCK_SW']),
                              ('CAN', 0.3, ['CANA_*', 'CANB_*', 'TERM_*']), ('GND', 0.4, ['GND'])]:
            nc = pcbnew.NETCLASS(name); nc.SetTrackWidth(mm(w)); nc.SetClearance(mm(0.2)); nc.SetViaDiameter(mm(0.6)); nc.SetViaDrill(mm(0.3))
            ns.SetNetclass(name, nc)
            for n in nets: ns.SetNetclassPatternAssignment(n, name)
        ns.RecomputeEffectiveNetclasses()
        self.b.SynchronizeNetsAndNetClasses(True)

    def N(self, n):
        net = self.b.FindNet(n)
        assert net is not None, n
        return net

    def _link(self, fp, ref, attrs):
        p = self.parts[ref]
        fp.SetReference(ref); fp.SetValue(p['value'])
        fp.SetPath(pcbnew.KIID_PATH('/' + p['uuid']))
        fp.SetSheetname('/'); fp.SetSheetfile(SCH)
        for pad in fp.Pads():
            n = pad.GetNumber()
            if n in p['nets']: pad.SetNet(self.N(p['nets'][n]))
        fp.SetAttributes(attrs)
        if attrs & pcbnew.FP_SMD or not (attrs & pcbnew.FP_EXCLUDE_FROM_BOM):
            if p['lcsc']: fp.SetField('LCSC', p['lcsc'])
            for k, v in p['extra'].items(): fp.SetField(k, v)
        self.fps[ref] = fp

    def dtm_ports(self):
        b = self.b
        dtm = sorted([f for f in b.GetFootprints() if 'DTM4' in str(f.GetFPID().GetLibItemName())], key=lambda f: f.GetPosition().x)
        new = pcbnew.FOOTPRINT(dtm[-1]); b.Add(new)
        new.SetPosition(V(pcbnew.ToMM(dtm[-1].GetPosition().x) + 20.3, pcbnew.ToMM(dtm[-1].GetPosition().y)))
        dtm.append(new)
        pos = [f.GetPosition() for f in dtm]
        for f in dtm: b.Remove(f)
        for k, at in enumerate(pos):
            f = io.FootprintLoad(G + 'Gateway.pretty', 'DTM4_CABUS_Pin_Footprint')
            f.SetFPID(pcbnew.LIB_ID('Gateway', 'DTM4_CABUS_Pin_Footprint'))
            b.Add(f); f.SetPosition(at)
            f.Reference().SetVisible(False); f.Value().SetVisible(False)
            self._link(f, 'J%d' % (k + 1), pcbnew.FP_THROUGH_HOLE | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_EXCLUDE_FROM_BOM)
        return [self.pads('J%d' % (k + 1)) for k in range(6)]

    def place(self, ref, x, y, rot=0, bottom=True, hand=False):
        p = self.parts[ref]
        lib, name = p['fp'].split(':')
        path = (G + 'Gateway.pretty') if lib == 'Gateway' else (SYSFP + lib + '.pretty')
        fp = io.FootprintLoad(path, name); fp.SetFPID(pcbnew.LIB_ID(lib, name))
        self.b.Add(fp); fp.SetPosition(V(x, y))
        if bottom: fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        fp.SetOrientationDegrees(rot)
        if hand:
            attrs = pcbnew.FP_THROUGH_HOLE | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_EXCLUDE_FROM_BOM
        else:
            th = any(pd.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for pd in fp.Pads())
            attrs = pcbnew.FP_THROUGH_HOLE if th else pcbnew.FP_SMD
        self._link(fp, ref, attrs)
        for fld in fp.GetFields():
            if fld.GetName() != 'Reference': fld.SetVisible(False)
        ref_f = fp.Reference(); ref_f.SetTextSize(V(0.6, 0.6)); ref_f.SetTextThickness(mm(0.1))
        return self.pads(ref)

    def pads(self, ref):
        fp = self.fps[ref]
        out = {}
        for pd in fp.Pads():
            n = pd.GetNumber()
            if not n: continue
            xy = (round(pcbnew.ToMM(pd.GetPosition().x), 3), round(pcbnew.ToMM(pd.GetPosition().y), 3))
            out.setdefault(n, xy)
            out.setdefault(n + '*', []).append(xy)
        return out

    def trk(self, pts, w, layer, net):
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            if (x1, y1) == (x2, y2): continue
            t = pcbnew.PCB_TRACK(self.b); t.SetStart(V(x1, y1)); t.SetEnd(V(x2, y2))
            t.SetWidth(mm(w)); t.SetLayer(layer); t.SetNet(self.N(net)); self.b.Add(t)

    def via(self, x, y, net, d=0.6, drill=0.3):
        v = pcbnew.PCB_VIA(self.b); v.SetPosition(V(x, y)); v.SetDrill(mm(drill)); v.SetWidth(mm(d)); v.SetNet(self.N(net)); self.b.Add(v)

    def text(self, s, x, y, size=0.8, layer=pcbnew.B_SilkS, just=None):
        t = pcbnew.PCB_TEXT(self.b); t.SetText(s); t.SetPosition(V(x, y)); t.SetLayer(layer)
        t.SetTextSize(V(size, size)); t.SetTextThickness(mm(0.12)); t.SetMirrored(layer == pcbnew.B_SilkS)
        if just is not None: t.SetHorizJustify(just)
        self.b.Add(t)
