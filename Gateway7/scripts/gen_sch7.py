# Rev C1: DTM4 CAN Gateway 7 - 6 DTM ports + integrated ESP32-C6 dual-CAN.
# Generates DTM4CanGateway7.kicad_sch (single sheet, global labels on every pin) and gen_parts7.json.
import re, uuid, json, os

SYM = '/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols/'
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, '..')) + '/'
PROJ = 'DTM4CanGateway7'
LOCAL = {'Gateway7': OUT + 'Gateway7.kicad_sym'}
U = lambda: str(uuid.uuid4())
SHEET = U()

def block(text, start):
    d = 0
    for j in range(start, len(text)):
        if text[j] == '(': d += 1
        elif text[j] == ')':
            d -= 1
            if d == 0: return text[start:j + 1]

def raw_sym(lib, name):
    s = open(LOCAL.get(lib, SYM + lib + '.kicad_sym')).read()
    i = s.find('\n\t(symbol "%s"' % name) + 1
    assert i > 0, (lib, name)
    return block(s, i)

def props(b):
    out = []; i = 0
    while True:
        i = b.find('(property "', i)
        if i < 0: break
        pb = block(b, i); out.append(pb); i += len(pb)
    return out

def get_sym(lib, name):
    b = raw_sym(lib, name)
    m = re.search(r'\(extends "([^"]*)"\)', b)
    if m:
        parent = raw_sym(lib, m.group(1))
        pname = m.group(1)
        cprops = props(b)
        for pp in props(parent):
            parent = parent.replace(pp, '', 1)
        parent = parent.replace('(symbol "%s"' % pname, '(symbol "%s"' % name, 1)
        parent = parent.replace('(symbol "%s_' % pname, '(symbol "%s_' % name)
        k = parent.find('\n')
        b = parent[:k] + '\n' + '\n'.join(cprops) + parent[k:]
    b = b.replace('(symbol "%s"' % name, '(symbol "%s:%s"' % (lib, name), 1)
    return b

def pins(b):
    res = {}
    for p in re.finditer(r'\(pin (\w+) \w+\s*\(at ([-\d.]+) ([-\d.]+) (\d+)\).*?\(number "([^"]*)"', b, re.S):
        res.setdefault(p.group(5), (float(p.group(2)), float(p.group(3)), int(p.group(4)), p.group(1)))
    return res

parts = []
def add(ref, lib, name, x, y, value, fp, lcsc, nets, extra=None, nc=()):
    parts.append(dict(ref=ref, lib=lib, name=name, x=x, y=y, value=value, fp=fp, lcsc=lcsc, nets=nets,
                      uuid=U(), extra=extra or {}, nc=list(nc)))

R0402 = 'Resistor_SMD:R_0402_1005Metric'
C0402 = 'Capacitor_SMD:C_0402_1005Metric'
C0603 = 'Capacitor_SMD:C_0603_1608Metric'
C0805 = 'Capacitor_SMD:C_0805_2012Metric'
C1206 = 'Capacitor_SMD:C_1206_3216Metric'
def R(ref, x, y, val, lcsc, n1, n2, fp=R0402): add(ref, 'Device', 'R', x, y, val, fp, lcsc, {'1': n1, '2': n2})
def C(ref, x, y, val, lcsc, n1, n2='GND', fp=C0402): add(ref, 'Device', 'C', x, y, val, fp, lcsc, {'1': n1, '2': n2})

# ---------------- DTM ports and termination. Pin numbers are the DTM cavity numbers: 1 +12V, 2 GND, 3 CAN H, 4 CAN L (Haltech order).
DTM = 'Gateway:DTM4_CABUS_Pin_Footprint'
add('J1', 'Connector_Generic', 'Conn_01x04', 30.48, 254.0, 'DTM04 port 1 (CAN0 / bus A)', DTM, '',
    {'1': '+12V', '2': 'GND', '3': 'CANA_H', '4': 'CANA_L'})
for k in range(1, 6):
    add('J%d' % (k + 1), 'Connector_Generic', 'Conn_01x04', 30.48 + 25.4 * k, 254.0, 'DTM04 port %d (CAN1 / bus B)' % (k + 1), DTM, '',
        {'1': '+12V', '2': 'GND', '3': 'CANB_H', '4': 'CANB_L'})
# Software-switched 120R termination (normally open): CAN H -> 110R -> CPC1017N (16R max) -> CAN L  = 118..126R when on.
# Relay LED from a GPIO through 470R (~4.5 mA, JLC Basic part; CPC1017N wants >=3 mA above 60C, turns on at <=1 mA). GPIO20 = CAN0/port 1, GPIO21 = CAN1/ports 2-6.
R1206 = 'Resistor_SMD:R_1206_3216Metric'
SSR = 'Package_SO:SOP-4_3.8x4.1mm_P2.54mm'
R('R1', 210.82, 254.0, '110R 1206', 'C17905', 'CANA_H', 'TERM_A', R1206)
add('K1', 'Relay_SolidState', 'CPC1017N', 226.06, 254.0, 'CPC1017NTR', SSR, 'C81521', {'1': 'TERM_A_LED', '2': 'GND', '3': 'TERM_A', '4': 'CANA_L'}, {'MPN': 'IXYS CPC1017NTR'})
R('R11', 210.82, 274.32, '470R', 'C25117', 'TERM_A_EN', 'TERM_A_LED')
R('R2', 241.3, 254.0, '110R 1206', 'C17905', 'CANB_H', 'TERM_B', R1206)
add('K2', 'Relay_SolidState', 'CPC1017N', 256.54, 254.0, 'CPC1017NTR', SSR, 'C81521', {'1': 'TERM_B_LED', '2': 'GND', '3': 'TERM_B', '4': 'CANB_L'}, {'MPN': 'IXYS CPC1017NTR'})
R('R12', 241.3, 274.32, '470R', 'C25117', 'TERM_B_EN', 'TERM_B_LED')

# ---------------- Logic power: +12V -> fuse -> bidirectional TVS -> Schottky OR (VBUS) -> ferrite pi filter -> 2.1 MHz buck -> 3.3V
# LMR16006Y-Q1: AEC-Q100, 4-40V operating / 65V transient, fixed 2.1 MHz (above the AM band). Asynchronous: D4 catch diode.
add('F1', 'Device', 'Fuse', 30.48, 40.64, '500mA 63V', 'Fuse:Fuse_0603_1608Metric', 'C845147', {'1': '+12V', '2': 'VIN_F'}, {'MPN': 'S0603-S-0.5A'})
add('D1', 'Device', 'D_Schottky', 48.26, 40.64, 'PMEG10010ELR-Q', 'Diode_SMD:Nexperia_CFP3_SOD-123W', 'C5361358', {'1': 'VIN_L', '2': 'VIN_F'}, {'MPN': 'Nexperia PMEG10010ELR-QX'})   # 100 V
add('D2', 'Device', 'D_Schottky', 48.26, 55.88, 'PMEG6010ELR', 'Diode_SMD:Nexperia_CFP3_SOD-123W', 'C179432', {'1': 'VIN_L', '2': 'VBUS'}, {'MPN': 'Nexperia PMEG6010ELRX'})   # 60 V: above the TVS clamp, low drop from USB
add('D3', 'Device', 'D_TVS', 63.5, 50.8, 'SMBJ33CA', 'Diode_SMD:D_SMB', 'C83325', {'1': 'VIN_F', '2': 'GND'}, {'MPN': 'Littelfuse SMBJ33CA'})   # bidirectional, ahead of D1: limits negative spikes too
C('C13', 71.12, 50.8, '10uF 50V', 'C13585', 'VIN_L', fp=C1206)
add('FB1', 'Device', 'FerriteBead', 78.74, 40.64, '600R@100MHz 500mA', 'Inductor_SMD:L_0805_2012Metric', 'C1017', {'1': 'VIN_L', '2': 'VIN_B'}, {'MPN': 'Sunlord GZ2012D601TF'})
C('C1', 86.36, 50.8, '10uF 50V', 'C13585', 'VIN_B', fp=C1206)
C('C2', 93.98, 50.8, '100nF 50V', 'C14663', 'VIN_B', fp=C0603)
add('U1', 'Gateway7', 'LMR16006Y', 109.22, 45.72, 'LMR16006YQDDCRQ1', 'Package_TO_SOT_SMD:SOT-23-6', 'C544521',
    {'5': 'VIN_B', '4': 'VIN_B', '2': 'GND', '1': 'BUCK_CB', '6': 'BUCK_SW', '3': 'BUCK_FB'}, {'MPN': 'TI LMR16006YQDDCRQ1'})
C('C3', 132.08, 35.56, '100nF', 'C1525', 'BUCK_CB', 'BUCK_SW')
add('D4', 'Device', 'D_Schottky', 132.08, 60.96, 'SS110', 'Diode_SMD:D_SMA', 'C2482', {'1': 'BUCK_SW', '2': 'GND'}, {'MPN': 'SS110 (100V 1A)'})
add('L1', 'Device', 'L', 144.78, 45.72, '6.8uH 1.6A', 'Inductor_SMD:L_Changjiang_FNR4030S', 'C62684', {'1': 'BUCK_SW', '2': '+3V3'}, {'MPN': 'Sunlord SWPA4030S6R8MT'})
R('R3', 160.02, 55.88, '33k', 'C25779', '+3V3', 'BUCK_FB')      # Vout = 0.765 * (1 + 33k/10k) = 3.29 V
R('R4', 160.02, 71.12, '10k', 'C25744', 'BUCK_FB', 'GND')
C('C4', 175.26, 55.88, '22uF', 'C45783', '+3V3', fp=C0805)
C('C5', 185.42, 55.88, '22uF', 'C45783', '+3V3', fp=C0805)

# ---------------- ESP32-C6-MINI-1U (GPIO map must match CanIsolatorC6)
ESP_NETS = {'3': '+3V3', '8': 'EN',
            '12': 'CAN0_RS', '13': 'CAN1_RS', '5': 'CAN1_SHDN', '6': 'CAN0_SHDN',
            '22': 'LED_GPIO8', '23': 'BOOT_GPIO9', '17': 'USB_DN', '18': 'USB_DP',
            '31': 'CAN0_RX', '30': 'CAN0_TX', '24': 'CAN1_RX', '25': 'CAN1_TX',
            '26': 'TERM_A_EN', '27': 'TERM_B_EN'}           # GPIO20 / GPIO21: termination relays
for g in [1, 2, 11, 14] + list(range(36, 54)): ESP_NETS[str(g)] = 'GND'
ESP_NC = ['4', '7', '9', '10', '15', '16', '19', '20', '21', '28', '29', '32', '33', '34', '35']
# MINI-1U (U.FL, no PCB antenna keepout): radio unused by the firmware. -H4 = 4MB flash, 105C rated.
add('U2', 'RF_Module', 'ESP32-C6-MINI-1', 101.6, 142.24, 'ESP32-C6-MINI-1U-H4', 'Gateway:ESP32-C6-MINI-1U', 'C20627095',
    ESP_NETS, {'MPN': 'ESP32-C6-MINI-1U-H4'}, nc=ESP_NC)
C('C6', 30.48, 111.76, '10uF', 'C15850', '+3V3', fp=C0805)
C('C7', 40.64, 111.76, '100nF', 'C1525', '+3V3')
R('R5', 30.48, 132.08, '10k', 'C25744', '+3V3', 'EN')
C('C8', 40.64, 132.08, '1uF', 'C52923', 'EN')
add('SW1', 'Switch', 'SW_Push', 50.8, 154.94, 'RESET', 'Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A', 'C318884', {'1': 'EN', '2': 'GND'}, {'MPN': 'XKB TS-1187A-B-A-B'})
R('R6', 30.48, 172.72, '10k', 'C25744', '+3V3', 'BOOT_GPIO9')
add('SW2', 'Switch', 'SW_Push', 50.8, 182.88, 'BOOT', 'Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A', 'C318884', {'1': 'BOOT_GPIO9', '2': 'GND'}, {'MPN': 'XKB TS-1187A-B-A-B'})
R('R7', 167.64, 109.22, '10k', 'C25744', '+3V3', 'LED_GPIO8')
R('R8', 180.34, 119.38, '470R', 'C25117', 'LED_GPIO8', 'LED_DIN')
# Reverse-mount LED on the bottom side: shines up through the board to a window in the top housing.
add('LED1', 'LED', 'SK6812MINI-E', 203.2, 119.38, 'SK6812MINI-E', 'LED_SMD:LED_SK6812MINI-E_3.2x2.8mm_P1.5mm_ReverseMount', 'C5149201',
    {'3': '+3V3', '1': 'GND', '2': 'LED_DIN'}, {'MPN': 'SK6812MINI-E'}, nc=['4'])   # SK6812 symbol: 1 VSS, 2 DIN, 3 VDD, 4 DOUT
C('C9', 220.98, 119.38, '100nF', 'C1525', '+3V3')

# ---------------- CAN transceivers: TCAN3414 (3.3 V, +-58 V bus fault, pin-compatible with the MAX3051 of rev C).
# Pin 8 STB: low = normal (firmware drives it low), high = standby; pulled up inside, so it starts in standby. Pin 5 SHDN: high = shutdown.
for i, (ref, x, bus, cref) in enumerate([('U3', 165.1, 'A', 'C10'), ('U4', 228.6, 'B', 'C11')]):
    ch = str(i)
    add(ref, 'Gateway7', 'TCAN3414', x, 167.64, 'TCAN3414DR', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', 'C22396693',
        {'1': 'CAN%s_TX' % ch, '4': 'CAN%s_RX' % ch, '3': '+3V3', '2': 'GND', '5': 'CAN%s_SHDN' % ch, '8': 'CAN%s_RS' % ch,
         '7': 'CAN%s_H' % bus, '6': 'CAN%s_L' % bus}, {'MPN': 'TI TCAN3414DR'})
    C(cref, x + 17.78, 187.96, '100nF', 'C1525', '+3V3')

for ref, x, bus in [('D5', 190.5, 'A'), ('D6', 254.0, 'B')]:
    add(ref, 'Power_Protection', 'NUP2105L', x, 200.66, 'PESD2CAN', 'Package_TO_SOT_SMD:SOT-23', 'C75176',
        {'1': 'CAN%s_H' % bus, '2': 'CAN%s_L' % bus, '3': 'GND'}, {'MPN': 'Nexperia PESD2CAN,215'})

# ---------------- USB-C (native USB Serial/JTAG on GPIO12/13), ESD, CC pulldowns, VBUS -> D2
USBN = {'A4': 'VBUS', 'A9': 'VBUS', 'B4': 'VBUS', 'B9': 'VBUS', 'A1': 'GND', 'A12': 'GND', 'B1': 'GND', 'B12': 'GND', 'SH': 'GND',
        'A5': 'USB_CC1', 'B5': 'USB_CC2', 'A6': 'USB_DP', 'B6': 'USB_DP', 'A7': 'USB_DN', 'B7': 'USB_DN'}
add('J7', 'Connector', 'USB_C_Receptacle_USB2.0_16P', 284.48, 60.96, 'USB-C (config / firmware)', 'Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12', 'C165948',
    USBN, {'MPN': 'HRO TYPE-C-31-M-12'}, nc=['A8', 'B8'])
R('R9', 330.2, 60.96, '5.1k', 'C25905', 'USB_CC1', 'GND')
R('R10', 340.36, 60.96, '5.1k', 'C25905', 'USB_CC2', 'GND')
add('U5', 'Power_Protection', 'USBLC6-2SC6', 330.2, 96.52, 'USBLC6-2SC6', 'Package_TO_SOT_SMD:SOT-23-6', 'C2687116',
    {'1': 'USB_DP', '6': 'USB_DP', '3': 'USB_DN', '4': 'USB_DN', '5': 'VBUS', '2': 'GND'}, {'MPN': 'USBLC6-2SC6'})
C('C12', 355.6, 96.52, '1uF', 'C52923', 'VBUS')

add('#FLG01', 'power', 'PWR_FLAG', 284.48, 152.4, 'PWR_FLAG', '', '', {'1': 'GND'})
add('#FLG02', 'power', 'PWR_FLAG', 299.72, 152.4, 'PWR_FLAG', '', '', {'1': '+12V'})
add('#FLG03', 'power', 'PWR_FLAG', 314.96, 152.4, 'PWR_FLAG', '', '', {'1': 'VIN_L'})
add('#FLG04', 'power', 'PWR_FLAG', 330.2, 152.4, 'PWR_FLAG', '', '', {'1': '+3V3'})
add('#FLG05', 'power', 'PWR_FLAG', 345.44, 152.4, 'PWR_FLAG', '', '', {'1': 'VBUS'})
add('#FLG06', 'power', 'PWR_FLAG', 360.68, 152.4, 'PWR_FLAG', '', '', {'1': 'VIN_B'})

libs = {}
for p in parts:
    key = p['lib'] + ':' + p['name']
    if key not in libs: libs[key] = get_sym(p['lib'], p['name'])

def fmt_prop(name, val, x, y, hide=False):
    return ('\t\t(property "%s" "%s"\n\t\t\t(at %.2f %.2f 0)\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)%s\n\t\t\t)\n\t\t)'
            % (name, val, x, y, '\n\t\t\t\t(hide yes)' if hide else ''))

out = ['(kicad_sch', '\t(version 20250114)', '\t(generator "eeschema")', '\t(generator_version "9.0")', '\t(uuid "%s")' % SHEET,
       '\t(paper "A3")',
       '\t(title_block\n\t\t(title "DTM4 CAN Gateway 7 - 6 DTM ports + integrated ESP32-C6 dual CAN")\n\t\t(rev "C1")\n'
       '\t\t(comment 1 "Bus A: port J1 <-> U3 TCAN3414 (GPIO17 TX/16 RX, RS GPIO0, SHDN GPIO3). Bus B: ports J2-J6 <-> U4 TCAN3414 (GPIO19/18, RS GPIO1, SHDN GPIO2).")\n'
       '\t\t(comment 2 "LED GPIO8, BOOT GPIO9, USB GPIO12/13. Firmware: CanIsolatorC6 2.9 or newer.")\n'
       '\t\t(comment 4 "Termination: CPC1017N photorelays, GPIO20 = CAN0, GPIO21 = CAN1, high = 120R on (normally open).")\n\t\t(comment 3 "Port +12V rail unprotected (PDM30 upstream). Logic: 500mA fuse, SMBJ33CA TVS, PMEG10010 reverse block, ferrite pi filter, LMR16006Y-Q1 2.1MHz buck, USB VBUS ORed in. CAN: PESD2CAN per bus.")\n\t)',
       '\t(lib_symbols']
for k, b in libs.items():
    out.append('\t\t' + b.replace('\n', '\n\t'))
out.append('\t)')

labels = []; ncs = []
for p in parts:
    b = libs[p['lib'] + ':' + p['name']]
    pp = pins(b)
    x, y = p['x'], p['y']
    hide_ref = p['ref'].startswith('#')
    lines = ['\t(symbol', '\t\t(lib_id "%s:%s")' % (p['lib'], p['name']), '\t\t(at %.2f %.2f 0)' % (x, y), '\t\t(unit 1)',
             '\t\t(exclude_from_sim no)', '\t\t(in_bom %s)' % ('no' if (hide_ref or p['lcsc'] == '') else 'yes'),
             '\t\t(on_board %s)' % ('no' if hide_ref else 'yes'), '\t\t(dnp no)', '\t\t(uuid "%s")' % p['uuid'],
             fmt_prop('Reference', p['ref'], x + 2.54, y - 6.35, hide_ref), fmt_prop('Value', p['value'], x + 2.54, y + 6.35),
             fmt_prop('Footprint', p['fp'], x, y, True), fmt_prop('Datasheet', '~', x, y, True), fmt_prop('Description', '', x, y, True)]
    if p['lcsc']: lines.append(fmt_prop('LCSC', p['lcsc'], x, y, True))
    for k2, v in p['extra'].items(): lines.append(fmt_prop(k2, v, x, y, True))
    for num in pp: lines.append('\t\t(pin "%s"\n\t\t\t(uuid "%s")\n\t\t)' % (num, U()))
    lines.append('\t\t(instances\n\t\t\t(project "%s"\n\t\t\t\t(path "/%s"\n\t\t\t\t\t(reference "%s")\n\t\t\t\t\t(unit 1)\n\t\t\t\t)\n\t\t\t)\n\t\t)' % (PROJ, SHEET, p['ref']))
    lines.append('\t)')
    out.append('\n'.join(lines))
    covered = set(p['nets']) | set(p['nc'])
    missing = [n for n in pp if n not in covered]
    assert not missing or p['ref'].startswith('#'), (p['ref'], 'unassigned pins', missing)
    for num in p['nc']:
        px, py, ang, typ = pp[num]
        ncs.append((round(x + px, 2), round(y - py, 2)))
    if p['ref'].startswith('#FLG'):
        px, py, ang, typ = pp['1']
        labels.append((list(p['nets'].values())[0], round(x + px, 2), round(y - py, 2), 270))
        continue
    for num, net in p['nets'].items():
        px, py, ang, typ = pp[num]
        labels.append((net, round(x + px, 2), round(y - py, 2), (ang + 180) % 360))

for net, lx, ly, la in labels:
    just = {0: 'left', 180: 'right', 90: 'left', 270: 'right'}[la]
    out.append('\t(global_label "%s"\n\t\t(shape passive)\n\t\t(at %.2f %.2f %d)\n\t\t(fields_autoplaced yes)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n\t\t\t(justify %s)\n\t\t)\n\t\t(uuid "%s")\n\t\t(property "Intersheetrefs" "${INTERSHEET_REFS}"\n\t\t\t(at %.2f %.2f 0)\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t\t(hide yes)\n\t\t\t)\n\t\t)\n\t)'
               % (net, lx, ly, la, just, U(), lx, ly))
for nx, ny in ncs:
    out.append('\t(no_connect\n\t\t(at %.2f %.2f)\n\t\t(uuid "%s")\n\t)' % (nx, ny, U()))

out.append('\t(sheet_instances\n\t\t(path "/"\n\t\t\t(page "1")\n\t\t)\n\t)')
out.append('\t(embedded_fonts no)')
out.append(')')
open(OUT + PROJ + '.kicad_sch', 'w').write('\n'.join(out) + '\n')
json.dump(dict(sheet=SHEET, parts=parts), open(os.path.join(HERE, 'gen_parts7.json'), 'w'), indent=1)
print('symbols', len(parts), 'labels', len(labels), 'no-connects', len(ncs))
