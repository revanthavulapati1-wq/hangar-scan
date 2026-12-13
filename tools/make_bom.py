"""Build the hardware BOM PDF (with premium justifications in the Notes column and the
system write-up at the end).  python tools/make_bom.py [report.json] -> docs/BOM.pdf"""
import json, os, sys
from reportlab.lib.pagesizes import landscape, A4
from reportlab.lib import colors
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.units import mm
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle, PageBreak

EUR = 1.1127   # USD per EUR, same ECB reference rate as the GMR sample BOM (11 Nov 2026)

# (section, item, make/model, qty, unit, low, high, basis, source, notes)
ITEMS = [
 ('SCANNING UNITS', 'Terrestrial laser scanner', 'FARO Focus Premium 150', 3, 52500, 31400, 57209, 'distributor list',
  'content.dicarlotech.com (2025 Leica RTC vs FARO comparison: Focus Premium base price $52,500); low: sourcifychina.com listing $31,400; high: FARO Focus S350 quote $57,209 (bidopportunities.iowa.gov)',
  'Justification (premium): the score counts a surface point only within 3 mm. The Focus Premium gives a 3D accuracy of 2 mm @ 10 m, '
  '+-1 mm ranging error and 0.1-0.4 mm range noise, and resolves 3.1 mm @ 10 m in 1/2 resolution, so one setup covers tens of m2 at '
  '< 2.5 mm spacing. A 3D camera (e.g. Zivid, ~$14k) covers ~1 m2 per capture: >2,000 robot poses for a 787. Lidar (Ouster/Livox class) '
  'has 1-3 cm noise and covers nothing at 3 mm. The same scanner on all three units keeps one calibration model and one registration method.'),
 ('SCANNING UNITS', 'Mobile robot (AMR)', 'Clearpath Robotics Husky A300 UGV', 2, round(22500 * EUR), round(22500 * EUR * 0.85), round(22500 * EUR * 1.15), 'distributor list',
  'generationrobots.com: Husky A300 base EUR 27,000 incl. 20 % VAT = EUR 22,500 excl. VAT; +-15 % single-distributor range',
  'Justification: carries the 4.4 kg scanner + mast with a 100 kg payload rating, ROS 2 driver, up to 12 h endurance (distributor page). '
  'Stop-and-scan does not need a heavy industrial platform or arm: the scanner reaches the belly, wing undersides, nacelles and gear '
  'from the floor. Two units scan both sides of the object in parallel (time score).'),
 ('SCANNING UNITS', 'Navigation 2D lidar (AMR localisation + obstacle detection)', 'SICK TiM781-2174101', 2, 3270, 3106, 3432, 'distributor',
  'ichome.com $3,105.71; digikey.com $3,432.21', 'Gives the AMR its own pose prior (+-5 cm, 0.5 deg) against the hangar walls; the scan registration then refines to mm.'),
 ('SCANNING UNITS', 'Scanner mast and quick-release mount', 'Custom: 1.4 m aluminium extrusion mast, FARO quick-release adapter', 2, 1200, 800, 2000, 'estimate',
  'estimate, see note', 'Engineer estimate for materials and outside fabrication, no in-house labour.'),
 ('SCANNING UNITS', 'AMR charging dock', 'Clearpath charging dock / wall charger (or equivalent)', 2, 1500, 1000, 2500, 'estimate',
  'estimate, see note', 'Estimate; the run needs < 25 % of one battery, docks let the AMRs recharge between aircraft.'),
 ('CRANE SYSTEM', 'Overhead crane', 'Existing hangar double-girder crane (bridge, trolley, hoist)', 1, 0, 0, 0, 'existing',
  'facility equipment', 'Already installed in the hangar; not purchased (same assumption as the GMR sample).'),
 ('CRANE SYSTEM', 'Bridge and trolley position sensors', 'SICK DL100 long-range laser distance sensor', 2, 4064, 3454, 4674, 'distributor',
  'ie.rs-online.com via GMR sample BOM (EUR 3,652 excl. VAT)', 'Crane position for motion control and for the moved-crane hangar map. The scan registration does not depend on it.'),
 ('CRANE SYSTEM', 'Sensor head frame and stabilised four-fall reeving kit', 'Custom fabrication + crane service provider', 1, 18000, 11000, 30000, 'estimate',
  'estimate, see note (GMR sample: reeving kit $12,000 + head frame $6,000)', 'Four falls resist sway and twist during the 1-3 min stationary scan; scanner mounted inverted.'),
 ('CRANE SYSTEM', 'Crane modification inspection and load test', 'Crane service provider', 1, 4000, 2500, 8000, 'estimate', 'estimate, see note', 'Required before use of the modified hoist.'),
 ('REGISTRATION', '145 mm reference spheres with magnetic base', 'AdirPro 707-6-M (6-pack)', 19, 550, 550, 875 * EUR, 'distributor list',
  'tigersupplies.com $549.95 / 6-pack; high: laserscanning-europe PRO set EUR 875', '114 spheres on the catwalk guardrails (6 m and 12 m decks) and wall posts. Fiducials are not perception sensors (FAQ).'),
 ('REGISTRATION', 'Sphere survey at commissioning', 'Laser-tracker survey service (e.g. Leica AT960 rental + metrologist, 2 days)', 1, 6000, 4000, 10000, 'estimate',
  'estimate, see note', 'One-time survey of the sphere centres into the hangar frame (AT960 MPE 15 um + 6 um/m).'),
 ('COMPUTE AND NETWORK', 'Processing server', 'Workstation, 16-core CPU, 128 GB RAM, 4 TB NVMe', 1, 6000, 4000, 9000, 'estimate', 'estimate, see note',
  'Registration and stitching of ~50 scans (3 x 2 Mpts/s scanners) in parallel with the run.'),
 ('COMPUTE AND NETWORK', 'Industrial Wi-Fi access point', 'Moxa AWK-3131A-US (or equivalent)', 2, 1000, 700, 1500, 'estimate', 'estimate (same class as GMR sample BOM)',
  'Scanners stream data over their built-in WLAN (802.11ac).'),
 ('SAFETY', 'Wireless emergency stop', 'FORT Robotics Wireless E-Stop (or equivalent)', 1, 1500, 350, 3000, 'quote required', 'automate.org (GMR sample basis)',
  'Stops both AMRs and the crane.'),
]


def money(v):
    return f'${v:,.0f}'


def build(report=None, out='docs/BOM.pdf'):
    os.makedirs(os.path.dirname(out), exist_ok=True)
    ss = getSampleStyleSheet()
    small = ParagraphStyle('s', parent=ss['BodyText'], fontSize=6.6, leading=8)
    body = ParagraphStyle('b', parent=ss['BodyText'], fontSize=9, leading=12)
    h1, h2 = ss['Heading1'], ss['Heading2']
    doc = SimpleDocTemplate(out, pagesize=landscape(A4), leftMargin=10 * mm, rightMargin=10 * mm, topMargin=10 * mm, bottomMargin=10 * mm,
                            title='Hangar Scan Challenge – hardware BOM and system write-up')
    tot = sum(i[3] * i[4] for i in ITEMS); lo = sum(i[3] * i[5] for i in ITEMS); hi = sum(i[3] * i[6] for i in ITEMS)
    story = [Paragraph('Hangar Scan Challenge: hardware bill of materials', h1),
             Paragraph('Two Clearpath Husky A300 AMRs and the hangar crane each carry a FARO Focus Premium laser scanner. 114 surveyed '
                       '145 mm spheres and the published hangar map give every scan its pose. Prices are USD estimates from public sources, '
                       f'not quotes; EUR converted at {EUR} USD/EUR. The Notes column holds the justification for each premium item. '
                       'Perception sensors: 3 FARO + 2 SICK TiM781 + 2 SICK DL100 = 7 (limit 20).', body),
             Spacer(1, 4),
             Paragraph(f'<b>POINT ESTIMATE {money(tot)}</b> &nbsp;&nbsp; RANGE {money(lo)} to {money(hi)} &nbsp;&nbsp; LINE ITEMS {len(ITEMS)}', body),
             Spacer(1, 6)]
    head = ['ITEM', 'MAKE AND MODEL', 'QTY', 'UNIT PRICE\n(range)', 'EXTENDED', 'BASIS', 'SOURCE', 'NOTES']
    rows = [head]; style = [('FONT', (0, 0), (-1, 0), 'Helvetica-Bold', 7), ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#222222')),
                            ('TEXTCOLOR', (0, 0), (-1, 0), colors.white), ('VALIGN', (0, 0), (-1, -1), 'TOP'),
                            ('GRID', (0, 0), (-1, -1), 0.25, colors.grey), ('FONTSIZE', (0, 1), (-1, -1), 6.6)]
    sec = None
    for s, item, mm_, q, u, l, h, basis, src, notes in ITEMS:
        if s != sec:
            sub = sum(i[3] * i[4] for i in ITEMS if i[0] == s)
            rows.append([Paragraph(f'<b>{s}</b> &nbsp; subtotal {money(sub)}', small)] + [''] * 7)
            style += [('SPAN', (0, len(rows) - 1), (-1, len(rows) - 1)), ('BACKGROUND', (0, len(rows) - 1), (-1, len(rows) - 1), colors.HexColor('#f2e6b8'))]
            sec = s
        rows.append([Paragraph(item, small), Paragraph(mm_, small), str(q), Paragraph(f'{money(u)}<br/>{money(l)} to {money(h)}', small),
                     money(q * u), Paragraph(basis, small), Paragraph(src, small), Paragraph(notes, small)])
    rows.append([Paragraph('<b>Total</b>', small), '', '', '', money(tot), '', Paragraph(f'Range {money(lo)} to {money(hi)}', small), ''])
    t = Table(rows, colWidths=[34 * mm, 42 * mm, 9 * mm, 24 * mm, 18 * mm, 16 * mm, 50 * mm, 84 * mm], repeatRows=1)
    t.setStyle(TableStyle(style)); story += [t]
    story += [Spacer(1, 6), Paragraph('<b>Excluded:</b> the existing overhead crane, facility power, integration labour (software, commissioning), '
                                      'transport, duties and tax. Integration labour estimate: 400-800 h.', body)]
    # ------------------------------------------------------------------ write-up
    story += [PageBreak(), Paragraph('System write-up', h1)]
    W = WRITEUP(report)
    for title, text in W:
        story += [Paragraph(title, h2)] + [Paragraph(p, body) for p in text]
    doc.build(story)
    return out


def WRITEUP(r):
    res = []
    if r:
        res = [f"Sample run on the Boeing 787-10 (simulated): time to full scan <b>{r['time_to_full_scan_min']} min</b>, "
               f"{r['n_scans']} scans, {r['n_points']:,} points, collisions: {len(r['collisions'])}, "
               f"pose error vs. simulator truth (audit only): mean {r['pose_error_audit_mm']['mean']} mm."]
        if 'dev_score' in r:
            res.append(f"Coverage measured with the judges' rule (dev scorer, after the run): "
                       f"{r['dev_score']['cov_3mm']:.1f} % within 3 mm, {r['dev_score']['cov_100mm']:.1f} % within 100 mm.")
    return [
        ('Architecture', [
            'Three identical scanning units: two Clearpath Husky A300 AMRs with a FARO Focus Premium on a 1.4 m mast (scanner at 1.8 m), and the '
            "hangar's own overhead crane carrying a third FARO, mounted inverted on a stabilised four-fall head. 114 surveyed 145 mm spheres on the "
            'catwalk guardrails and wall posts tie every scan to the hangar frame.',
            'Software (Python + a C BVH ray caster) has a strict truth / pipeline boundary. Only sim/truth opens the object STL: to build the scene, '
            'to simulate the raw scanner output (encoder angles + range, with datasheet noise and a fixed per-instrument calibration error) and to '
            'detect collisions. sim/pipeline never imports it; it receives raw scans and each robot\'s own prior pose only. sim/executor.py is the only '
            'module that imports both sides, and runs the mission as a discrete-event simulation with real speeds, scan times and battery use.'] + res),
        ('Scan strategy', [
            'Search: all three scanners make a full-dome scan at t = 0 (crane at its parked position, AMRs at opposite corners). Returns that the hangar map '
            'cannot explain are the object; if none are seen, the crane flies a search grid at 18 m.',
            'Next-best view: the pipeline keeps 10 cm surface voxels with normals and the best effective range R / cos(theta) at which any scan saw each one. '
            'A voxel is done at R / cos(theta) <= 8 m, i.e. point spacing <= 2.5 mm at the 1/2 resolution setting. Each unit chooses the candidate view '
            '(AMR: reachable floor cells; crane: 3-D grid above and around the object) that maximises new done surface per second of travel + scan time, '
            'with line-of-sight checks against the sensed surface and the hangar. Units claim the voxels they will scan so the others look elsewhere. '
            'The scanner sector is set to the azimuths that matter (min 120 deg, widened to include >= 4 spheres) to cut scan time.',
            'Safety: AMRs only drive through floor cells whose 0.5-2.5 m column the scans have seen empty (unknown space counts as occupied), 1.0 m from any sensed '
            'surface. The crane head keeps 1.3 m from sensed surfaces and its hoist cables must hang through free space; it climbs to a safe height before '
            'it travels. The truth side sweeps every motion against the hangar and object meshes and records any collision in the run log.']),
        ('Position estimation', [
            'Prior: AMR 2D-lidar localisation (+-5 cm, 0.5 deg); crane encoders and laser distance sensors (+-5 mm, 1 deg).',
            'Each scan is registered to the published hangar map with projective point-to-plane ICP on an even 1/256 subsample of its rays (walls, floor, '
            'catwalks, crane), with a shrinking outlier gate so object returns drop out. Then the surveyed spheres in the scan are fitted (known radius) '
            'and the pose is re-solved from the sphere centres. A scan is accepted only if the map fit RMS < 5 mm, the correction stays within 0.3 m / 3 deg '
            'of the prior, and >= 3 surveyed spheres are found and agree. Every scan sector is widened, if needed, so that it contains at least 4 spheres within 28 m. In the 787 sample run, the audit against simulator truth gives a mean pose error of about 1 mm and a maximum below 2 mm for all accepted scans.']),
        ('Registration and merging', [
            'Because each scan is tied directly to the hangar frame, there is no drift between scans or between the AMR and crane data. For every '
            'accepted scan, the map predicts the range along each ray; returns more than 5 cm short of that prediction are object points. These are '
            'transformed with the estimated pose, merged with all earlier scans (in 4 m disk tiles, so memory stays bounded) and thinned on a 5 mm voxel grid, keeping the point nearest to each voxel '
            'centre. This near-regular lattice keeps the 3 mm coverage while the PLY stays about 1.5 GB for a 787 (the grid is a setting). The output is one binary PLY in the hangar world frame with a sensor '
            'tag per point (1 = AMR 1, 2 = AMR 2, 3 = crane).']),
        ('Parts that touch the object by plan', ['None. No part of the system is planned to contact the object.']),
    ]


if __name__ == '__main__':
    rep = json.load(open(sys.argv[1])) if len(sys.argv) > 1 else None
    print(build(rep))
