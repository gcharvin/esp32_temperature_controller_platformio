# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""Front controls and positive location for stacked controllers, in mm."""
import json
import math

import cadquery as cq

import build_enclosure_v18 as compact
from build_enclosure import OUT, P, box, cyl, fuse, _overlap
from build_enclosure_v15 import contacts, preview
from build_enclosure_v17 import DEPTH, HEIGHT, WALL, z_cylinder
from build_enclosure_v18 import RIM, item, bounds, on_bed

WIDTH = 132
ENCODER = (120, 24)
LIGHT = (120, 54)
SENSOR_Y = 7
REVEAL = .45
# 3M SJ5012, nominal, not compressed. All feet sit on the flat bottom.
FOOT_D, FOOT_H = 12.7, 3.6
OFFSET = 14
SOCKET_D, SINK, LEAD = 14.5, 1.2, .45
PITCH = HEIGHT+FOOT_H-SINK
CORNERS = [(x, y) for x in (OFFSET, WIDTH-OFFSET) for y in (OFFSET, DEPTH-OFFSET)]
FOLDER = OUT/'parts_v19'


def front(shell, lid):
    x, z = ENCODER
    shell = shell.cut(cyl(x, -.1, z, 3.6, WALL+.2))
    x, z = LIGHT
    module = P['light_sensor']
    height, width, thickness = module['module_pcb_mm']  # portrait
    left, low, top = x-width/2, z-height/2, z+height/2
    # Shallow circular reveal and a continuous optical skin.
    shell = shell.cut(cyl(x, -.1, z, 4.2, REVEAL+.1))
    shell = shell.cut(cyl(x, REVEAL+module['membrane_mm'], z, 4.2, WALL))
    for edge, sign in ((left, 1), (left+width, -1)):
        origin = min(edge-2.25*sign, edge+1*sign)
        # 45 degree start above the encoder, keeping the nut and shaft accessible.
        rail = (cq.Workplane('YZ', origin=(origin, 0, low))
                .polyline([(WALL-.1, -8.6), (10.5, -1), (10.5, height),
                           (WALL-.1, height)]).close().extrude(3.25))
        groove = box(min(edge-.3*sign, edge+1.1*sign), SENSOR_Y-.3, low,
                     1.4, thickness+.6, height+.1)
        shell = shell.union(rail.cut(groove))
        lid = lid.union(box(min(edge, edge+sign*3), SENSOR_Y-.2, top+.5,
                            3, thickness+.4, RIM-top-.4))
    return shell, lid, [
        item('BH1750_PCB', box(left, SENSOR_Y, low, width, thickness, height), 'controls', 'pcb'),
        item('BH1750_sensor', box(x-.8, SENSOR_Y-.8, z-1.5, 1.6, .8, 3), 'controls', 'chip')]


def socket(lid, x, y):
    """1.8 mm of material left beneath each pocket, reinforced on the inside."""
    lid = lid.union(z_cylinder(x, y, HEIGHT-SINK-1.8, 8.7, SINK+1.8-compact.COVER+.1))
    pocket = z_cylinder(x, y, HEIGHT-SINK, SOCKET_D/2, SINK+.1)
    lead = cq.Solid.makeCone(SOCKET_D/2, SOCKET_D/2+LEAD+.1, LEAD+.1,
                             cq.Vector(x, y, HEIGHT-LEAD))
    return lid.cut(pocket).cut(lead)


def template():
    """Lay the thin web on the inverted base, with two fences against the corner."""
    plate = box(-2.2, -2.2, 0, 27, 27, 1.5).edges('|Z').fillet(2)
    plate = plate.cut(z_cylinder(OFFSET, OFFSET, -.1, 6.8, 1.7))
    return fuse([plate, box(-2.2, 1, 1.4, 2.2, 22, 4.1),
                 box(1, -2.2, 1.4, 22, 2.2, 4.1)])


def build():
    shell, lid, latches = compact.chassis(WIDTH)
    shell, lid, light = front(shell, lid)
    parts = compact.electronics(front_encoder=ENCODER)+light
    for i, (x, y) in enumerate(CORNERS, 1):
        lid = socket(lid, x, y)
        parts.append(item(f'Bumpon_SJ5012_{i}', z_cylinder(x, y, -FOOT_H, FOOT_D/2, FOOT_H),
                          'feet', (.15, .16, .17)))
    return compact.mount_boards(shell, lid, latches, parts, compact.blank_panel(width=WIDTH))


def validate(printed, parts, clips, latches, width=WIDTH, corners=CORNERS, rear=None, sensor_y=68.2):
    if rear is None:
        rear = dict(compact.PORTS, USB=compact.USB, SW1=compact.SWITCH)
    checks = compact.validate_core(printed, parts, clips, latches, width, lid_controls=False,
                                   switch=rear['SW1'], sensor_y=sensor_y)
    shell, lid = [p['shape'] for p in printed[:2]]
    hardware = printed+parts
    sensor = [p for p in parts if p['name'].startswith('BH1750')]
    encoder = [p for p in parts if p['name'].startswith('Encoder_')]
    open_case = [p for p in hardware if p['group'] != 'lid']
    checks['slide_sensor'] = contacts(compact.upward(sensor), [p for p in open_case if p not in sensor])
    assert _overlap(sensor[0]['shape'].translate((0, 0, .8)), lid) > .1
    assert _overlap(sensor[0]['shape'].translate((0, 0, -.3)), shell) > .1
    x, z = LIGHT
    skin = _overlap(box(x-.5, 0, z-.5, 1, WALL, 1), shell)
    assert math.isclose(skin, P['light_sensor']['membrane_mm'], abs_tol=1e-6)
    body = bounds(next(p for p in encoder if p['name']=='Encoder_body_TBD'))
    swept = box(body.xmin, body.ymin, body.zmin, body.xlen, body.ylen+18, body.zlen)
    checks['encoder_insertion'] = contacts([dict(name='PEC11', shape=swept)],
                                           [p for p in open_case if p not in encoder])
    x, z = ENCODER
    assert _overlap(cyl(x, -.1, z, 3.5, WALL+.2), shell) < 1e-5
    feet = [p for p in parts if p['group']=='feet']
    checks['flat_base'] = contacts(feet, printed)
    # Only feet can enter the lower unit's bounding slab. Verify the entire
    # vertical approach using the largest diameter in the vendor tolerance.
    assert all(bounds(p).zmax <= HEIGHT+1e-5 for p in hardware)
    assert all(bounds(p).zmin >= -1e-5 for p in hardware if p not in feet)
    upper = [dict(p, shape=p['shape'].translate((0, 0, PITCH))) for p in feet]
    checks['stacked_feet'] = contacts(upper, hardware)
    for i, (x, y) in enumerate(corners, 1):
        travel = z_cylinder(x, y, HEIGHT-SINK, (FOOT_D+.5)/2, 10)
        checks[f'guide_{i}'] = contacts([dict(name='max_diameter', shape=travel)], printed)
        foot = upper[i-1]['shape']
        assert _overlap(foot.translate((0, 0, -.1)), lid) > 10
        assert _overlap(foot.translate((1.2, 0, 0)), lid) > .1
        pad = z_cylinder(x, y, 0, FOOT_D/2, .1)
        assert math.isclose(_overlap(pad, shell), pad.val().Volume(), abs_tol=1e-5)
    assert _overlap(template().translate((0, 0, -1.5)), shell) < 1e-5
    return dict(case_mm=[width, DEPTH, HEIGHT], front_x_z_mm=dict(BH1750=LIGHT, encoder=ENCODER),
                rear_x_z_mm=rear,
                boards_z_mm=[compact.v17.PCB_TOP, compact.B_TOP],
                feet_centers_mm=corners, foot_mm=[FOOT_D, FOOT_H], pocket_mm=[SOCKET_D, SINK],
                gap_mm=round(PITCH-HEIGHT, 2), pitch_mm=PITCH, two_units_mm=2*PITCH+SINK,
                collisions_mm3=checks)


def export_tools(folder=FOLDER):
    # The gauge indexes either way around the four identical corners.
    jig = on_bed(template())
    piece = box(0, 0, RIM, 2*OFFSET, 2*OFFSET, compact.COVER).edges('|Z').fillet(4)
    coupon = on_bed(socket(piece, OFFSET, OFFSET), 180)
    for name, part in [('92_Gabarit_pied', jig), ('93_Essai_logement', coupon)]:
        assert part.val().isValid() and len(part.val().Solids()) == 1
        for ext in ('stl', 'step'):
            cq.exporters.export(part, str(folder/f'{name}.{ext}'), tolerance=.04)
    trial = cq.Compound.makeCompound([jig.val(), coupon.translate((36, 0, 0)).val()])
    cq.exporters.export(trial, str(folder/'Essai_pied_et_gabarit.3mf'), tolerance=.04)


def export_views(printed, parts, tag='v19', width=WIDTH):
    unit = printed+parts
    pair = unit+[dict(p, name='Upper_'+p['name'], shape=p['shape'].translate((0, 0, PITCH)))
                 for p in unit]
    for suffix, items in [('unit', unit), ('printed_parts', printed), ('pair', pair)]:
        assembly = cq.Assembly(name=f'Enclosure_{tag}_'+suffix)
        for part in items:
            assembly.add(part['shape'], name=part['name'], color=cq.Color(*part['color']))
        path = OUT/f'enclosure_{tag}_{suffix}.step'
        assembly.export(str(path))
        assert cq.importers.importStep(str(path)).val().isValid(), path
    preview(f'preview_{tag}_pair.png', pair, (240, -340, 208), (66, 75, 70))
    preview(f'preview_{tag}_closed.png', unit, (235, -240, 235), (66, 75, 35))
    preview(f'preview_{tag}_open.png', [p for p in unit if p['group']!='lid'],
            (215, 260, 345), (66, 75, 35))
    preview(f'preview_{tag}_rear.png', unit, (192, 390, 160), (66, 75, 35))
    crop = box(width-26, 0, RIM-4, 26, OFFSET, 16)
    detail = [dict(p, shape=p['shape'].intersect(crop)) for p in pair
              if p['group'] in ('shell', 'lid', 'feet') and _overlap(p['shape'], crop) > 1e-5]
    preview(f'preview_{tag}_foot.png', detail, (120, 110, 82), (120, 8, 73))


if __name__ == '__main__':
    printed, parts, clips, latches = build()
    report = validate(printed, parts, clips, latches)
    failures = {k: v for k, v in report['collisions_mm3'].items() if v}
    assert not failures, failures
    compact.export_parts(printed, FOLDER, WIDTH)
    export_tools()
    export_views(printed, parts)
    (OUT/'validation_v19.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
