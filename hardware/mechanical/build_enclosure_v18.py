# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""Compact controller, dimensions in mm from the front left bottom corner."""
import json
import math

import cadquery as cq

import build_enclosure as base
import build_enclosure_v17 as v17
from build_enclosure import OUT, P, LAYOUT, box, cyl, cyl_x, fuse, _overlap
from build_enclosure_v15 import LCD_RECESS_OFFSET, contacts, preview, slots
from build_enclosure_v17 import DEPTH, HEIGHT, WALL, z_cylinder

WIDTH = 114
FLOOR, SIDE, COVER = 1.8, 2.1, 2.1
RIM = HEIGHT - COVER
A_LEFT, B_LEFT, B_FRONT, B_TOP = 16, 10, 42.5, 40
USB = (23, 45)
SWITCH = (93, 47)
PORTS = {'POWER_24V': (93, 23), 'HEATER': (52, 45), 'NTC_PROBE': (23, 21)}
ENCODER = (85, 29)
LIGHT = (32, 26.4)
RAIL_PLAY, BACK_PLAY, LID_PLAY = .35, .25, .35
EDGE, BEVEL = 8, 2
PANEL_HEIGHT = RIM - FLOOR - LID_PLAY
PARTS = OUT/'parts_v18'
ORIGIN, Z = (0, 0, 0), (0, 0, 1)


def rotate(shape, angle):
    return shape.rotate(ORIGIN, Z, angle)


def board_position(shape, group):
    flat = v17.flat(shape, group)
    x, y, _ = v17.LAY_FLAT[group]
    if group == 'A':
        return flat.translate((A_LEFT-x, 0, 0))
    length = LAYOUT['boards'][1]['board_mm'][0]
    return rotate(flat.translate((-x, -y, 0)), 90).translate(
        (B_LEFT+length, B_FRONT, B_TOP-v17.PCB_TOP))


def item(name, shape, group, color):
    return dict(name=name, shape=shape, group=group, color=base.COLORS.get(color, color))


def electronics(front_encoder=None):
    base.PARTS.clear()
    base.add_electronics()
    result = []
    for part in base.PARTS:
        if not part['physical']:
            continue
        name, group, shape = part['name'], part['group'], part['shape']
        if group in ('A', 'B'):
            shape = board_position(shape, group)
        elif name.startswith('Encoder_'):
            x, y = LAYOUT['assembly']['encoder_center_x_y_mm']
            shape = shape.translate((-x, 0, y-base.H))
            if front_encoder is None:
                shape = shape.rotate(ORIGIN, (1, 0, 0), -90).translate((*ENCODER, HEIGHT))
            else:
                shape = shape.translate((front_encoder[0], 0, front_encoder[1]))
            group = 'controls'
        elif group == 'LCD':
            shape = shape.translate((0, LCD_RECESS_OFFSET, -v17.LCD_DROP))
        elif group == 'rear':
            port = next(p for p in P['bulkheads'] if p['name'] in name)
            x, z = PORTS[port['name']]
            shape = shape.translate((x-port['center_x_mm'], DEPTH-base.D, z-port['center_z_mm']))
        elif name == 'USB_C_PANEL_DATA_EXTENSION_TBD':
            usb = P['usb_service']
            shape = rotate(shape, 90).translate((USB[0]+usb['center_depth_mm'],
                                                DEPTH-base.W, USB[1]-usb['center_z_mm']))
            group = 'rear'
        elif name == 'USB_C_DEVKIT_MALE_PLUG_TBD':
            shape = board_position(shape, 'A')
        else:
            raise ValueError(name)
        result.append(dict(part, shape=shape, group=group))
    return result + v17.rear_switch_reference(*SWITCH)


def rear_outline(channel=False, width=WIDTH):
    """The panel flares inward at 45 degrees. Both rails are open at the top."""
    outer = EDGE - (RAIL_PLAY if channel else 0)
    inner = outer-BEVEL
    front = DEPTH-WALL-(BACK_PLAY if channel else 0)
    left = [(inner, front), (inner, DEPTH-BEVEL), (outer, DEPTH)]
    if channel:
        left.append((outer, DEPTH+1))
    return left + [(width-x, y) for x, y in reversed(left)]


def blank_panel(height=PANEL_HEIGHT, width=WIDTH):
    return (cq.Workplane('XY', origin=(0, 0, FLOOR))
            .polyline(rear_outline(width=width)).close().extrude(height))


def drill(panel):
    panel = v17.cut_switch_opening(panel, SWITCH[0], DEPTH, SWITCH[1])
    panel = panel.cut(cyl(USB[0], DEPTH-WALL-.1, USB[1],
                          P['usb_service']['hole_diameter_mm']/2, WALL+.2))
    for port in P['bulkheads']:
        x, z = PORTS[port['name']]
        panel = panel.cut(cyl(x, DEPTH-WALL-.1, z, port['hole_diameter_mm']/2, WALL+.2))
        if port.get('counterbore_diameter_mm'):
            web = port['mounting_web_mm']
            panel = panel.cut(cyl(x, DEPTH-WALL+web, z,
                                  port['counterbore_diameter_mm']/2, WALL-web+.1))
    return panel


def chassis(width=WIDTH, vent_centers=None, sensor_y=68.2):
    shell = box(0, 0, 0, width, DEPTH, RIM).edges('|Z').fillet(4)
    shell = shell.cut(box(SIDE, WALL, FLOOR, width-2*SIDE, DEPTH-WALL-5.5, HEIGHT))
    shell = shell.cut(box(11, DEPTH-6, FLOOR, width-22, 7, HEIGHT))
    rail = cq.Workplane('XY', origin=(0, 0, FLOOR)).polyline(rear_outline(True, width))
    shell = shell.cut(rail.close().extrude(HEIGHT))
    # Locally keep the original thickness for the lid hooks and the TMP117 clamp.
    for x in (2, width-3):
        for y in (20, 124):
            shell = shell.union(box(x, y, FLOOR-.1, 1, 11, RIM-FLOOR+.1))
    shell = shell.union(box(2, sensor_y-15.2, FLOOR-.1, 1, 30, 32))
    # Keep the original pattern for v18 through v20.
    if vent_centers is None:
        rows = [(8, [33+6.4*i for i in (0, 3, 4, 5, 6, 7, 8, 9)]),
                (42, [33+12.8*i for i in range(8)])]
    else:
        rows = [(8, vent_centers), (42, vent_centers)]
    holes = []
    for x in (-.1, width-WALL-.1):
        for z, centers in rows:
            for y in centers:
                holes.append(cq.Workplane('YZ', origin=(x, y, z+6.5))
                             .slot2D(13, 3.2, 90).extrude(WALL+.2).val())
    shell = shell.cut(cq.Compound.makeCompound(holes))
    # Recess and through opening are unchanged relative to the LCD.
    win = P['lcd_window_mm']
    w, h = win['width'], win['height']
    x = win['center_x']-w/2
    z = win['center_z']-v17.LCD_DROP-h/2
    shell = shell.union(box(x-2, WALL-.1, z-2, w+4, LCD_RECESS_OFFSET+.1, h+4))
    # Support the full lower lip progressively instead of cantilevering 2.6 mm
    # into the air along the length of the display.
    ramp = (cq.Workplane('YZ', origin=(x-2, 0, z-2))
            .polyline([(WALL-.1, -LCD_RECESS_OFFSET-.1), (WALL+LCD_RECESS_OFFSET, 0),
                       (WALL-.1, 0)]).close().extrude(w+4))
    shell = shell.union(ramp)
    shell = shell.cut(box(x, -.1, z, w, WALL+LCD_RECESS_OFFSET+.2, h))
    face = 15.1+LCD_RECESS_OFFSET
    shell = fuse([shell, box(3.2, 11.5, FLOOR-.1, 5.65, 9.7, 4),
                  box(105.15, 11.5, FLOOR-.1, 5.65, 9.7, 4),
                  *slots(8, 98, face, 8, 60, 1.6, lcd=True)])
    for sx in (4.5, 107):
        shell = shell.union(box(sx, WALL-.2, FLOOR-.1, 2.3, 12.4, 65))
    lid = box(0, 0, RIM, width, DEPTH, COVER).edges('|Z').fillet(4)
    for sx in (13, 93):
        lid = lid.union(box(sx, face-2.3, 68.6, 8, 2.7, RIM-68.5))
    # Register the rear edge against plug insertion loads between the rails.
    lid = lid.union(box(14, DEPTH-WALL-BACK_PLAY-1.8, RIM-2, width-28, 1.8, 2.1))
    shell = shell.union(box(34, DEPTH-WALL-BACK_PLAY-1.8, FLOOR-.1, 46, 1.8, 2.5))
    return v17.clip_lid(shell, lid, width=width, underside=RIM)


def controls(lid):
    # Restore the original 3 mm panel thickness locally around the M7 bushing.
    lid = lid.union(z_cylinder(*ENCODER, HEIGHT-WALL, 11, WALL-COVER+.1))
    lid = lid.cut(z_cylinder(*ENCODER, HEIGHT-WALL-.1, 3.6, WALL+.2))
    cx, cy = LIGHT
    config = P['light_sensor']
    w, h, t = config['module_pcb_mm']
    z, y = 65, cy-h/2
    membrane = config['membrane_mm']
    lid = lid.cut(z_cylinder(cx, cy, RIM-.1, 4.2, COVER-membrane+.1))
    # Slide the breakout towards the rear. Once the lid is closed the LCD PCB
    # sits across the entry, leaving the central rear edge clear for its header.
    for edge, sign in ((cx-w/2, 1), (cx+w/2, -1)):
        lo = min(edge-2.6*sign, edge+1.2*sign)
        rail = box(lo, y, z-.3-1.5, 3.8, h+2, RIM-z+1.9)
        slot = box(min(edge-.3*sign, edge+1.3*sign), y-.1, z-.3, 1.6, h+.4, t+.6)
        lid = lid.union(rail.cut(slot))
    return lid, [item('BH1750_PCB', box(cx-w/2, y, z, w, h, t), 'controls', 'pcb'),
                 item('BH1750_sensor', box(cx-1.5, cy-.8, z+t, 3, 1.6, .8), 'controls', 'chip')]


def build():
    parts = electronics()
    shell, lid, latches = chassis()
    lid, light = controls(lid)
    parts.extend(light)
    return mount_boards(shell, lid, latches, parts, blank_panel())


def mount_boards(shell, lid, latches, parts, panel, drill_panel=drill):
    boards = {p['group']: p['shape'] for p in parts if p['name'] in ('PCB_A', 'PCB_B')}
    shell, clips = v17.edge_mounts(shell, {'A': boards['A']}, floor=FLOOR)
    # Work in B's local frame so the original diagonal stops and pivot clips
    # stay on the same copper-free edges after rotation.
    shell, upper = v17.edge_mounts(rotate(shell, -90), {'B': rotate(boards['B'], -90)},
                                   top=B_TOP, floor=FLOOR)
    shell = rotate(shell, 90)
    for group, clip, (x, y, z), angle in upper:
        clips.append((group, rotate(clip, 90), (-y, x, z), angle))
    b = boards['B'].val().BoundingBox()
    for y in (b.ymin+2.7, b.ymax-2.7):
        shell = shell.union(box(SIDE-.1, y-2, FLOOR-.1, B_LEFT-SIDE-4.7, 4, B_TOP-FLOOR))
    printed = [item('01_Coque', shell.clean(), 'shell', 'shell'),
               item('02_Couvercle', lid.clean(), 'lid', 'rear'),
               item('03_Dos_connectique', drill_panel(panel), 'panel', (.24, .45, .55))]
    for i, (group, clip, _, _) in enumerate(clips, 1):
        printed.append(item(f'Clip_{group}_{i}', clip, 'clip', 'tray'))
    return printed, parts, clips, latches

def bounds(part):
    return base._shape(part['shape']).BoundingBox()


def upward(parts):
    """Conservative boxes for straight vertical insertion of unconnected hardware."""
    result = []
    for part in parts:
        b = bounds(part)
        result.append(dict(part, shape=box(b.xmin, b.ymin, b.zmin, b.xlen, b.ylen, HEIGHT+b.zlen)))
    return result


def rear_modules(parts):
    # A connector can contain its own nut, washer, moving rocker, etc.
    groups = {}
    for p in parts:
        if p['group'] == 'rear':
            key = next(k for k in (*PORTS, 'USB', 'SW1') if k in p['name'])
            groups.setdefault(key, []).append(p)
    return groups


def service_checks(hardware):
    checks = {}
    for group, board in zip(('A', 'B'), LAYOUT['boards'], strict=True):
        ax, ay, face = LAYOUT['assembly'][group+'_board_origin_x_y_d_mm']
        for row in board['components']:
            ref = row['reference']
            name = group+'_'+ref
            obstacles = [p for p in hardware if p['group'] not in ('lid', 'controls')
                         and p['name'] != name+'_ENVELOPE']
            if ref not in ('J1', 'J6', 'J7', 'J2', 'J3'):
                continue
            angle = math.radians(row['rotation_deg'])
            y = face+row['height_mm']+.02
            if group == 'B' and ref in ('J2', 'J3'):
                ox, oy = row['origin_mm']
                for pin in range(2):
                    x = ax+ox+pin*5.08*math.cos(angle)
                    z = base.H-ay-oy+pin*5.08*math.sin(angle)
                    tool = cyl(x, y, z, 3, 75).union(cyl(x, y+74.9, z, 13, 70))
                    label = f'driver_{ref}.{pin+1}'
                    checks[label] = contacts([dict(name=label, shape=board_position(tool, group))], obstacles)
            if ref in ('J1', 'J6', 'J7'):
                spec = P['JST_service']
                circuits = {'J1': 2, 'J6': 3, 'J7': 6}[ref]
                x, z, w, h = row['bounds_mm']
                margin = 2*spec['envelope_margin_each_side_mm']
                pw = (circuits-1)*spec['pitch_mm']+spec['width_end_allowance_mm']+margin
                ph = spec['depth_mm']+margin
                if abs(math.sin(angle)) > .5:
                    pw, ph = ph, pw
                plug = box(ax+x+(w-pw)/2, y, base.H-ay-z-(h+ph)/2, pw, 35, ph)
                checks['JST_'+name] = contacts([dict(name=name, shape=board_position(plug, group))], obstacles)
    return checks


def validate_core(printed, parts, clips, latches, width, lid_controls, switch=SWITCH, sensor_y=68.2):
    hardware = printed+parts
    by_name = {p['name']: p for p in hardware}
    shell, lid, panel = printed[:3]
    checks = {'printed_fit': contacts(printed, hardware)}
    groups = {g: [p for p in parts if p['group'] == g]
              for g in ('A', 'B', 'LCD', 'rear', 'USB', 'controls')}
    fixed = [shell]
    for g, items in groups.items():
        checks['fit_'+g] = contacts(items, fixed)
        fixed.extend(items)
    modules = rear_modules(parts)
    fixed = []
    for name, items in modules.items():
        checks['rear_'+name] = contacts(items, fixed)
        fixed.extend(items)
    lugs = box(switch[0]-10, DEPTH-WALL-v17.SWITCH_REAR_ENVELOPE-9, switch[1]-12, 20, 9, 24)
    checks['switch_wiring'] = contacts([dict(name='SW1_lugs', shape=lugs)],
                                       [p for p in hardware if p not in modules['SW1']])
    # Reserve the v17 clip-on thermometer envelope and its rear cable exit.
    thermometer = [dict(name='TMP117_mount', shape=box(3, sensor_y-12.7, 8.1, 11.6, 25.4, 23.8)),
                   dict(name='TMP117_plug', shape=box(11.6, sensor_y+12.7, 19, 4.5, 14, 8))]
    checks['TMP117_space'] = contacts(thermometer, hardware)
    for y in (sensor_y-9.6, sensor_y+9.6):
        assert _overlap(cyl_x(-.1, y, 11.6, 1.25, 3.2), shell['shape']) < 1e-5
    checks.update(service_checks(hardware))
    open_clips = []
    for part, (group, clip, pivot, angle) in zip(printed[3:], clips, strict=True):
        end = (*pivot[:2], pivot[2]+1)
        states = [dict(part, shape=clip.rotate(pivot, end, angle*i/18)) for i in range(1, 19)]
        checks['rotation_'+part['name']] = contacts(states, [p for p in hardware if p is not part])
        open_clips.append(states[-1])
        pcb = by_name['PCB_'+group]['shape']
        assert _overlap(clip, pcb.translate((0, 0, .7))) > .1
    for group in ('A', 'B'):
        pcb = by_name['PCB_'+group]['shape']
        for direction in ((.6, 0, 0), (-.6, 0, 0), (0, .6, 0), (0, -.6, 0)):
            assert _overlap(shell['shape'], pcb.translate(direction)) > .1
    fixed = [shell]+open_clips
    for g in ('LCD', 'A', 'B'):
        moving = groups[g]
        checks['insert_'+g] = contacts(upward(moving), fixed)
        fixed.extend(moving)
        if g == 'A':
            fixed.extend(groups['USB'])
            fixed = [p for p in fixed if not p['name'].startswith('Clip_A')]
            fixed.extend(printed[3:5])
            fixed.extend(thermometer)
    # An unperforated insert sweeps the same profile at every height. Test the
    # installed sockets separately so their bounding boxes needn't fit the holes.
    inside = [p for p in hardware if p['group'] not in ('lid', 'panel', 'rear', 'controls')]
    slide = dict(panel, shape=blank_panel(2*HEIGHT, width))
    checks['slide_loaded_panel'] = contacts([slide]+upward(groups['rear']), inside)
    checks['blank_lid'] = contacts([dict(panel, shape=blank_panel(width=width))], [lid])
    for delta in ((0, 0, -.3), (0, 0, .6), (0, .6, 0), (0, -.6, 0), (.6, 0, 0), (-.6, 0, 0)):
        stop = lid if delta[2] > 0 else shell
        assert _overlap(panel['shape'].translate(delta), stop['shape']) > .1, delta
    assert math.isclose(bounds(panel).ymax, DEPTH, abs_tol=1e-5)
    assert math.isclose(bounds(panel).zmax, RIM-LID_PLAY, abs_tol=1e-5)
    fixed = [p for p in hardware if p['group'] not in ('lid', 'controls')]
    if lid_controls:
        checks['lower_controls'] = contacts(upward(groups['controls']), fixed)
    for i, (hook, released) in enumerate(latches):
        assert _overlap(hook.translate((0, 0, .7)), shell['shape']) > .1
        sweep = [dict(name='hook', shape=s) for obj in released
                 for s in base.translation_prisms(obj, (0, 0, 15))]
        checks[f'latch_{i+1}'] = contacts(sweep, fixed+groups['controls'])
    return checks


def validate(printed, parts, clips, latches):
    checks = validate_core(printed, parts, clips, latches, WIDTH, lid_controls=True)
    by_name = {p['name']: p for p in parts}
    lid = printed[1]
    sensor = [p for p in parts if p['name'].startswith('BH1750')]
    travel = [dict(p, shape=s) for p in sensor
              for s in base.translation_prisms(p['shape'], (0, -40, 0))]
    checks['load_BH1750'] = contacts(travel, [lid])
    assert _overlap(sensor[0]['shape'].translate((0, -1, 0)), by_name['LCD_PCB_98x60_TBD']['shape']) > .1
    assert _overlap(z_cylinder(*ENCODER, HEIGHT-WALL, 3.5, WALL), lid['shape']) < 1e-5
    probe = box(LIGHT[0]-.5, LIGHT[1]-.5, RIM, 1, 1, COVER)
    assert math.isclose(_overlap(probe, lid['shape']), P['light_sensor']['membrane_mm'], abs_tol=1e-6)
    return dict(case_mm=[WIDTH, DEPTH, HEIGHT], rear_center_x_z_mm=dict(PORTS, USB=USB, SW1=SWITCH),
                lid_center_x_y_mm=dict(encoder=ENCODER, BH1750=LIGHT),
                board_top_mm=dict(A=v17.PCB_TOP, B=B_TOP), rear_play_x_y_z_mm=[RAIL_PLAY, BACK_PLAY, LID_PLAY],
                collisions_mm3=checks)



def on_bed(shape, angle=0):
    shape = shape.rotate(ORIGIN, (1, 0, 0), angle)
    b = shape.val().BoundingBox()
    return shape.translate((-b.xmin, -b.ymin, -b.zmin))


def breakaway(shell, panel, membranes=None):
    """Optional print-only supports. Remove before installing hardware."""
    win = P['lcd_window_mm']
    bottom = win['center_z']-v17.LCD_DROP-win['height']/2
    for i in range(-3, 4):
        x = win['center_x']+i*win['width']/8
        shell = shell.union(box(x-.3, 0, bottom-.1, .6, WALL+LCD_RECESS_OFFSET,
                                win['height']+.2))
    if membranes is None:
        membranes = PORTS
    for port in P['bulkheads']:
        if port.get('counterbore_diameter_mm') and port['name'] in membranes:
            x, z = membranes[port['name']]
            web = port['mounting_web_mm']
            panel = panel.union(cyl(x, DEPTH-WALL+web-.3, z, port['hole_diameter_mm']/2+.2, .3))
    return shell, panel


def export_parts(printed, folder=PARTS, width=WIDTH, membranes=None):
    folder.mkdir(exist_ok=True)
    shell, lid, rear, clip = [p['shape'] for p in printed[:4]]
    blank = blank_panel(width=width)
    # Full span for the rail coupon, including both lower corners and the sill.
    test_frame = shell.intersect(box(-1, DEPTH-10, -1, width+2, 11, 15))
    for x in (12, 81):
        test_frame = test_frame.cut(box(x, DEPTH-11, FLOOR, 16, 8, 15))
    pieces = [('01_Coque', shell, 0), ('02_Couvercle', lid, 180),
              ('03_Dos_connectique', rear, -90), ('04_Clip_pivotant_x4', clip, 0),
              ('05_Dos_vierge', blank, -90), ('90_Essai_rails', test_frame, 0),
              ('91_Essai_panneau', blank_panel(19, width), -90)]
    for name, shape, angle in pieces:
        model = on_bed(shape, angle)
        assert len(model.val().Solids()) == 1 and model.val().isValid(), name
        for ext in ('stl', 'step'):
            cq.exporters.export(model, str(folder/f'{name}.{ext}'), tolerance=.04)
    easy_shell, easy_back = breakaway(shell, rear, membranes)
    for name, model in [('01b_Coque_ponts_LCD', easy_shell),
                        ('03b_Dos_membranes', on_bed(easy_back, -90))]:
        assert model.val().isValid() and len(model.val().Solids()) == 1
        cq.exporters.export(model, str(folder/f'{name}.stl'), tolerance=.04)
    test = [on_bed(test_frame), on_bed(blank_panel(19, width), -90).translate((6, 20, 0))]
    back = on_bed(easy_back, -90)
    if width > WIDTH:
        back = on_bed(rotate(back, 90))
    second = [on_bed(lid, 180), back.translate((width+12, 0, 0))]
    row = [(width+20+i*14, max(132, width-4)) if width > WIDTH else (136+i*19, 85) for i in range(4)]
    second.extend(on_bed(clip).translate((x, y, 0)) for x, y in row)
    for name, tray in [('Essai_glissieres', test), ('Couvercle_dos_03b_4_clips', second)]:
        plate = cq.Compound.makeCompound([p.val() for p in tray])
        assert len(plate.Solids()) == len(tray)
        cq.exporters.export(plate, str(folder/f'{name}.3mf'), tolerance=.04)


def export_assembly(printed, parts):
    for suffix, items in [('stacked', printed+parts), ('printed_parts', printed)]:
        assembly = cq.Assembly(name='Enclosure_v18_'+suffix)
        for part in items:
            assembly.add(part['shape'], name=part['name'], color=cq.Color(*part['color']))
        path = OUT/f'enclosure_v18_{suffix}.step'
        assembly.export(str(path))
        assert cq.importers.importStep(str(path)).val().isValid(), path
    all_parts = printed+parts
    opened = [p for p in all_parts if p['group'] not in ('lid', 'controls')]
    preview('preview_v18_closed.png', all_parts, (235, -230, 205), (57, 75, 35))
    preview('preview_v18_open.png', opened, (167, -83, 370), (57, 75, 35))
    preview('preview_v18_rear.png', all_parts, (145, 430, 135), (57, 75, 35))
    sliding = [dict(p, shape=p['shape'].translate((0, 0, 36)))
               if p['group'] in ('rear', 'panel') else p for p in opened]
    preview('preview_v18_slide.png', sliding, (230, 350, 235), (57, 80, 52))
    half = box(-1, -30, -1, 109, 220, 110)
    cut = [dict(p, shape=p['shape'].intersect(half)) if p['group'] in ('shell', 'panel')
           else p for p in opened]
    preview('preview_v18_stack.png', cut, (400, 40, 100), (57, 75, 30))
    preview('preview_v18_controls.png', [p for p in all_parts if p['group'] in ('lid', 'controls')],
            (160, -70, -290), (57, 75, 65), view_up=(0, 1, 0))


if __name__ == '__main__':
    printed, parts, clips, latches = build()
    report = validate(printed, parts, clips, latches)
    failures = {k: v for k, v in report['collisions_mm3'].items() if v}
    assert not failures, failures
    export_parts(printed)
    export_assembly(printed, parts)
    (OUT/'validation_v18.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
