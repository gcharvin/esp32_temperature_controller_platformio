# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""Top-service enclosure prototype. Run with uv run --script."""
import json
import math
import sys

import cadquery as cq
from vtkmodules import vtkRenderingOpenGL2  # Registers the renderer.
from vtkmodules.vtkCommonCore import vtkPoints
from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
from vtkmodules.vtkIOImage import vtkPNGWriter
from vtkmodules.vtkRenderingCore import (
    vtkActor, vtkPolyDataMapper, vtkRenderer, vtkRenderWindow, vtkWindowToImageFilter,
)

import build_enclosure as base
from build_enclosure import D, H, LAYOUT, OUT, P, T, W, box, cyl, cyl_x, fuse, _overlap


B_SERVICE_LIFT = 40
LCD_RECESS_OFFSET = 2.6
TAG = 'v16' if '--v16' in sys.argv else 'v15'
BULKHEADS = [dict(port, center_x_mm=22, center_z_mm=55) if port['name'] == 'NTC_PROBE' else port
             for port in P['bulkheads']]


def slots(x, width, face, bottom, height, thickness, lcd=False):
    """Floor-supported guides with a 0.6 mm total slot clearance."""
    guides = []
    top = bottom + height
    cheek = 3.2
    depth = thickness + .6 + 2 * cheek
    start_y = face - thickness - .3 - cheek
    for edge, sign in ((x, 1), (x + width, -1)):
        lo = min(edge - sign * 3.5, edge + sign * .85)
        slot_lo = min(edge - sign * .3, edge + sign * .85) - .01
        post = box(lo, start_y, T - .1, 4.35, depth, top - T + .1)
        channel = box(slot_lo, face - thickness - .3, bottom,
                      1.17, thickness + .6, height + .1)
        # Spread side loads into the floor without intruding into the PCB sweep.
        root = edge - sign * 2.3
        gusset = (cq.Workplane('XZ', origin=(0, start_y + depth, 0))
                  .polyline([(root, T - .1), (root - sign * 2.5, T - .1),
                             (root - sign * 2.5, top - 8), (root, top - 3)])
                  .close().extrude(depth))
        guide = post.union(gusset).cut(channel)
        if lcd:
            # Keep the rear cheek and lower seat. Clear the full front-side
            # envelope even when the display body is flush with the PCB edge.
            clearance_x = edge-.7 if sign == 1 else edge-1.0
            guide = guide.cut(box(clearance_x, face-11, bottom, 1.7,
                                  11-thickness-.3, height+.1))
        guides.append(guide)
    return guides


def rail_braces(specs):
    """Tie both sides of each slot pair into a wall outside the insertion path."""
    braces = []
    for group, (x, width, face, bottom, height, thickness) in specs.items():
        right = x + width
        top = bottom + height
        y = face - thickness - .3 - 1.6
        if group in ('LCD', 'A'):
            braces.append(box(T-.25, y, T-.1, x-1-(T-.25), 3.2, top-T-.4))
        if group in ('A', 'B'):
            outer = W-T+.25
            inner = right+1
            wall_top = 34 if group == 'A' else top-1
            braces.append(
                cq.Workplane('XZ', origin=(0,y+3.2,0))
                .polyline([(inner,T-.1), (outer,T-.1),
                           (outer,wall_top), (inner,top-.5)])
                .close().extrude(3.2)
            )
        if group == 'LCD':
            braces.append(box(right+1, T-.25, T-.1, 3.2, y+1-(T-.25), top-T-.4))
        if group == 'B':
            braces.append(box(x-4.2, y, T-.1, 3.2, D-T+.25-y, top-T-.4))
    return braces



def vertical_vents(shell):
    width, length = 3.2, 13
    radius = width/2
    cutters = []
    for x in (-.1, W-T-.1):
        for z in (5, 75):
            for i in range(9):
                y = 31 + 6.4*i
                cutters.extend([box(x,y-radius,z+radius,T+.2,width,length-width),
                                cyl_x(x,y,z+radius,radius,T+.2),
                                cyl_x(x,y,z+length-radius,radius,T+.2)])
    for cutter in cutters:
        shell = shell.cut(cutter)
    return shell.clean()



def pcb_latch(spec):
    """Integral cantilever, ramped for insertion and pushed forward for release."""
    x, _, face, bottom, height, thickness = spec
    front = face - thickness
    top = bottom + height
    arm_length = 24 if TAG == "v16" else 19
    arm_thickness = 1.8 if TAG == "v16" else 1.5
    root_z = top - arm_length
    arm_x = x - 2
    arm_y = front - 2.8
    width = 7 if TAG == "v16" else 4.5
    pocket = box(arm_x-.35, front-5.8, root_z, width+.7, 4.95, arm_length+6)
    anchor = box(arm_x, arm_y, root_z-.6, width, arm_thickness, .61)
    arm = box(arm_x, arm_y, root_z, width, arm_thickness, arm_length+4)
    hook = (cq.Workplane('YZ', origin=(arm_x,0,0))
            .polyline([(front-1.5,top+.5), (front+.95,top+.5),
                       (front+.95,top+(1.65 if TAG == "v16" else 1.25)), (front-1.5,top+3.8)])
            .close().extrude(width))
    free = arm.union(hook)
    pivot = (arm_x,arm_y,root_z)
    released = free.rotate(pivot, (arm_x+1,arm_y,root_z), 5.8 if TAG == "v16" else 7)
    # Exclude the bonded root from the rigid-body clearance proxy.
    released_tip = released.cut(box(arm_x-.1, front-6, root_z-.5, width+.2, 8, .8))
    return pocket, anchor, free, released_tip



def build():
    shell = box(0, 0, 0, W, D, H - T).edges('|Z').fillet(P['exterior_corner_radius_mm'])
    shell = shell.cut(box(T, T, T, W - 2*T, D - 2*T, H))
    unvented_shell = shell
    shell = vertical_vents(shell) if TAG == "v16" else base.lateral_vents(shell, shell)
    vent_openings = unvented_shell.cut(shell)
    win = P['lcd_window_mm']
    window_x = win['center_x'] - win['width']/2
    window_z = win['center_z'] - win['height']/2
    # The return masks the side gap while leaving room for vertical LCD insertion.
    return_depth = LCD_RECESS_OFFSET
    rim = box(window_x-2, T-.1, window_z-2,
              win['width']+4, return_depth+.1, win['height']+4)
    shell = shell.union(rim).cut(box(window_x, -.1, window_z,
                                    win['width'], T+return_depth+.2, win['height']))
    enc_x, enc_y = LAYOUT['assembly']['encoder_center_x_y_mm']
    shell = shell.cut(cyl(enc_x, -.1, H - enc_y, 3.6, T+.2))
    usb = P['usb_service']
    shell = shell.cut(cyl_x(W-T-.1, usb['center_depth_mm'], usb['center_z_mm'],
                            usb['hole_diameter_mm']/2, T+.2))
    for port in BULKHEADS:
        x, z = port['center_x_mm'], port['center_z_mm']
        shell = shell.cut(cyl(x, D-T-.1, z, port['hole_diameter_mm']/2, T+.2))
        if port.get('counterbore_diameter_mm'):
            web = port['mounting_web_mm']
            shell = shell.cut(cyl(x, D-T+web, z, port['counterbore_diameter_mm']/2, T-web+.1))

    sensor = base.light_sensor_mount.build(shell, P['light_sensor'])
    shell = sensor['facade']
    specs = {'LCD': (8, 98, 15.1 + LCD_RECESS_OFFSET, 28, 60, 1.6)}
    for group, board in zip(('A', 'B'), LAYOUT['boards'], strict=True):
        x, y, face = LAYOUT['assembly'][group + '_board_origin_x_y_d_mm']
        width, height, thickness = board['board_mm']
        specs[group] = x, width, face, H-y-height, height, thickness
    lid = box(0, 0, H-T, W, D, T).edges('|Z').fillet(P['exterior_corner_radius_mm'])
    for group, spec in specs.items():
        shell = fuse([shell, *slots(*spec, lcd=TAG == 'v16' and group == 'LCD')])
        if TAG == 'v16' and group == 'LCD':
            x, width, face, bottom, height, thickness = spec
            top = bottom+height
            for pad_x in (x+5, x+width-13):
                lid = lid.union(box(pad_x,face-thickness-.7,top+.6,8,2.7,H-T-top))
    shell = fuse([shell, *rail_braces(specs)]).cut(vent_openings)
    for y in (25, 89):
        # Spring arms deflect inward on insertion. Through windows release the hooks.
        arm = box(3.55, y, 85, 1.35, 7, 12.5)
        hook = (cq.Workplane('XZ', origin=(0, y+7, 0))
                .polyline([(3.7,85), (1.9,87.6), (1.9,89), (3.7,89)])
                .close().extrude(7))
        clip = arm.union(hook)
        window = box(-.1, y-.3, 84.7, T+.2, 7.6, 4.65)
        lid = fuse([lid, clip, clip.mirror('YZ', (W/2,0,0))])
        shell = shell.cut(window).cut(window.mirror('YZ', (W/2,0,0)))

    latches = {}
    for group, spec in specs.items():
        if TAG == 'v16' and group == 'LCD':
            continue
        pocket, anchor, engaged, released = pcb_latch(spec)
        shell = shell.cut(pocket).union(anchor)
        latches[group] = engaged, released
    rigid_shell = shell
    shell = fuse([shell, *(engaged for engaged, released in latches.values())])
    base.add('01_Coque_facades_integrees_rails', shell.clean(), 'shell', 'shell')
    base.add('02_Couvercle_clipse', lid.clean(), 'rear', 'lid')
    for key, name, color in (
        ('insert', '03_Fenetre_translucide', (.85,.92,.89)),
        ('carrier', '04_Cassette_BH1750', 'module'),
        ('pcb', 'BH1750_MODULE_REFERENCE', 'pcb'),
        ('package', 'BH1750_SENSOR_PACKAGE', 'chip'),
    ):
        base.add(name, sensor[key], color, 'light')
    base.add_electronics(BULKHEADS)
    for part in base.PARTS:
        if part['name'].startswith('LCD_'):
            part['shape'] = part['shape'].translate((0, LCD_RECESS_OFFSET, 0))
    return rigid_shell, latches


def contacts(shapes, obstacles):
    return [[moving['name'], fixed['name'], round(volume, 5)]
            for moving in shapes for fixed in obstacles if moving is not fixed
            if (volume := _overlap(moving['shape'], fixed['shape'])) > 1e-4]


def validate(parts, rigid_shell, latches):
    by_name = {part['name']: part for part in parts}
    lid = parts[1]
    hardware = [part for part in parts if part['physical']]
    print_parts = parts[:4]
    fit = contacts(print_parts, hardware)
    fixed = [part for part in hardware if part is not lid and part['group'] not in ('A', 'B')
             and not part['name'].startswith('LCD_') and part['name'] != 'USB_C_DEVKIT_MALE_PLUG_TBD']
    fixed[0] = dict(fixed[0], shape=rigid_shell)
    stages = {}
    for group in ('LCD', 'A', 'B'):
        moving = [part for part in hardware if part['group'] == group
                  and (group != 'LCD' or part['name'].startswith('LCD_'))]
        travel = H + 2 - min(part['shape'].val().BoundingBox().zmin for part in moving)
        sweep = []
        for part in moving:
            sweep.extend(dict(part, shape=shape) for shape in
                         base.translation_prisms(part['shape'], (0,0,travel)))
        if group not in latches:
            board_box = by_name['LCD_PCB_98x60_TBD']['shape'].val().BoundingBox()
            bezel_box = by_name['LCD_front_bezel_TBD']['shape'].val().BoundingBox()
            flush_bezel = box(board_box.xmin, bezel_box.ymin, bezel_box.zmin,
                             board_box.xlen, bezel_box.ylen, bezel_box.zlen)
            sweep.extend(dict(name='LCD flush-width bezel proxy', shape=shape)
                         for shape in base.translation_prisms(flush_bezel, (0,0,travel)))
            stages[group] = {'travel_mm': travel, 'collisions_mm3': contacts(sweep, fixed),
                             'released_clip_collisions_mm3': []}
            fixed.extend(moving)
            continue
        engaged, released = latches[group]
        other_latches = [dict(name=f'{other}_clip', shape=state[0])
                         for other, state in latches.items() if other != group]
        released_part = dict(name=f'{group}_clip_released', shape=released)
        pcb = next(part for part in moving if part['name'] in ('LCD_PCB_98x60_TBD','PCB_A','PCB_B'))
        rise = pcb['shape'].translate((0,0,.8))
        retention = _overlap(rise, engaged)
        assert retention > .1, f'{group} must engage after 0.8 mm of upward movement'
        stages[group] = {
            'travel_mm': travel,
            'collisions_mm3': contacts(sweep, fixed + other_latches + [released_part]),
            'released_clip_collisions_mm3': contacts([released_part], fixed + moving + [lid]),
            'engaged_hook_overlap_after_0_8_mm_lift_mm3': round(retention, 3),
        }
        fixed.extend(moving)

    board = next(board for board in LAYOUT['boards'] if board['name'] == 'pcb_b_temperature')
    x, y, face = LAYOUT['assembly']['B_board_origin_x_y_d_mm']
    service = []
    raised_parts = []
    lift = B_SERVICE_LIFT
    for row in board['components']:
        ref = row['reference']
        if ref not in ('J2', 'J3'):
            continue
        px, py = row['origin_mm']
        angle = math.radians(row['rotation_deg'])
        terminal = by_name['B_' + ref + '_ENVELOPE']
        obstacles = [part for part in hardware if part not in (terminal, lid)]
        for pin in range(2):
            pitch = pin * 5.08
            sx = x+px+pitch*math.cos(angle)
            sz = H-y-py+pitch*math.sin(angle)
            name = f'{ref}.{pin+1}'
            # Shaft and representative handle lie along the screw axis, normal to B.
            start = face+row['height_mm']+.02
            tool = fuse([cyl(sx,start,sz,3,75), cyl(sx,start+74.9,sz,13,70)])
            seated = contacts([dict(name=name, shape=tool)], obstacles)
            raised_obstacles = [
                dict(p, shape=p['shape'].translate((0,0,lift))) if p['group'] == 'B' else p
                for p in obstacles
            ]
            raised_tool = tool.translate((0,0,lift))
            lifted = contacts([dict(name=name, shape=raised_tool)], raised_obstacles)
            service.append({'screw': name, 'seated_collisions_mm3': seated,
                            'raised_collisions_mm3': lifted})
            raised_parts.append(dict(name=name, shape=raised_tool, color=(.9,.45,.12)))
    engagement = board['board_mm'][1] - lift
    assert engagement > 0, 'B must remain guided at the service height'
    return {'lid_removed_for_service': True, 'print_fit_collisions_mm3': fit,
            'vertical_installation': stages, 'screwdriver': service,
            'LCD_visible_surface_recess_mm': round(by_name['LCD_visible_screen']['shape'].val().BoundingBox().ymin, 2),
            'shaft_diameter_mm': 6, 'shaft_length_mm': 75, 'handle_diameter_mm': 26,
            'B_service_raise_mm': lift, 'B_rail_engagement_at_service_mm': engagement}, raised_parts


def preview(filename, parts, position, focus, view_up=(0,0,1)):
    renderer = vtkRenderer()
    renderer.SetBackground(.94, .96, .98)
    for part in parts:
        shape = base._shape(part['shape'])
        vertices, triangles = shape.tessellate(.18)
        points = vtkPoints()
        for vertex in vertices:
            points.InsertNextPoint(*vertex.toTuple())
        cells = vtkCellArray()
        for triangle in triangles:
            cells.InsertNextCell(3)
            for index in triangle:
                cells.InsertCellPoint(index)
        surface = vtkPolyData()
        surface.SetPoints(points)
        surface.SetPolys(cells)
        mapper = vtkPolyDataMapper()
        mapper.SetInputData(surface)
        actor = vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*part['color'])
        renderer.AddActor(actor)
    camera = renderer.GetActiveCamera()
    camera.SetPosition(*position)
    camera.SetFocalPoint(*focus)
    camera.SetViewUp(*view_up)
    camera.ParallelProjectionOn()
    renderer.ResetCamera()
    window = vtkRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetSize(1400, 1000)
    window.AddRenderer(renderer)
    window.Render()
    capture = vtkWindowToImageFilter()
    capture.SetInput(window)
    capture.Update()
    writer = vtkPNGWriter()
    writer.SetFileName(str(OUT / filename))
    writer.SetInputConnection(capture.GetOutputPort())
    writer.Write()
    window.Finalize()


def main():
    rigid_shell, latches = build()
    parts = base.PARTS
    report, tools = validate(parts, rigid_shell, latches)
    (OUT / f'validation_{TAG}.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    assert not report['print_fit_collisions_mm3'], report['print_fit_collisions_mm3']
    assert all(not stage['collisions_mm3'] and not stage['released_clip_collisions_mm3']
               for stage in report['vertical_installation'].values()), report
    assert all(not screw['raised_collisions_mm3'] for screw in report['screwdriver']), report
    folder = OUT / f'parts_{TAG}'
    folder.mkdir(exist_ok=True)
    for part in parts[:4]:
        solid = part['shape']
        assert len(solid.val().Solids()) == 1, part['name']
        for extension in ('step', 'stl'):
            cq.exporters.export(solid, str(folder / f"{part['name']}.{extension}"), tolerance=.15)
    for suffix, items in [('top_access', parts), ('printed_parts', parts[:4])]:
        assembly = cq.Assembly(name=f'Enclosure_{TAG}_{suffix}')
        for part in items:
            if part['physical']:
                assembly.add(part['shape'], name=part['name'], color=cq.Color(*part['color']))
        path = OUT / f'enclosure_{TAG}_{suffix}.step'
        assembly.export(str(path))
        assert cq.importers.importStep(str(path)).val().isValid(), path
    open_parts = [p for p in parts if p['physical'] and p['group'] != 'lid']
    preview(f'preview_{TAG}_open.png', open_parts, (235,-230,280), (75,55,50))
    preview(f'preview_{TAG}_rail_braces.png', open_parts, (175,215,360), (75,55,43))
    colored_latches = [dict(shape=engaged, color=(.93,.48,.12))
                       for engaged, released in latches.values()]
    latch_scene = [dict(p, shape=rigid_shell) if p['group']=='shell' else p for p in open_parts]
    preview(f'preview_{TAG}_pcb_latches.png', latch_scene + colored_latches,
            (210,-190,325), (75,55,52))
    lift = report['B_service_raise_mm']
    servicing = [dict(p, shape=p['shape'].translate((0,0,lift))) if p['group']=='B' else p
                 for p in open_parts]
    preview(f'preview_{TAG}_screwdriver.png', servicing + [tools[0],tools[2]],
            (290,340,270), (75,85,90))
    preview(f'preview_{TAG}_closed.png', [p for p in parts if p['physical']],
            (235,-230,190), (75,55,50))


def preview_lcd_section():
    """Render two horizontal sections of the actual v0.15 solids at z=58 mm."""
    build()
    colors = {'01_Coque_facades_integrees_rails': (.49,.55,.63),
              'LCD_PCB_98x60_TBD': (.13,.56,.27),
              'LCD_front_bezel_TBD': (.10,.19,.30),
              'LCD_visible_screen': (.16,.64,.85)}
    for suffix, bounds in [('lcd_section', (0,0,115,22)),
                           ('lcd_section_detail', (15,0,9,10))]:
        x, y, width, depth = bounds
        slab = box(x,y,57.6,width,depth,.8)
        parts = []
        for part in base.PARTS:
            name = part['name']
            if name in colors and _overlap(part['shape'], slab) > 1e-6:
                parts.append(dict(part, shape=part['shape'].intersect(slab), color=colors[name]))
        cx, cy = x+width/2, y+depth/2
        preview(f'preview_{TAG}_{suffix}.png', parts,
                (cx,cy,230), (cx,cy,58), view_up=(0,1,0))


if __name__ == '__main__':
    if '--lcd-section' in sys.argv:
        preview_lcd_section()
    else:
        main()
