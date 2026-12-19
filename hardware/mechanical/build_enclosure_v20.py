# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""Stackable v20. Rear hardware is represented by fit envelopes, not vendor solids."""
import json
import math
from dataclasses import dataclass

import cadquery as cq

import build_enclosure_v18 as compact
import build_enclosure_v19 as stack
from build_enclosure import OUT, P, box, cyl, fuse, _overlap
from build_enclosure_v15 import contacts, preview
from build_enclosure_v17 import DEPTH, WALL, rear_switch_reference, z_cylinder
from build_enclosure_v18 import item, bounds, on_bed, FLOOR, B_TOP

WIDTH = 137
FOLDER = OUT/'parts_v20'
CORNERS = [(x, y) for x in (stack.OFFSET, WIDTH-stack.OFFSET)
           for y in (stack.OFFSET, DEPTH-stack.OFFSET)]
USB, PROBE, HEAT, SWITCH, POWER = (28, 47), (28, 19), (65, 48), (109, 47), (109, 20)
REAR = dict(USB=USB, NTC_PROBE=PROBE, HEATER=HEAT, SW1=SWITCH, POWER_24V=POWER)
XT_PITCH, XT_CLEARANCE = 25, 3.4
DC_D, USB_D = 11.5, 22
INNER = DEPTH-WALL
YELLOW = (.99, .61, .04)


def oblong(x, y, z, w, d, h, r):
    return box(x-w/2, y, z-h/2, w, d, h).edges('|Y').fillet(r)


@dataclass(frozen=True)
class RearFit:
    switch_slot: tuple = (12.6, 17.6)
    switch_body: tuple = (12, 17)
    xt_slot: tuple = (19.5, 12.05, 3.8)
    xt_body: tuple = (19.1, 11.65, 3.8)
    flat_toward_switch: bool = False

    def xt_profile(self, x, y, z, depth, dimensions):
        w, h, r = dimensions
        block = box(x-w/2, y, z-h/2, w, depth, h)
        # X increases from USB towards SW1 in the assembly frame.
        return block.edges('|Y and <X' if self.flat_toward_switch else '|Y').fillet(r)


def drill(panel, ports=REAR, fit=RearFit()):
    for (x, z), diameter in ((ports['USB'], USB_D), (ports['POWER_24V'], DC_D), (ports['NTC_PROBE'], 6.3)):
        panel = panel.cut(cyl(x, INNER-.1, z, diameter/2, WALL+.2))
    px, pz = ports['NTC_PROBE']
    panel = panel.cut(cyl(px, INNER+1.5, pz, 7, 1.6))
    x, z = ports['SW1']
    w, h = fit.switch_slot
    panel = panel.cut(box(x-9, INNER-.1, z-12, 18, 1.7, 24))
    panel = panel.cut(box(x-w/2, INNER-.1, z-h/2, w, WALL+.2, h))
    x, z = ports['HEATER']
    panel = panel.cut(fit.xt_profile(x, INNER-.1, z, WALL+.2, fit.xt_slot))
    for sign in (-1, 1):
        panel = panel.cut(cyl(x+sign*XT_PITCH/2, INNER-.1, z, XT_CLEARANCE/2, WALL+.2))
    return panel


def rear_hardware(fit=RearFit()):
    def rear(name, shape, color='module'):
        return item(name, shape, 'rear', color)

    x, z = HEAT
    flange = oblong(x, DEPTH, z, 34, 3.1, 15.8, 3.5)
    body = fit.xt_profile(x, DEPTH-12.5, z, 12.6, fit.xt_body)
    xt = flange.union(body)
    parts = []
    for sign in (-1, 1):
        sx = x+sign*XT_PITCH/2
        xt = xt.cut(cyl(sx, DEPTH-.1, z, 1.55, 3.3))
        # Through-fastener and hex nut with flats parallel to the connector.
        nut = (cq.Workplane('XZ', origin=(sx, INNER, z))
               .polygon(6, 5.5/math.cos(math.pi/6)).extrude(2.5)
               .rotate((sx, 0, z), (sx, 1, z), 30))
        bolt = fuse([nut, cyl(sx, DEPTH-6.9, z, 1.5, 10.1), cyl(sx, DEPTH+3.1, z, 2.8, 2)])
        parts.append(rear(f'HEATER_M3_{sign:+}', bolt, 'metal'))
        pin = x+sign*3.6
        xt = xt.cut(cyl(pin, DEPTH-6, z, 2.45, 10))
        parts.append(rear(f'HEATER_terminal_{sign:+}', cyl(pin, DEPTH-17.1, z, 2, 4.6), 'metal'))
    parts.append(rear('HEATER_HUAZIZ_XT60BE_F', xt, YELLOW))
    x, z = USB
    usb = fuse([cyl(x, DEPTH-31, z, 10.5, 31.1), cyl(x, INNER-6, z, 13, 6),
                cyl(x, DEPTH, z, 14.5, 3)])
    parts.append(rear('USB_C_M21', usb.cut(oblong(x, DEPTH-2, z, 9.2, 5.1, 3.5, 1.7))))
    x, z = POWER
    jack = fuse([cyl(x, DEPTH-14.5, z, 5.5, 14.6), cyl(x, INNER-3.6, z, 8.2, 3.6),
                 cyl(x, DEPTH, z, 6.25, 2)])
    parts.append(rear('POWER_24V_DC099', jack.cut(cyl(x, DEPTH-7, z, 2.75, 10)), 'metal'))
    x, z = SWITCH
    w, h = fit.switch_body
    housing = box(x-w/2, INNER-24, z-h/2, w, 27.1, h).union(box(x-7.5, DEPTH, z-10.5, 15, 2, 21))
    rocker = rear_switch_reference(x, z)[1]['shape']
    parts.append(rear('SW1_VEXUNGA', housing.union(rocker)))
    return parts


def stiffer_posts(shell, board):
    # Original 5 x 5 bosses and their working tips remain intact above the shoulders.
    b = bounds(board)
    for y in (b.ymin+2.7, b.ymax-2.7):
        x = b.xmax+2.5
        foot = (cq.Workplane('XY', origin=(x, y, FLOOR-.1)).rect(14, 12)
                .workplane(offset=6).rect(10, 8).loft(ruled=True))
        post = box(x-5, y-4, FLOOR, 10, 8, B_TOP-4-FLOOR).edges('|Z').fillet(1.25)
        shell = fuse([shell, foot, post])
    return shell


def build(vent_centers=None, sensor_y=68.2, fit=RearFit()):
    shell, lid, latches = compact.chassis(WIDTH, vent_centers, sensor_y)
    shell, lid, light = stack.front(shell, lid)
    parts = light+rear_hardware(fit)
    for part in compact.electronics(front_encoder=stack.ENCODER):
        name = part['name']
        if part['group']=='rear':
            if 'NTC_PROBE' not in name:
                continue
            ox, oz = compact.PORTS['NTC_PROBE']
            part['shape'] = part['shape'].translate((PROBE[0]-ox, 0, PROBE[1]-oz))
        elif name == 'Encoder_knob_TBD':
            part['shape'] = cyl(stack.ENCODER[0], -19, stack.ENCODER[1], 7.5, 17)
        elif name == 'Encoder_body_TBD':
            x, z = stack.ENCODER
            part['shape'] = box(x-8, 3.2, z-8, 16, 15, 16)
        elif name == 'USB_C_DEVKIT_MALE_PLUG_TBD':
            # Allow for a straight overmould and strain relief on the purchased cable.
            b = bounds(part)
            part['shape'] = box(b.xmin-1, b.ymin, b.zmin-1, b.xlen+2, 22, b.zlen+2)
        parts.append(part)
    for i, (x, y) in enumerate(CORNERS, 1):
        lid = stack.socket(lid, x, y)
        parts.append(item(f'Bumpon_SJ5012_{i}', z_cylinder(x, y, -stack.FOOT_H,
                          stack.FOOT_D/2, stack.FOOT_H), 'feet', (.15, .16, .17)))
    board = next(p for p in parts if p['name']=='PCB_B')
    shell = stiffer_posts(shell, board)
    return compact.mount_boards(shell, lid, latches, parts, compact.blank_panel(width=WIDTH),
                                drill_panel=lambda blank: drill(blank, fit=fit))


# Cable and solder allowances are mechanical test envelopes, not measured wire specs.
SOLDER = 3
CABLE_D, BEND = 5, 8
PLUG_Z = 22
RUN_Z = PLUG_Z+1+BEND


def bend(x, y, dx, dy, length):
    """Continuous round bundle, axial departure followed by a tangent quarter-circle."""
    s = math.hypot(dx, dy)
    dx, dy = dx/s, dy/s
    def point(t, z):
        return cq.Vector(x+t*dx, y+t*dy, z)
    a, b = point(0, PLUG_Z), point(0, PLUG_Z+1)
    mid = point(BEND*(1-math.sqrt(.5)), PLUG_Z+1+BEND*math.sqrt(.5))
    c, d = point(BEND, RUN_Z), point(length, RUN_Z)
    path = cq.Wire.assembleEdges([cq.Edge.makeLine(a, b), cq.Edge.makeThreePointArc(b, mid, c),
                                  cq.Edge.makeLine(c, d)])
    return cq.Workplane('XY', origin=a.toTuple()).circle(CABLE_D/2).sweep(path)


def cable_checks(printed, parts):
    hardware = printed+parts
    names = {p['name']: p for p in hardware}
    pcb = bounds(names['PCB_B'])
    solder = box(pcb.xmin, pcb.ymin, pcb.zmin-SOLDER, pcb.xlen, pcb.ylen, SOLDER)
    routes = []
    def add(name, shape, color):
        routes.append(item(name, shape, 'wiring', color))

    # The long axis of all of A's XH headers runs along Y.
    ends = {1:2, 2:4, 3:4, 4:4, 5:4, 6:3, 7:6, 10:3}
    centers = {}
    for ref, pins in ends.items():
        b = bounds(names[f'A_J{ref}_ENVELOPE'])
        x, y = (b.xmin+b.xmax)/2, (b.ymin+b.ymax)/2
        centers[ref] = x, y
        length = 5.3+2.5*(pins-1)
        add(f'XH_A_J{ref}', box(x-3.1, y-length/2, b.zmax, 6.2, length, PLUG_Z-b.zmax), 'connector')
    for ref, dest, dx, dy, length, color in [
            (2, 'LCD', 1, -.34, 40, (.97, .58, .12)),
            (3, 'EC11', 0, -1, 72, (.32, .64, .93)),
            (4, 'TMP117', 1, 0, 35, (.75, .35, .9)),
            (5, 'BH1750', 1, 0, 35, (.24, .8, .51)),
            (10, 'UART_optional', 0, 1, 12, (.75, .76, .78))]:
        add(f'A_J{ref}_{dest}', bend(*centers[ref], dx, dy, length), color)
    # A/J10 is unused on this temperature model. Evaluate its possible future
    # installation explicitly, independently of the populated temperature harness.
    uart = [p for p in routes if 'J10' in p['name']]
    routes = [p for p in routes if p not in uart]
    plug = bounds(names['USB_C_DEVKIT_MALE_PLUG_TBD'])
    ux, uz = (plug.xmin+plug.xmax)/2, (plug.zmin+plug.zmax)/2
    add('USB_tail_D4', cyl(ux, plug.ymax, uz, 2, 20), (.14, .21, .32))
    # This open strip is kept free for routing excess length outside B's footprint.
    reserve = box(114, 43, 6, 16, 63, 48)
    obstacles = [p for p in hardware if p['group'] not in ('clip', 'lid')]
    checks = dict(routes_vs_hardware=contacts(routes, hardware),
                  routes_vs_routes=contacts(routes, routes),
                  routes_vs_solder=contacts(routes, [dict(name='B_solder', shape=solder)]),
                  right_corridor=contacts([dict(name='slack_space', shape=reserve)], hardware))
    checks['B_descent_over_wiring'] = contacts(compact.upward([p for p in parts if p['group']=='B']), routes)
    checks['solder_vs_A'] = contacts([dict(name='B_solder', shape=solder)],
                                     [p for p in obstacles if p['group'] in ('A','USB')])
    intervals = {}
    for ref in (1, 6, 7):
        intervals[f'J{ref}'] = round(bounds(names[f'A_J{ref}_ENVELOPE']).ymin-pcb.ymax, 3)
    j7 = bounds(next(p for p in routes if p['name']=='XH_A_J7'))
    long_plug = box(plug.xmin, plug.ymin, plug.zmin, plug.xlen, 27, plug.zlen)
    clashes = contacts([dict(name='USB_27mm', shape=long_plug)], routes[:-1])
    assert any(p[1]=='XH_A_J7' for p in clashes)
    uart_check = contacts(uart, hardware+routes)
    return routes, checks, dict(optional_UART_conflicts=uart_check,
                                usb_protrusion_limit=round(j7.ymin-plug.ymin, 3),
                                plug_22_margin=round(j7.ymin-plug.ymax, 3),
                                usb_cable_side_margin=round(ux-2-j7.xmax, 3),
                                rejected_usb_27mm=clashes,
                                plug_top=PLUG_Z, diameter=CABLE_D, bend_center_radius=BEND,
                                run_top=RUN_Z+CABLE_D/2, B_bottom=round(pcb.zmin, 2),
                                solder_allowance=SOLDER, clear_to_solder=round(pcb.zmin-SOLDER-RUN_Z-CABLE_D/2, 2),
                                A_headers_behind_B=intervals, free_side_volume=[16, 63, 48])


def export_checks(printed, parts, routes, folder=FOLDER, tag='v20', fit=RearFit()):
    # The gauge repeats the five cuts at their actual panel thickness, on one row.
    layout = dict(USB=(18, 18), HEATER=(56, 18), SW1=(88, 18),
                  POWER_24V=(111, 18), NTC_PROBE=(131, 18))
    gauge = drill(box(0, INNER, 0, 142, WALL, 36).edges('|Y').fillet(3), layout, fit)
    gauge = on_bed(gauge, -90)
    assert gauge.val().isValid() and len(gauge.val().Solids()) == 1
    for ext in ('stl', 'step'):
        cq.exporters.export(gauge, str(folder/f'94_Essai_connecteurs.{ext}'), tolerance=.04)
    exposed = [p for p in printed+parts if p['group'] not in ('lid', 'B', 'rear', 'panel')
               and not p['name'].startswith('Clip_B')]
    preview(f'preview_{tag}_cables.png', exposed+routes, (68, 32, 390), (68, 75, 12), view_up=(0, 1, 0))
    section = box(-1, -24, -1, 132, 210, 80)
    open_side = [dict(p, shape=p['shape'].intersect(section)) if p['group']=='shell' else p
                 for p in printed+parts if p['group'] not in ('rear', 'panel', 'lid')]
    preview(f'preview_{tag}_posts.png', open_side+routes, (420, 10, 123), (68, 75, 27))
    assembly = cq.Assembly(name='Harness_clearance_'+tag)
    for p in printed+parts+routes:
        assembly.add(p['shape'], name=p['name'], color=cq.Color(*p['color']))
    path = OUT/f'enclosure_{tag}_clearance.step'
    assembly.export(str(path))
    assert cq.importers.importStep(str(path)).val().isValid()


def validate(printed, parts, clips, latches, sensor_y=68.2, fit=RearFit()):
    routes, routing_checks, allowances = cable_checks(printed, parts)
    report = stack.validate(printed, parts, clips, latches, WIDTH, CORNERS, REAR, sensor_y)
    report['collisions_mm3'].update(routing_checks)
    report.update(harness_mm=allowances, right_post_mm=[10, 8], right_foot_mm=[14, 12],
                  knob_to_edge_mm=WIDTH-stack.ENCODER[0]-7.5,
                  cutouts_mm=dict(heater_w_h_r=fit.xt_slot, heater_pitch=XT_PITCH, screw=XT_CLEARANCE,
                                  DC=DC_D, USB=USB_D, NTC=6.3, SW1=fit.switch_slot))
    failures = {k: v for k, v in report['collisions_mm3'].items() if v}
    assert not failures, failures
    return report, routes


if __name__ == '__main__':
    printed, parts, clips, latches = build()
    report, routes = validate(printed, parts, clips, latches)
    compact.export_parts(printed, FOLDER, WIDTH, membranes={'NTC_PROBE': PROBE})
    stack.export_tools(FOLDER)
    stack.export_views(printed, parts, 'v20', WIDTH)
    export_checks(printed, parts, routes)
    (OUT/'validation_v20.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
