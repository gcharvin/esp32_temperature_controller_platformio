# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""Optional XT60BE-F trial clip. Print with the narrow fork on the bed."""
import argparse
import math
import cadquery as cq

from build_enclosure import OUT, box, _overlap
from build_enclosure_v15 import preview
from build_enclosure_v20 import XT_PITCH, HEAT, INNER
from build_enclosure_v22 import FIT

FOLDER = OUT/'essai_XT60'
BODY_W, BODY_H, _ = FIT.xt_body
SLOT_W, SLOT_H, _ = FIT.xt_slot
NUT_AF, NUT_DEPTH = 5.9, 2.8
GROOVE_START, GROOVE_WIDTH, GROOVE_DEPTH = 4.3, 2.0, 1.7
AXIAL_PLAY, SIDE_PLAY = .2, .4


def nut(x, z, flats, height):
    return (cq.Workplane('XY', origin=(x, 0, z))
            .polygon(6, 2*flats/math.sqrt(3)).extrude(height)
            .rotate((x, 0, z), (x, 0, z+1), 30))


def make(start, width, neck):
    # Z=0 faces the solder terminals. Z=height bears on the panel.
    # Keep both axial clearances, snapping contact faces to 0.1 mm layers.
    height = math.floor((start+width-AXIAL_PLAY)*10+1e-8)/10
    shoulder = math.ceil((start+AXIAL_PLAY)*10-1e-8)/10
    lip = round(height-shoulder, 3)
    gap = neck+2*SIDE_PLAY
    if neck <= 0 or lip < 1.2 or shoulder < NUT_DEPTH+.4 or gap >= BODY_W-1:
        raise ValueError('Insufficient material for this groove or nut pocket')
    clip = box(-17, -10, 0, 34, 20, height).edges('|Z').fillet(1.5)
    mouth = (cq.Workplane('XY', origin=(0, 0, -.1))
             .polyline([(-gap/2-1,-11), (gap/2+1,-11), (gap/2+1,-10),
                        (gap/2,-9), (gap/2,SLOT_H/2), (-gap/2,SLOT_H/2),
                        (-gap/2,-9), (-gap/2-1,-10)]).close().extrude(height+.2))
    clip = clip.cut(mouth).cut(box(-SLOT_W/2, -11, lip, SLOT_W, 11+SLOT_H/2, height))
    fasteners = []
    for x in (-XT_PITCH/2, XT_PITCH/2):
        clip = clip.cut(nut(x, height-NUT_DEPTH, NUT_AF, NUT_DEPTH+.1))
        clip = clip.cut(cq.Workplane('XY', origin=(x,0,-.1)).circle(1.85).extrude(height+.2))
        bore = cq.Workplane('XY', origin=(x,0,height-3)).circle(1.5).extrude(4)
        fasteners.append(nut(x, height-2.5, 5.5, 2.5).cut(bore))
    assert clip.val().isValid() and len(clip.val().Solids()) == 1
    # Conservative insertion test. Sweep the full rectangular body and neck
    # down the fork, including the two nuts preloaded before installing screws.
    end = height-start
    swept = [box(-BODY_W/2, -30, end, BODY_W, 30+BODY_H/2, start+.1),
             box(-neck/2, -30, end-width, neck, 30+BODY_H/2, width),
             box(-BODY_W/2, -30, end-width-3.5, BODY_W, 30+BODY_H/2, 3.5)]
    for part in [clip]+fasteners:
        for obstacle in swept:
            assert _overlap(part, obstacle) < 1e-6
    for part in fasteners:
        assert _overlap(clip, part) < 1e-6
    # Pulling the connector outward must bring both shoulders against the fork.
    play = start+width-height
    assert min(shoulder-start, play) >= AXIAL_PLAY-1e-7
    for sign in (-1, 1):
        x = sign*(BODY_W+gap)/4
        edge = box(x-.1, -.5, -play-.5, .2, 1, .5)
        assert _overlap(clip, edge.translate((0, 0, play+.1))) > .019
    print(f'Panel to groove {start:g}, height {height:g}, lip {lip:g}, fork gap {gap:g} mm')
    return clip, fasteners, height


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--start', type=float, default=GROOVE_START,
                        help='Inside panel face to nearer groove edge, with actual gasket, mm')
    parser.add_argument('--width', type=float, default=GROOVE_WIDTH, help='Axial groove width, mm')
    lateral = parser.add_mutually_exclusive_group()
    lateral.add_argument('--depth', type=float, default=GROOVE_DEPTH, help='Groove depth per side, mm')
    lateral.add_argument('--neck', type=float, help='Measured width across groove bottom, mm')
    args = parser.parse_args()
    neck = args.neck if args.neck is not None else round(BODY_W-2*args.depth, 3)
    clip, nuts, height = make(args.start, args.width, neck)
    FOLDER.mkdir(exist_ok=True)
    name = f'Etrier_{args.start:g}_{args.width:g}_{neck:g}_jeu{SIDE_PLAY:g}'
    # Print +Z points toward the panel, +Y toward the top of the case.
    trial = clip.rotate((0,0,0),(0,1,1),180).translate((HEAT[0], INNER-height, HEAT[1]))
    unit = cq.Assembly.load(str(OUT/'enclosure_v22_unit.step'))
    for shape, label, loc, _ in unit:
        # v22 uses a solid, ungrooved housing. Its replacement was checked above.
        if label.endswith('/HEATER_HUAZIZ_XT60BE_F'):
            continue
        assert _overlap(trial, shape.moved(loc)) < 1e-5, label
    for ext in ('stl','step'):
        cq.exporters.export(clip, str(FOLDER/f'{name}.{ext}'), tolerance=.03)
    parts = [dict(shape=clip, color=(.12,.53,.60))]
    parts.extend(dict(shape=n, color=(.69,.71,.75)) for n in nuts)
    preview(name+'.png', parts, (18,-45,72), (0,0,2), view_up=(0,1,0))


if __name__ == '__main__':
    main()
