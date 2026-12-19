# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""v21 chassis with rear apertures adjusted from measurements of the printed gauge."""
import json

import cadquery as cq

import build_enclosure_v18 as compact
import build_enclosure_v19 as stack
import build_enclosure_v20 as rear
import build_enclosure_v21 as chassis
from build_enclosure import OUT, box, _overlap
from build_enclosure_v15 import preview
from build_enclosure_v17 import DEPTH, WALL
from build_enclosure_v20 import WIDTH, INNER, HEAT, SWITCH

FOLDER = OUT/'parts_v22'
FIT = rear.RearFit(switch_slot=(12.6, 19.6), switch_body=(11.88, 18.2),
                   xt_slot=(19.6, 12.6, 3.8), xt_body=(18.8, 11.54, 3.8),
                   flat_toward_switch=True)


def check_panel(panel):
    # Compare against the previous panel outside the two cutouts, including the
    # screw holes, counterbores, snap-in ledge and sliding rail profiles.
    old = rear.drill(compact.blank_panel(width=WIDTH))
    for (x, z), (w, h) in [(HEAT, FIT.xt_slot[:2]), (SWITCH, FIT.switch_slot)]:
        old = old.cut(box(x-w/2-.01, INNER-.1, z-h/2-.01, w+.02, WALL+.2, h+.02))
    assert old.cut(panel).val().Volume() < 1e-5
    x, z = HEAT
    # The outer corners on the switch side must pass all the way through.
    # At the other end the same probes must hit the two retained fillets.
    for sign in (-1, 1):
        test = box(x+9.1, INNER, z+sign*5.5-.1, .2, WALL, .2)
        assert _overlap(panel, test) < 1e-6
        assert _overlap(panel, test.translate((-18.4, 0, 0))) > .11
    land = (rear.XT_PITCH-rear.XT_CLEARANCE-FIT.xt_slot[0])/2
    assert land >= 1
    return dict(SW1_body=FIT.switch_body, heater_body_w_h_r=FIT.xt_body,
                heater_flat_side='SW1', heater_rounded_side='USB', screw_web_mm=land)


def export_coupon(panel):
    # Crop the production part so the pocket and the clip thickness are identical.
    sample = panel.intersect(box(44, INNER-1, 32, 80, WALL+2, 30))
    sample = compact.on_bed(sample, -90)
    assert sample.val().isValid() and len(sample.val().Solids()) == 1
    for ext in ('stl', 'step'):
        cq.exporters.export(sample, str(FOLDER/f'95_Essai_XT60_switch.{ext}'), tolerance=.04)


def main():
    printed, parts, routes, _, report = chassis.build_checked(FIT)
    panel = printed[2]
    report['rear_fit'] = check_panel(panel['shape'])
    FOLDER.mkdir(exist_ok=True)
    export_coupon(panel['shape'])
    compact.export_parts(printed, FOLDER, WIDTH, membranes={'NTC_PROBE':rear.PROBE})
    print('Rear panel and fit coupon exported', flush=True)
    preview('preview_v22_panel.png', [panel], (WIDTH/2, DEPTH+200, 35), (WIDTH/2, DEPTH, 35))
    stack.export_tools(FOLDER)
    rear.export_checks(printed, parts, routes, FOLDER, 'v22', FIT)
    stack.export_views(printed, parts, 'v22', WIDTH)
    (OUT/'validation_v22.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')


if __name__ == '__main__':
    main()
