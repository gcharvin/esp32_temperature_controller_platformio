# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""Regular ventilation, same hardware and mounts as the 137 mm v20."""
import json
import math

import cadquery as cq

import build_enclosure_v18 as compact
import build_enclosure_v19 as stack
import build_enclosure_v20 as previous
import build_tmp117_mount as sensor
from build_enclosure import OUT, box
from build_enclosure_v15 import contacts, preview
from build_enclosure_v17 import DEPTH, WALL
from build_enclosure_v20 import WIDTH

FOLDER = OUT/'parts_v21'
COUNT = 10
PITCH = (sensor.CLAMP_HOLES[1]-sensor.CLAMP_HOLES[0])/2
CENTERS = [round(DEPTH/2+(i-(COUNT-1)/2)*PITCH, 3) for i in range(COUNT)]
SENSOR_Y = CENTERS[4]  # 4th and 6th lower slots, counted from the front


def check_vents(shell):
    # Check every through profile on the finished solid after adding the PCB supports.
    gauges = []
    for x in (-.1, WIDTH-WALL-.1):
        for z in (14.5, 48.5):
            for y in CENTERS:
                gauges.append(cq.Workplane('YZ', origin=(x, y, z))
                              .slot2D(13, 3.2, 90).extrude(WALL+.2).val())
    assert shell.val().intersect(cq.Compound.makeCompound(gauges)).Volume() < 1e-5
    assert math.isclose(CENTERS[0]+CENTERS[-1], DEPTH)
    assert all(math.isclose(b-a, PITCH) for a, b in zip(CENTERS, CENTERS[1:]))
    assert all(math.isclose(SENSOR_Y+d, CENTERS[i]) for d, i in zip(sensor.CLAMP_HOLES, (3, 5)))
    return dict(centers_y_mm=CENTERS, centers_z_mm=[14.5, 48.5], pitch_mm=PITCH,
                width_mm=3.2, height_mm=13, through_slots=len(gauges))


def check_sensor(printed, parts, routes):
    holder = sensor.holder()
    shift = SENSOR_Y-sensor.WALL_CENTER_Y
    local = sensor.fitted_parts(holder)
    fitted = [dict(p, shape=p['shape'].translate((0, shift, 0)), group='TMP117') for p in local]
    collisions = contacts(fitted, printed+parts+routes)
    assert not collisions, collisions
    # Install after A but before B. Reuse the holder's bolt, washer, plug and
    # removal checks in its original coordinate frame with B and the lid removed.
    fixed = [dict(p, shape=p['shape'].translate((0, -shift, 0))) for p in printed+parts
             if p['group'] not in ('B', 'lid') and not p['name'].startswith('Clip_B')]
    sensor.validate(holder, local, fixed)
    return fitted


def build_checked(fit=previous.RearFit()):
    printed, parts, clips, latches = previous.build(CENTERS, SENSOR_Y, fit)
    shell = printed[0]['shape']
    vents = check_vents(shell)
    print('Vents', vents, flush=True)
    report, routes = previous.validate(printed, parts, clips, latches, SENSOR_Y, fit)
    fitted = check_sensor(printed, parts, routes)
    report.update(vents=vents, TMP117=dict(lower_left_indices=[4, 6],
                  bolt_y_mm=[CENTERS[3], CENTERS[5]], support_center_y_mm=SENSOR_Y,
                  bolt_z_mm=sensor.CLAMP_CENTER_Z, holder_checked=True))
    return printed, parts, routes, fitted, report


def main():
    printed, parts, routes, fitted, report = build_checked()
    shell = printed[0]['shape']
    compact.export_parts(printed, FOLDER, WIDTH, membranes={'NTC_PROBE':previous.PROBE})
    stack.export_tools(FOLDER)
    previous.export_checks(printed, parts, routes, FOLDER, 'v21')
    stack.export_views(printed, parts, 'v21', WIDTH)
    preview('preview_v21_side.png', printed+parts, (500, 75, 38), (WIDTH/2, 75, 36))
    crop = box(0, 37, 0, 22, 72, 43)
    context = [dict(printed[0], shape=shell.intersect(crop))]
    preview('preview_v21_TMP117.png', context+fitted, (110, 97, 52), (8, SENSOR_Y, 20))
    (OUT/'validation_v21.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')


if __name__ == '__main__':
    main()
