# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""Bolt-on Adafruit 4821 holder for the existing v0.17 left wall."""
import math

import cadquery as cq

from build_enclosure import OUT, _overlap, box, fuse
from build_enclosure_v15 import contacts, preview
from build_enclosure_v17 import HEIGHT, WALL, build

# Local X follows the vent row. Local Y points up in the case and local Z
# points into the case. The flat back of the holder is local Z=0 for printing.
WALL_CENTER_Y = 81.0
CLAMP_CENTER_Z = 11.6
CLAMP_HOLES = (-9.6, 9.6)  # v0.17 vent slots 7 and 10 from the front
CLAMP_THICKNESS = 4.4
STANDOFF = 7.0

# EagleCAD for Adafruit 4821, with the PCB's centre 23 mm above the case base.
PCB_WIDTH, PCB_HEIGHT, PCB_THICKNESS = 25.4, 17.78, 1.6
PCB_CENTER = 23.0 - CLAMP_CENTER_Z
PCB_HOLES = (-10.16, 10.16)
PCB_HOLE_Y = PCB_CENTER - 6.35


def round_at(x, y, z, diameter, height):
    return cq.Workplane("XY", origin=(x, y, z)).circle(diameter / 2).extrude(height)


def hex_at(x, y, z, across_flats, height):
    return (cq.Workplane("XY", origin=(x, y, z))
            .polygon(6, across_flats / math.cos(math.pi / 6)).extrude(height))


def holder():
    ears = [round_at(x, 0, 0, 7, CLAMP_THICKNESS) for x in CLAMP_HOLES]
    bridge = box(-9.6, -1.5, 0, 19.2, 3, 2.4)
    bosses = [round_at(x, PCB_HOLE_Y, 0, 6, STANDOFF) for x in PCB_HOLES]
    shape = fuse([bridge, *ears, *bosses])
    for x in CLAMP_HOLES:
        shape = shape.cut(round_at(x, 0, -.1, 2.9, CLAMP_THICKNESS + .2))
        shape = shape.cut(hex_at(x, 0, 2.3, 5.2, CLAMP_THICKNESS - 2.2))
    for x in PCB_HOLES:
        shape = shape.cut(round_at(x, PCB_HOLE_Y, -.1, 2.3, STANDOFF + .2))
        shape = shape.cut(hex_at(x, PCB_HOLE_Y, -.1, 4.2, 2.6))
    return shape.clean()


def in_case(shape):
    return (shape.rotate((0, 0, 0), (1, 0, 0), 90)
            .rotate((0, 0, 0), (0, 0, 1), 90)
            .translate((WALL, WALL_CENTER_Y, CLAMP_CENTER_Z)))


def part(name, shape, color):
    return dict(name=name, shape=in_case(shape), color=color)


def fitted_parts(shape):
    pcb = box(-PCB_WIDTH / 2, PCB_CENTER - PCB_HEIGHT / 2, STANDOFF,
              PCB_WIDTH, PCB_HEIGHT, PCB_THICKNESS).edges("|Z").fillet(2.54)
    for x in PCB_HOLES:
        pcb = pcb.cut(round_at(x, PCB_HOLE_Y, STANDOFF - .1, 2.5, PCB_THICKNESS + .2))
        pcb = pcb.cut(round_at(x, PCB_CENTER + 6.35, STANDOFF - .1, 2.5, PCB_THICKNESS + .2))
    face = STANDOFF + PCB_THICKNESS
    package = box(-1, PCB_CENTER - 1, face, 2, 2, 1)
    connectors = [
        box(x - 2.2, PCB_CENTER - 3.1, face, 4.4, 6.2, 3)
        for x in PCB_HOLES
    ]
    return [
        part("Support TMP117", shape, (.89, .44, .12)),
        part("PCB Adafruit 4821", pcb, (.12, .32, .22)),
        part("TMP117", package, (.12, .13, .15)),
        *[part(f"Prise STEMMA QT {index}", body, (.93, .90, .77))
          for index, body in enumerate(connectors, 1)],
    ]


def validate(shape, fitted, hardware):
    assert len(shape.val().Solids()) == 1 and shape.val().isValid()
    shell = hardware[0]["shape"]
    fit = contacts(fitted, hardware + fitted)
    assert not fit, fit
    for x in CLAMP_HOLES:
        bolt = round_at(x, 0, -WALL - .5, 2.5, 8)
        assert _overlap(in_case(bolt), shell) < 1e-5, "M2.5 shank clears the vent"
        assert _overlap(bolt, shape) < 1e-5, "M2.5 shank clears the holder"
        washer = round_at(x, 0, -WALL, 6, .1).cut(round_at(x, 0, -WALL - .1, 2.7, .3))
        assert _overlap(in_case(washer), shell) > .5, "Washer bears on the outer wall"
    for x in PCB_HOLES:
        bolt = round_at(x, PCB_HOLE_Y, STANDOFF + PCB_THICKNESS - 8, 2, 8)
        assert _overlap(bolt, shape) < 1e-5, "M2 shank clears the holder"
        assert _overlap(in_case(bolt), fitted[1]["shape"]) < 1e-5, "M2 shank clears the PCB"
    # Reserve room for the plug and cable bend at the rear-facing connector.
    cable = part("Fiche et sortie de câble", box(PCB_WIDTH / 2, PCB_CENTER - 4,
                 STANDOFF + PCB_THICKNESS, 14, 8, 4.5), (.22, .22, .22))
    clearance = contacts([cable], hardware)
    assert not clearance, clearance
    # Remove the lid, unplug the sensor, and remove both exterior screws.
    # Shift the loaded mount clear of the wall, then lift it above the rim.
    fixed = [item for item in hardware if item["group"] != "lid"]
    sweeps = []
    for item in fitted:
        bounds = item["shape"].val().BoundingBox()
        pull = box(bounds.xmin, bounds.ymin, bounds.zmin,
                   bounds.xlen + 3, bounds.ylen, bounds.zlen)
        lift = box(bounds.xmin + 3, bounds.ymin, bounds.zmin,
                   bounds.xlen, bounds.ylen, bounds.zlen + HEIGHT)
        sweeps.extend((dict(item, shape=pull), dict(item, shape=lift)))
    collisions = contacts(sweeps, fixed)
    assert not collisions, collisions


def main():
    printed, electronics, _, _ = build()
    shape = holder()
    fitted = fitted_parts(shape)
    validate(shape, fitted, printed + electronics)

    folder = OUT / "parts_v17"
    folder.mkdir(exist_ok=True)
    step = folder / "04_Support_TMP117.step"
    cq.exporters.export(shape, str(step))
    assert cq.importers.importStep(str(step)).val().isValid(), step
    cq.exporters.export(shape, str(step.with_suffix(".stl")), tolerance=.04)

    crop = box(0, WALL_CENTER_Y - 36, 0, 22, 63, 37)
    context = [dict(item, shape=item["shape"].intersect(crop))
               for item in printed + electronics if _overlap(item["shape"], crop) > 1e-4]
    preview("preview_v17_TMP117.png", context + fitted,
            (82, WALL_CENTER_Y + 38, 68), (8, WALL_CENTER_Y, 19))


if __name__ == "__main__":
    main()
