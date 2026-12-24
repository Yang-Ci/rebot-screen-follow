"""Regenerate the one-piece B601 RS screen adapter. CadQuery 2.4, millimetres.

X: right as viewed from the display. Y: up. Z: towards the viewer.
Z=0 faces J6, Z=5 faces the monitor. Origin: VESA pattern centre.
"""
from pathlib import Path
from itertools import product
import math
import cadquery as cq

HERE = Path(__file__).resolve().parent
NAME = 'B601_RS_VESA75_D435i_5mm'
THICKNESS = 5.
TOP = 103.                 # Approximate height above VESA centre at HOME.
SLOT_LOW = TOP + 16.       # 12.5 mm half camera height + 3.5 mm gap.
SLOT_HIGH = SLOT_LOW + 16.
CAMERA_CENTRE = SLOT_LOW + 11.
SLOT_WIDTH = 3.5


def blank(width, height, centre, r):
    return (cq.Workplane('XY').center(0, centre)
            .rect(width, height).extrude(THICKNESS).edges('|Z').fillet(r))


def plate():
    # Retain the 90 x 90 mm R4 original. Blend the shoulders into two uprights.
    base = blank(90, 90, 0, 4)
    top = SLOT_HIGH + 7.
    support = blank(60, top, top / 2, 5)
    body = base.union(support)
    for x in (-30, 30):
        body = body.edges(cq.selectors.NearestToPointSelector((x, 45, THICKNESS/2))).fillet(8)
    window_top = SLOT_LOW - 8.
    body = body.cut(blank(30, window_top - 45, (45 + window_top) / 2, 7))

    # Same through holes, recesses, flats and taper as the supplied 5 mm adapter.
    def cylinder(x, y, r, start=0., end=THICKNESS):
        return cq.Solid.makeCylinder(r, end-start, (x, y, start))

    body = body.cut(cylinder(0, 0, 3.25)).cut(cylinder(0, 0, 6.25, end=2))
    for sx, sy in product((-1, 1), repeat=2):
        x, y = sx * 13.535, sy * 13.535
        body = body.cut(cylinder(x, y, 1.7))
        hexagon = (cq.Workplane('XY', origin=(x, y, 2.4))
                   .polygon(6, 5.8 / math.cos(math.pi / 6)).extrude(2.6)
                   .rotate((x, y, 0), (x, y, 1), 30))
        body = body.cut(hexagon)
        x, y = sx * 37.5, sy * 37.5
        body = body.cut(cylinder(x, y, 2.25))
        body = body.cut(cylinder(x, y, 5.25, end=3.25))
        body = body.cut(cq.Solid.makeCone(5.25, 4.5, .75, (x, y, 3.25)))

    for x in (-22.5, 22.5):
        slot = (cq.Workplane('XY').center(x, (SLOT_LOW + SLOT_HIGH) / 2)
                .slot2D(SLOT_HIGH - SLOT_LOW + SLOT_WIDTH, SLOT_WIDTH, 90)
                .extrude(THICKNESS))
        body = body.cut(slot)
    return body.val()


def camera():
    # Envelope for checking the screen edge and screw axes, not a printable part.
    housing = (cq.Workplane('XY', origin=(0, CAMERA_CENTRE, THICKNESS))
               .rect(90, 25).extrude(25.05).edges('|Z').fillet(12.4))
    for x in (-22.5, 22.5):
        housing = housing.cut(cq.Solid.makeCylinder(1.5, 3, (x, CAMERA_CENTRE, THICKNESS)))
    return housing.val()


def validate(p):
    assert p.isValid() and len(p.Solids()) == 1
    assert SLOT_LOW - 12.5 - TOP >= 3.5
    assert SLOT_LOW <= CAMERA_CENTRE <= SLOT_HIGH
    assert p.intersect(camera()).Volume() < 1e-6
    # Test the full adjustment stroke, including the two rounded ends.
    for x in (-22.5, 22.5):
        for y in (SLOT_LOW, CAMERA_CENTRE, SLOT_HIGH):
            gauge = cq.Solid.makeCylinder(1.7, THICKNESS, (x, y, 0))
            assert p.intersect(gauge).Volume() < 1e-6
    for sx, sy in product((-1, 1), repeat=2):
        for xy, radius in [(13.535, 1.7), (37.5, 2.25)]:
            gauge = cq.Solid.makeCylinder(radius, THICKNESS, (sx*xy, sy*xy, 0))
            assert p.intersect(gauge).Volume() < 1e-6


if __name__ == '__main__':
    p = plate()
    validate(p)
    cq.exporters.export(p, str(HERE / (NAME + '.step')))
    p.exportStl(str(HERE / (NAME + '.stl')), tolerance=.01, angularTolerance=.09, relative=False)
    assembly = cq.Assembly(name='D435i_mount_preview')
    assembly.add(p, name='VESA75_adapter', color=cq.Color(.15, .34, .36))
    assembly.add(camera(), name='D435i_envelope_only', color=cq.Color(.77, .80, .81))
    assembly.save(str(HERE / 'assembly_preview.step'))
    print(f'Volume {p.Volume()/1000:.2f} cm3, camera Y = {SLOT_LOW} to {SLOT_HIGH} mm')
