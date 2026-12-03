"""XPlus holders for Fusion 360, fully parametric.

Run it from Utilities > Add-Ins > Scripts and Add-Ins > (+) > pick this folder > Run. It makes a new
design with one component per holder. Every size is a user parameter: Modify > Change Parameters, and
the whole timeline follows (fit, strap widths, magnet size, grip size...). Add fillets to taste after.

Holders (print in PLA or PETG, 0.2 mm layers, no supports):
  Strap plate    StickS3 on a wrist, arm or leg; a 25 mm hook-and-loop strap goes under it
  Head plate     StickS3 on a 40 mm elastic headband
  Grip           a handle: Joystick2 or Unit Key on top for the thumb, the StickS3 on its back
                 (two versions: the unit on top across the handle, or "in line": on the back face
                 above the StickS3, facing the same way as its screen, for the thumb)
  Remote         held like a remote: the StickS3 and the Key (or Joystick2) end to end, thumb on the unit
  Key base       Unit Key on the desk as a switch
  Big cap        a 30 mm cap for the Unit Key (standard cross stem); print it top face down

The StickS3 has a magnetic back: its holders have a pocket for a 10 x 2 mm disc (a steel disc always
attracts; a magnet must go the right way up). Low lips keep its buttons, screen and ports clear.
Sizes from M5Stack: StickS3 48 x 24 x 15 mm, Unit Joystick2 40 x 24 x 23.9, Unit Key 40 x 24 x 24.3.
Print one and check the fit; `fit` is the clearance each side.
"""
import traceback

import adsk.core
import adsk.fusion

# name, expression, comment (all lengths in mm; later ones may use earlier ones)
PARAMS = [
    ("fit", "0.4 mm", "clearance each side; more if it's tight"),
    ("wall", "2 mm", "lip thickness"),
    ("lip", "3 mm", "StickS3 lip height (keeps its side buttons clear)"),
    ("unitLip", "7 mm", "Joystick2 / Key lip height"),
    ("floorT", "5 mm", "floor under the StickS3 (more than the hollow underneath + magT, or the pocket breaks through)"),
    ("stickL", "48 mm", "StickS3 length"),
    ("stickW", "24 mm", "StickS3 width"),
    ("unitL", "40 mm", "Joystick2 / Unit Key length"),
    ("unitW", "24 mm", "Joystick2 / Unit Key width"),
    ("magD", "10.4 mm", "magnet or steel disc pocket diameter"),
    ("magT", "2.2 mm", "magnet pocket depth"),
    ("trayL", "stickL + 2 * fit + 2 * wall", "StickS3 tray outside length"),
    ("trayW", "stickW + 2 * fit + 2 * wall", "StickS3 tray outside width"),
    ("topL", "unitL + 2 * fit + 2 * wall", "unit tray outside length"),
    ("topW", "unitW + 2 * fit + 2 * wall", "unit tray outside width"),
    # strap plate
    ("strapW", "26 mm", "strap slot length (strap width + 1)"),
    ("strapT", "3.5 mm", "strap slot width (strap thickness + 0.5)"),
    ("strapSide", "9 mm", "plate beyond the tray each side, where the slots are"),
    ("strapUnder", "2 mm", "hollow underneath, to sit on the arm"),
    # head plate
    ("headW", "41 mm", "headband slot length"),
    ("headT", "3 mm", "headband slot width"),
    ("headSide", "8 mm", "plate beyond the tray each side"),
    ("headUnder", "1 mm", "hollow underneath"),
    # grip
    ("gripD", "32 mm", "handle diameter"),
    ("gripH", "95 mm", "handle height"),
    ("gripStickZ", "12 mm", "StickS3 tray's lower end, up the back"),
    ("gripBack", "gripD / 2 + 1 mm", "StickS3 pad's flat face, behind the handle's axis"),
    ("unitGap", "15 mm", "in-line grip: room between the StickS3 and the unit for the Grove plugs and the cable bend"),
    ("groveW", "6 mm", "cable groove width (a Grove cable is a flat 4-wire ribbon)"),
    ("groveD", "4 mm", "cable groove depth into the handle's side"),
    ("fingerR", "8 mm", "finger groove radius"),
    ("fingerZ", "22 mm", "lowest finger groove"),
    ("fingerPitch", "20 mm", "finger groove spacing"),
    # remote
    ("remL", "trayL + topL + 2 mm", "remote length: StickS3 and unit end to end"),
    # key base
    ("keyBaseL", "80 mm", "desk base length"),
    ("keyBaseW", "64 mm", "desk base width"),
    ("keyBaseT", "4 mm", "desk base thickness"),
    ("footD", "10.5 mm", "rubber foot recess diameter"),
    # big cap
    ("capD", "30 mm", "cap diameter"),
    ("capTop", "3 mm", "cap thickness"),
    ("capRiser", "6 mm", "stem length above the switch (raise if the cap touches the case)"),
]

app = adsk.core.Application.get()
ui = app.userInterface
design = None
VI = adsk.core.ValueInput.createByString
NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def P(x, y, z=0.0):
    return adsk.core.Point3D.create(x, y, z)


def ev(expr):
    """An expression's value in cm (Fusion's internal unit)."""
    return design.unitsManager.evaluateExpression(expr, "mm")


def plane_at(comp, z):
    if z in ("0", "0 mm"):
        return comp.xYConstructionPlane
    inp = comp.constructionPlanes.createInput()
    inp.setByOffset(comp.xYConstructionPlane, VI(z))
    pl = comp.constructionPlanes.add(inp)
    pl.isLightBulbOn = False
    return pl


def axes(sk):
    """Construction lines through the sketch origin, to centre things on."""
    lines = sk.sketchCurves.sketchLines
    h = lines.addByTwoPoints(sk.originPoint, P(1, 0))
    v = lines.addByTwoPoints(sk.originPoint, P(0, 1))
    h.isConstruction = v.isConstruction = True
    sk.geometricConstraints.addHorizontal(h)
    sk.geometricConstraints.addVertical(v)
    return h, v


def rect_sketch(comp, w, d, z):
    sk = comp.sketches.add(plane_at(comp, z))
    W, D = ev(w), ev(d)
    h, v = axes(sk)
    rect = sk.sketchCurves.sketchLines.addTwoPointRectangle(P(-W / 2, -D / 2), P(W / 2, D / 2))
    hor = [l for l in rect if abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-6][0]
    ver = [l for l in rect if abs(l.startSketchPoint.geometry.x - l.endSketchPoint.geometry.x) < 1e-6][0]
    gc, dims = sk.geometricConstraints, sk.sketchDimensions
    gc.addSymmetry(hor.startSketchPoint, hor.endSketchPoint, v)
    gc.addSymmetry(ver.startSketchPoint, ver.endSketchPoint, h)
    dims.addDistanceDimension(hor.startSketchPoint, hor.endSketchPoint,
                              adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
                              P(0, -D / 2 - 0.5)).parameter.expression = w
    dims.addDistanceDimension(ver.startSketchPoint, ver.endSketchPoint,
                              adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
                              P(W / 2 + 0.5, 0)).parameter.expression = d
    return sk


def circle_sketch(comp, dia, z):
    sk = comp.sketches.add(plane_at(comp, z))
    c = sk.sketchCurves.sketchCircles.addByCenterRadius(sk.originPoint, ev(dia) / 2)
    sk.sketchDimensions.addDiameterDimension(c, P(ev(dia), 0)).parameter.expression = dia
    return sk


def extrude(comp, sk, h):
    return comp.features.extrudeFeatures.addSimple(sk.profiles.item(0), VI(h), NEW).bodies.item(0)


def box(comp, w, d, h, z="0 mm", x=None, y=None):
    """A box w x d, centred on the Z axis (then moved by x, y), from z up h."""
    b = extrude(comp, rect_sketch(comp, w, d, z), h)
    if x or y:
        move(comp, b, x or "0 mm", y or "0 mm")
    return b


def cyl(comp, dia, h, z="0 mm", x=None, y=None):
    b = extrude(comp, circle_sketch(comp, dia, z), h)
    if x or y:
        move(comp, b, x or "0 mm", y or "0 mm")
    return b


def move(comp, body, x="0 mm", y="0 mm", z="0 mm"):
    coll = adsk.core.ObjectCollection.create()
    coll.add(body)
    inp = comp.features.moveFeatures.createInput2(coll)
    inp.defineAsTranslateXYZ(VI(x), VI(y), VI(z), True)
    comp.features.moveFeatures.add(inp)


def side_cyl(comp, dia, length, along):
    """A cylinder lying along X or Y, centred on the origin (extruded both ways from a side plane)."""
    plane = comp.yZConstructionPlane if along == "x" else comp.xZConstructionPlane
    sk = comp.sketches.add(plane)
    c = sk.sketchCurves.sketchCircles.addByCenterRadius(sk.originPoint, ev(dia) / 2)
    sk.sketchDimensions.addDiameterDimension(c, P(ev(dia), 0)).parameter.expression = dia
    inp = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), NEW)
    inp.setSymmetricExtent(VI(length), True)  # True: `length` is the whole length
    return comp.features.extrudeFeatures.add(inp).bodies.item(0)


def combine(comp, target, tools, op):
    coll = adsk.core.ObjectCollection.create()
    for t in tools:
        coll.add(t)
    inp = comp.features.combineFeatures.createInput(target, coll)
    inp.operation = op
    inp.isKeepToolBodies = False
    comp.features.combineFeatures.add(inp)


def new_component(name, x_cm):
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(x_cm, 0, 0)
    occ = design.rootComponent.occurrences.addNewComponent(m)
    occ.component.name = name
    return occ.component


# ---------------------------------------------------------------- holders
def plate(comp, slotW, slotT, side, under):
    """StickS3 on a strap: a plate, a tray with low lips (ends open), a slot each side, a hollow
    underneath and a magnet pocket."""
    plateW = f"trayW + 2 * {side}"
    body = box(comp, "trayL", plateW, "floorT")
    combine(comp, body, [box(comp, "trayL", "trayW", "floorT + lip")], JOIN)
    cuts = [
        box(comp, "stickL + 2 * fit", "stickW + 2 * fit", "lip + 1 mm", "floorT"),
        box(comp, "trayL + 2 mm", "stickW + 2 * fit - 6 mm", "lip + 1 mm", "floorT"),
        box(comp, slotW, slotT, "floorT + 2 mm", "-1 mm", y=f"trayW / 2 + {side} / 2"),
        box(comp, slotW, slotT, "floorT + 2 mm", "-1 mm", y=f"-(trayW / 2 + {side} / 2)"),
        box(comp, "trayL + 2 mm", "stickW + 2 * fit", under, "-1 mm"),
        cyl(comp, "magD", "magT + 1 mm", "floorT - magT"),
    ]
    # the hollow starts 1 mm below the plate, so it must reach 1 mm further up
    move(comp, cuts[4], "0 mm", "0 mm", "1 mm")
    combine(comp, body, cuts, CUT)


def grip(comp, along="x"):
    """along "x": the unit on top of the handle, across it; its cable down a groove in the side.
    along "y" (in line): the unit on the back face with the StickS3, above it and facing the same way
    as the screen (thumb on it); their open ends face each other for a short cable."""
    unitZ = "gripStickZ + trayL + unitGap"  # in line: the unit tray's lower end
    height = "gripH" if along == "x" else f"{unitZ} + topL"
    body = cyl(comp, "gripD", height)
    if along == "x":  # neck and unit tray on top
        combine(comp, body, [box(comp, "topL", "topW", "16 mm + unitLip", "gripH - 12 mm")], JOIN)
        combine(comp, body, [
            box(comp, "unitL + 2 * fit", "unitW + 2 * fit", "unitLip + 1 mm", "gripH + 4 mm"),
            box(comp, "2 * wall + 2 mm", "unitW + 2 * fit - 6 mm", "unitLip + 1 mm", "gripH + 4 mm", x="topL / 2"),
        ], CUT)
    else:  # unit tray on the back face, above the StickS3, lips unitLip out from the face
        combine(comp, body, [
            box(comp, "topW", "gripBack", "topL", unitZ, y="-gripBack / 2"),
            box(comp, "topW", "unitLip + 1 mm", "topL", unitZ, y="-(gripBack + unitLip / 2 - 0.5 mm)"),
        ], JOIN)
        uout = "-(gripBack + unitLip / 2 + 0.5 mm)"
        combine(comp, body, [
            box(comp, "unitW + 2 * fit", "unitLip + 1 mm", "unitL + 2 * fit", f"{unitZ} + wall", y=uout),
            box(comp, "unitW + 2 * fit - 6 mm", "unitLip + 1 mm", "2 * wall + 2 mm", f"{unitZ} - 1 mm", y=uout),
        ], CUT)
    # StickS3 on the back (-Y): a pad as wide as its tray, from the handle's middle to a flat face
    # `gripBack` behind the axis, then lips `lip` out from that face (screen outwards, ends open)
    combine(comp, body, [
        box(comp, "trayW", "gripBack", "trayL", "gripStickZ", y="-gripBack / 2"),
        box(comp, "trayW", "lip + 1 mm", "trayL", "gripStickZ", y="-(gripBack + lip / 2 - 0.5 mm)"),
    ], JOIN)
    out = "-(gripBack + lip / 2 + 0.5 mm)"  # from the face outwards, lip + 1 mm deep
    combine(comp, body, [
        box(comp, "stickW + 2 * fit", "lip + 1 mm", "stickL + 2 * fit", "gripStickZ + wall", y=out),
        box(comp, "stickW + 2 * fit - 6 mm", "lip + 1 mm", "trayL + 2 mm", "gripStickZ - 1 mm", y=out),
    ], CUT)
    # magnet pocket in the pad's face: a cylinder along Y centred on the face, so magT deep
    mag = side_cyl(comp, "magD", "2 * magT", "y")
    move(comp, mag, "0 mm", "-gripBack", "gripStickZ + trayL / 2")
    # finger grooves on the front, and (across) a cable groove down the side, open to the outside
    # so the cable lays in from the side (the plugs needn't pass through it)
    fingers = [] if along == "y" else [box(comp, "groveD * 2", "groveW", "gripH", "gripH / 3", x="gripD / 2")]
    for i in range(3):
        f = side_cyl(comp, "2 * fingerR", "gripD + 4 mm", "x")
        move(comp, f, "0 mm", "gripD / 2 + fingerR - 2 mm", f"fingerZ + {i} * fingerPitch")
        fingers.append(f)
    combine(comp, body, [mag] + fingers, CUT)


def remote(comp):
    """Held in the hand like a remote: the StickS3 and a unit (the Key under the thumb) end to end on
    one plate, their facing ends open for the cable."""
    body = box(comp, "remL", "topW", "floorT")
    xs, xu = "-(remL / 2) + trayL / 2", "remL / 2 - topL / 2"
    combine(comp, body, [box(comp, "trayL", "trayW", "floorT + lip", x=xs),
                         box(comp, "topL", "topW", "floorT + unitLip", x=xu)], JOIN)
    combine(comp, body, [
        box(comp, "stickL + 2 * fit", "stickW + 2 * fit", "lip + 1 mm", "floorT", x=xs),
        box(comp, "trayL + 2 mm", "stickW + 2 * fit - 6 mm", "lip + 1 mm", "floorT", x=xs),
        box(comp, "unitL + 2 * fit", "unitW + 2 * fit", "unitLip + 1 mm", "floorT", x=xu),
        box(comp, "2 * wall + 2 mm", "unitW + 2 * fit - 6 mm", "unitLip + 1 mm", "floorT", x="remL / 2 - topL"),
        cyl(comp, "magD", "magT + 1 mm", "floorT - magT", x=xs),
    ], CUT)


def key_base(comp):
    body = box(comp, "keyBaseL", "keyBaseW", "keyBaseT")
    combine(comp, body, [box(comp, "topL", "topW", "keyBaseT + unitLip")], JOIN)
    cuts = [
        box(comp, "unitL + 2 * fit", "unitW + 2 * fit", "unitLip + 1 mm", "keyBaseT"),
        box(comp, "2 * wall + 2 mm", "unitW + 2 * fit - 6 mm", "unitLip + 1 mm", "keyBaseT", x="topL / 2"),
        box(comp, "(keyBaseL - topL) / 2 + 2 mm", "6 mm", "3 mm", "keyBaseT - 2 mm", x="(keyBaseL + topL) / 4"),
    ]
    for sx in ("", "-"):
        for sy in ("", "-"):
            cuts.append(cyl(comp, "footD", "2 mm", "-1 mm", x=f"{sx}(keyBaseL / 2 - 10 mm)", y=f"{sy}(keyBaseW / 2 - 10 mm)"))
    combine(comp, body, cuts, CUT)


def big_cap(comp):
    body = cyl(comp, "capD", "capTop")
    combine(comp, body, [cyl(comp, "5.6 mm", "capRiser + 4 mm", "capTop")], JOIN)
    combine(comp, body, [
        box(comp, "4.2 mm", "1.35 mm", "5 mm", "capTop + capRiser"),
        box(comp, "1.35 mm", "4.2 mm", "5 mm", "capTop + capRiser"),
    ], CUT)


def run(context):
    global design
    try:
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        doc.name = "XPlus holders"
        for name, expr, comment in PARAMS:
            design.userParameters.add(name, VI(expr), "mm", comment)
        steps = [
            ("Strap plate", lambda c: plate(c, "strapW", "strapT", "strapSide", "strapUnder")),
            ("Head plate", lambda c: plate(c, "headW", "headT", "headSide", "headUnder")),
            ("Grip", grip),
            ("Grip, unit in line", lambda c: grip(c, "y")),
            ("Remote", remote),
            ("Key base", key_base),
            ("Big cap", big_cap),
        ]
        for i, (name, make) in enumerate(steps):
            make(new_component(name, i * 10.0))  # 100 mm apart
        app.activeViewport.fit()
        ui.messageBox("XPlus holders made. Modify > Change Parameters to adjust; right-click a body > "
                      "Save As Mesh for an STL.")
    except Exception:
        ui.messageBox("XPlus holders failed:\n" + traceback.format_exc())
