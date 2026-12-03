"""XPlus holders for Fusion 360, fully parametric.

Run it from Utilities > Add-Ins > Scripts and Add-Ins > (+) > pick this folder > Run. It makes a new
design with one component per holder. Every size is a user parameter: Modify > Change Parameters, and
the whole timeline follows. Right-click a body > Save As Mesh for an STL.

Holders (print in PLA or PETG, 0.2 mm layers, no supports; the grips stand upright):
  Strap plate    StickS3 on a wrist, arm or leg; a 25 mm hook-and-loop strap goes under it
  Head plate     StickS3 on a 40 mm elastic headband
  Grip           a built-up handle: a Joystick2 or Unit Key on top (tilted to the thumb), the
                 StickS3 on its back; a wrist-strap slot in the flared base
  Grip, in line  the unit on the back face above the StickS3, facing the same way as its screen
  Remote         held like a remote: the StickS3 and the Key (or Joystick2) end to end
  Key base       Unit Key on the desk as a switch; strap slots to fix it to a chair arm or table
  Big cap        a 30 mm cap for the Unit Key (standard cross stem); print it top face down
  Buff clip      StickS3 clipped onto a Buff (or any fabric headband, hat or collar): a springy tongue
                 underneath with a ridge that pinches the fabric. Print it standing on one end, so
                 the tongue bends along its layers and doesn't snap
  Band saddle    StickS3 on a rolled-up Buff worn as a headband: a rounded channel underneath that the
                 roll sits in, closed behind by a thin back plate that slides in from one end (a Buff
                 is a closed loop, so it can't be threaded). Measure the roll as worn (bandH top to
                 bottom, bandT out from the head). Print the saddle standing on one end, the back flat

Holding the StickS3 securely: its magnetic back on one or two discs (magD x magT; magPitch > 0 makes
two pockets that far apart), corner posts with small snap lips over its top edges (snap; 0 = none),
and low side lips. The posts sit at the corners (postL long), clear of the middle of the sides.
Steel discs always attract; magnets must go the right way up (try before gluing).
Mounting: the grips, remote and key base have a hole underneath for a 1/4"-20 heat-set insert
(mountD x mountDepth), the camera thread that mounting arms use. Check your insert's hole size.
Sizes from M5Stack: StickS3 48 x 24 x 15 mm, Unit Joystick2 40 x 24 x 23.9, Unit Key 40 x 24 x 24.3.
Print one tray first and check the fit; `fit` is the clearance each side.

It asks which holders to make (all by default) and shows its progress; Cancel stops it and keeps what's
made. Each step goes in build.log next to this script, so a slow or stuck step can be found.
"""
import os
import time
import traceback

import adsk.core
import adsk.fusion

# name, expression, comment[, unit] (lengths in mm unless a unit is given; later ones may use earlier ones)
PARAMS = [
    ("fit", "0.4 mm", "clearance each side; more if it's tight"),
    ("wall", "2 mm", "lip and post thickness"),
    ("edgeR", "2.5 mm", "rounded corners"),
    ("lip", "3 mm", "StickS3 side lip height"),
    ("unitLip", "7 mm", "Joystick2 / Key lip height"),
    ("stickL", "48 mm", "StickS3 length"),
    ("stickW", "24 mm", "StickS3 width"),
    ("stickH", "15 mm", "StickS3 thickness (the snap lips sit just above it)"),
    ("unitL", "40 mm", "Joystick2 / Unit Key length"),
    ("unitW", "24 mm", "Joystick2 / Unit Key width"),
    ("postL", "6 mm", "corner post length along each side (keep it clear of the side buttons)"),
    ("snap", "0.6 mm", "snap lip overhang over the StickS3's top edge (0 = none)"),
    ("snapH", "1.2 mm", "snap lip thickness"),
    ("magD", "10.4 mm", "magnet or steel disc pocket diameter"),
    ("magT", "2.2 mm", "magnet pocket depth"),
    ("magPitch", "0 mm", "0 = one pocket; more = two pockets this far apart (e.g. 22 mm)"),
    ("trayL", "stickL + 2 * fit + 2 * wall", "StickS3 tray outside length"),
    ("trayW", "stickW + 2 * fit + 2 * wall", "StickS3 tray outside width"),
    ("topL", "unitL + 2 * fit + 2 * wall", "unit tray outside length"),
    ("topW", "unitW + 2 * fit + 2 * wall", "unit tray outside width"),
    ("mountD", "8 mm", "hole for a 1/4\"-20 heat-set insert (check your insert)"),
    ("mountDepth", "8 mm", "insert hole depth"),
    # strap plate
    ("strapW", "26 mm", "strap slot length (strap width + 1)"),
    ("strapT", "3.5 mm", "strap slot width (strap thickness + 0.5)"),
    ("strapSide", "9 mm", "plate beyond the tray each side, where the slots are"),
    ("armR", "40 mm", "underside curve radius, to sit on the arm"),
    ("armDip", "2.5 mm", "how deep the underside curve goes in the middle"),
    ("strapFloor", "armDip + magT + 1.2 mm", "plate thickness under the StickS3"),
    # head plate
    ("headW", "41 mm", "headband slot length"),
    ("headT", "3 mm", "headband slot width"),
    ("headSide", "8 mm", "plate beyond the tray each side"),
    ("headR", "90 mm", "underside curve radius, to sit on the head"),
    ("headDip", "1.5 mm", "how deep the underside curve goes"),
    ("headFloor", "headDip + magT + 1.2 mm", "plate thickness under the StickS3"),
    # grips
    ("gripD", "38 mm", "handle width, side to side (a built-up handle is easier to hold)"),
    ("gripDy", "32 mm", "handle depth, front to back (no more than gripD)"),
    ("gripH", "100 mm", "handle height to the top tray"),
    ("flare", "5 mm", "base flare each side, so it doesn't slip out of the hand"),
    ("flareH", "12 mm", "base flare height"),
    ("neckH", "14 mm", "smooth neck from the handle to the top tray"),
    ("gripTilt", "15", "top tray tilt towards the thumb (the back); 0 = flat", "deg"),
    ("trayBase", "5 mm", "top tray floor"),
    ("lanyardW", "14 mm", "wrist-strap slot width, through the base"),
    ("lanyardT", "4 mm", "wrist-strap slot height"),
    ("gripStickZ", "flareH + 4 mm", "StickS3 tray's lower end, up the back"),
    ("gripBack", "gripDy / 2 + 1 mm", "StickS3 pad's flat face, behind the handle's axis"),
    ("unitGap", "15 mm", "in-line grip: room between the StickS3 and the unit for the plugs"),
    ("groveW", "6 mm", "cable groove width (a Grove cable is a flat 4-wire ribbon)"),
    ("groveD", "4 mm", "cable groove depth into the handle's side"),
    ("fingerR", "8 mm", "finger groove radius"),
    ("fingerZ", "flareH + 14 mm", "lowest finger groove"),
    ("fingerPitch", "21 mm", "finger groove spacing"),
    # remote
    ("remL", "trayL + topL + 2 mm", "remote length: StickS3 and unit end to end"),
    ("remT", "mountDepth + 3 mm", "remote floor (2 mm above the insert hole, so pressing the insert in doesn't melt through)"),
    # key base
    ("keyBaseL", "84 mm", "desk base length"),
    ("keyBaseW", "64 mm", "desk base width"),
    ("keyBaseT", "mountDepth + 3 mm", "desk base thickness (2 mm above the insert hole)"),
    ("footD", "10.5 mm", "rubber foot recess diameter"),
    # buff clip
    ("clipT", "2.2 mm", "buff clip tongue thickness (thinner = springier)"),
    ("clipGap", "1.6 mm", "gap between the tongue and the plate, for the fabric"),
    ("clipBump", "1.2 mm", "ridge near the tongue's tip; it pinches the fabric (gap left = clipGap - clipBump)"),
    ("clipL", "34 mm", "tongue width along the band"),
    ("clipSpine", "3 mm", "the clip's closed edge"),
    ("buffFloor", "magT + 1.2 mm", "plate thickness under the StickS3"),
    # band saddle
    ("bandH", "22 mm", "rolled band's height, top to bottom, as worn"),
    ("bandT", "12 mm", "rolled band's thickness, out from the head (no more than bandH)"),
    ("saddleWall", "2.5 mm", "band saddle's side walls, outside the back plate's grooves"),
    ("backT", "1.6 mm", "sliding back plate thickness (against the head)"),
    ("backSlot", "1.5 mm", "how far the back plate's edges sit in the side grooves"),
    ("backLip", "1.2 mm", "lip under the back plate's edges"),
    ("saddleFloor", "magT + 1.2 mm", "plate thickness under the StickS3"),
    # big cap
    ("capD", "30 mm", "cap diameter"),
    ("capTop", "3 mm", "cap thickness"),
    ("capRiser", "6 mm", "stem length above the switch (raise if the cap touches the case)"),
]

app = adsk.core.Application.get()
ui = app.userInterface
design = None
warnings = []
progress = None
log = None
count = 0
part = ""
started = 0.0
VI = adsk.core.ValueInput.createByString
NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def P(x, y, z=0.0):
    return adsk.core.Point3D.create(x, y, z)


class Cancelled(Exception):
    pass


def step(what):
    """Called after each feature: the log, the progress dialog, and a chance for Fusion to redraw or cancel."""
    global count
    count += 1
    t = time.time() - started
    if log:
        log.write(f"{t:7.1f} s  {part}: {count} {what}\n")
        log.flush()
    if progress:
        progress.message = f"{part}: {count} features, {t:.0f} s"
        progress.progressValue = count % 100
        adsk.doEvents()
        if progress.wasCancelled:
            raise Cancelled()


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


def rect_sketch(comp, w, d, z="0 mm"):
    sk = comp.sketches.add(plane_at(comp, z))
    sk.isComputeDeferred = True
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
    sk.isComputeDeferred = False
    return sk


def circle_sketch(comp, dia, z="0 mm"):
    sk = comp.sketches.add(plane_at(comp, z))
    c = sk.sketchCurves.sketchCircles.addByCenterRadius(sk.originPoint, ev(dia) / 2)
    sk.sketchDimensions.addDiameterDimension(c, P(ev(dia), 0)).parameter.expression = dia
    return sk


def ellipse_sketch(comp, wx, wy, z):
    """An ellipse wx wide (X) by wy (Y), centred; wx must be at least wy."""
    sk = comp.sketches.add(plane_at(comp, z))
    a, b = ev(wx) / 2, ev(wy) / 2
    e = sk.sketchCurves.sketchEllipses.add(P(0, 0), P(a, 0), P(0, b))
    gc, dims = sk.geometricConstraints, sk.sketchDimensions
    gc.addCoincident(e.centerSketchPoint, sk.originPoint)
    try:
        gc.addHorizontal(e.majorAxisLine)
    except Exception:
        pass
    dims.addEllipseMajorRadiusDimension(e, P(a / 2, b + 0.5)).parameter.expression = f"({wx}) / 2"
    dims.addEllipseMinorRadiusDimension(e, P(a + 0.5, b / 2)).parameter.expression = f"({wy}) / 2"
    return sk


def extrude(comp, sk, h, z="0 mm"):
    """Extrude a sketch's profile up h, starting z above its plane (no construction plane needed)."""
    inp = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), NEW)
    inp.setDistanceExtent(False, VI(h))
    if z not in ("0", "0 mm"):
        inp.startExtent = adsk.fusion.OffsetStartDefinition.create(VI(z))
    body = comp.features.extrudeFeatures.add(inp).bodies.item(0)
    step("extrude")
    return body


def loft(comp, sk1, sk2):
    inp = comp.features.loftFeatures.createInput(NEW)
    inp.loftSections.add(sk1.profiles.item(0))
    inp.loftSections.add(sk2.profiles.item(0))
    body = comp.features.loftFeatures.add(inp).bodies.item(0)
    step("loft")
    return body


def fillet(comp, edges, r, what):
    """Round edges; if Fusion can't (too small a part for the radius), carry on without."""
    if edges.count == 0:
        return
    try:
        inp = comp.features.filletFeatures.createInput()
        try:
            inp.edgeSetInputs.addConstantRadiusEdgeSet(edges, VI(r), True)
        except AttributeError:
            inp.addConstantRadiusEdgeSet(edges, VI(r), True)
        comp.features.filletFeatures.add(inp)
        step("fillet")
    except Cancelled:
        raise
    except Exception:
        warnings.append(f"{comp.name}: couldn't round {what}")


def round_vertical(comp, body, r):
    edges = adsk.core.ObjectCollection.create()
    for e in body.edges:
        g = e.geometry
        if isinstance(g, adsk.core.Line3D):
            s, t = g.startPoint, g.endPoint
            if abs(s.x - t.x) < 1e-6 and abs(s.y - t.y) < 1e-6:
                edges.add(e)
    fillet(comp, edges, r, "corners")


def round_along_x(comp, body, r, what, lowest=False):
    """Round the straight edges that run along X (only the lowest ones if lowest)."""
    lines = []
    for e in body.edges:
        g = e.geometry
        if isinstance(g, adsk.core.Line3D):
            s, t = g.startPoint, g.endPoint
            if abs(s.y - t.y) < 1e-6 and abs(s.z - t.z) < 1e-6:
                lines.append((s.z, e))
    if lowest and lines:
        zmin = min(z for z, _ in lines)
        lines = [(z, e) for z, e in lines if abs(z - zmin) < 1e-4]
    edges = adsk.core.ObjectCollection.create()
    for _, e in lines:
        edges.add(e)
    fillet(comp, edges, r, what)


def round_top(comp, body, r):
    """Round the edges round the body's highest flat face."""
    top = max(body.faces, key=lambda f: f.pointOnFace.z)
    edges = adsk.core.ObjectCollection.create()
    for e in top.edges:
        edges.add(e)
    fillet(comp, edges, r, "top edges")


def box(comp, w, d, h, z="0 mm", x=None, y=None, r=None):
    """A box w x d, centred on the Z axis (then moved by x, y), from z up h; r rounds its corners."""
    b = extrude(comp, rect_sketch(comp, w, d), h, z)
    if r:
        round_vertical(comp, b, r)
    if x or y:
        move(comp, b, x or "0 mm", y or "0 mm")
    return b


def cyl(comp, dia, h, z="0 mm", x=None, y=None):
    b = extrude(comp, circle_sketch(comp, dia), h, z)
    if x or y:
        move(comp, b, x or "0 mm", y or "0 mm")
    return b


def side_cyl(comp, dia, length, along):
    """A cylinder lying along X or Y, centred on the origin (extruded both ways from a side plane)."""
    plane = comp.yZConstructionPlane if along == "x" else comp.xZConstructionPlane
    sk = comp.sketches.add(plane)
    c = sk.sketchCurves.sketchCircles.addByCenterRadius(sk.originPoint, ev(dia) / 2)
    sk.sketchDimensions.addDiameterDimension(c, P(ev(dia), 0)).parameter.expression = dia
    inp = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), NEW)
    inp.setSymmetricExtent(VI(length), True)  # True: `length` is the whole length
    body = comp.features.extrudeFeatures.add(inp).bodies.item(0)
    step("side cylinder")
    return body


def move(comp, body, x="0 mm", y="0 mm", z="0 mm"):
    coll = adsk.core.ObjectCollection.create()
    coll.add(body)
    inp = comp.features.moveFeatures.createInput2(coll)
    inp.defineAsTranslateXYZ(VI(x), VI(y), VI(z), True)
    comp.features.moveFeatures.add(inp)
    step("move")


def tilt_x(comp, bodies, angle):
    """Rotate bodies about the X axis. A component's own axis was refused once ("Invalid entity"), so
    this tries a sketch line on the X axis first, then the axis. False if neither works."""
    coll = adsk.core.ObjectCollection.create()
    for b in bodies:
        coll.add(b)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    line = sk.sketchCurves.sketchLines.addByTwoPoints(sk.originPoint, P(1, 0))
    sk.geometricConstraints.addHorizontal(line)
    line.isConstruction = True
    for axis in (line, comp.xConstructionAxis):
        try:
            inp = comp.features.moveFeatures.createInput2(coll)
            inp.defineAsRotate(axis, VI(angle))
            comp.features.moveFeatures.add(inp)
            step("tilt")
            return True
        except Exception:
            pass
    warnings.append(f"{comp.name}: couldn't tilt the top tray, so it's flat")
    return False


def combine(comp, target, tools, op):
    coll = adsk.core.ObjectCollection.create()
    for t in tools:
        coll.add(t)
    inp = comp.features.combineFeatures.createInput(target, coll)
    inp.operation = op
    inp.isKeepToolBodies = False
    comp.features.combineFeatures.add(inp)
    step("combine")


def new_component(name, x_cm):
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(x_cm, 0, 0)
    occ = design.rootComponent.occurrences.addNewComponent(m)
    occ.component.name = name
    return occ.component


def sgn(s):
    return "" if s > 0 else "-"


# ---------------------------------------------------------------- the StickS3's tray parts
def stick_flat(comp, x0, floor):
    """A StickS3 lying flat, screen up, its tray floor at z = floor, centred at x = x0.
    Returns (joins, cuts): lips, corner posts with snap lips; the pocket, open ends, magnet pockets."""
    joins = [box(comp, "trayL", "trayW", f"{floor} + lip", "0 mm", x=x0, r="edgeR")]
    for sx in (1, -1):
        for sy in (1, -1):
            px = f"{x0} + ({sx}) * (stickL / 2 + fit - postL / 2)"
            joins.append(box(comp, "postL", "wall", "stickH + fit + snapH", floor,
                             x=px, y=f"({sy}) * (stickW / 2 + fit + wall / 2)"))
            joins.append(box(comp, "postL", "2 * snap + 0.01 mm", "snapH", f"{floor} + stickH + fit",
                             x=px, y=f"({sy}) * (stickW / 2 + fit)"))
    cuts = [
        box(comp, "stickL + 2 * fit", "stickW + 2 * fit", "stickH + fit", floor, x=x0),
        box(comp, "trayL + 2 mm", "stickW + 2 * fit - 6 mm", "stickH + 10 mm", floor, x=x0),
    ]
    for s in (1, -1):
        cuts.append(cyl(comp, "magD", "magT + 1 mm", f"{floor} - magT", x=f"{x0} + ({s}) * magPitch / 2"))
    return joins, cuts


def stick_back(comp, z0):
    """A StickS3 on a grip's back face (y = -gripBack), screen facing back (-Y), its lower end at z0.
    Returns (joins, cuts) as stick_flat."""
    zc = f"{z0} + trayL / 2"
    out = "-(gripBack + (stickH + fit + snapH) / 2)"
    joins = [box(comp, "trayW", "gripBack", "trayL", z0, y="-gripBack / 2", r="edgeR"),
             box(comp, "trayW", "lip + 1 mm", "trayL", z0, y="-(gripBack + lip / 2 - 0.5 mm)", r="edgeR")]
    for sx in (1, -1):
        for sz in (1, -1):
            pz = f"{zc} + ({sz}) * (stickL / 2 + fit - postL / 2) - postL / 2"
            joins.append(box(comp, "wall", "stickH + fit + snapH", "postL", pz,
                             x=f"({sx}) * (stickW / 2 + fit + wall / 2)", y=out))
            joins.append(box(comp, "2 * snap + 0.01 mm", "snapH", "postL", pz,
                             x=f"({sx}) * (stickW / 2 + fit)", y="-(gripBack + stickH + fit + snapH / 2)"))
    deep = "-(gripBack + (stickH + 10 mm) / 2)"
    cuts = [
        box(comp, "stickW + 2 * fit", "stickH + fit", "stickL + 2 * fit", f"{z0} + wall", y="-(gripBack + (stickH + fit) / 2)"),
        box(comp, "stickW + 2 * fit - 6 mm", "stickH + 10 mm", "trayL + 2 mm", f"{z0} - 1 mm", y=deep),
    ]
    for s in (1, -1):
        m = side_cyl(comp, "magD", "2 * magT", "y")
        move(comp, m, "0 mm", "-gripBack", f"{zc} + ({s}) * magPitch / 2")
        cuts.append(m)
    return joins, cuts


# ---------------------------------------------------------------- holders
def plate(comp, slotW, slotT, side, radius, dip, floor):
    """StickS3 on a strap: a rounded plate curved underneath, the tray, a strap slot each side."""
    plateW = f"trayW + 2 * {side}"
    body = box(comp, "trayL", plateW, floor, r="edgeR")
    round_top(comp, body, "1 mm")
    joins, cuts = stick_flat(comp, "0 mm", floor)
    combine(comp, body, joins, JOIN)
    cuts += [
        box(comp, slotW, slotT, f"{floor} + 2 mm", "-1 mm", y=f"trayW / 2 + {side} / 2", r=f"{slotT} / 2 - 0.01 mm"),
        box(comp, slotW, slotT, f"{floor} + 2 mm", "-1 mm", y=f"-(trayW / 2 + {side} / 2)", r=f"{slotT} / 2 - 0.01 mm"),
    ]
    under = side_cyl(comp, f"2 * {radius}", "trayL + 2 mm", "x")  # the curve to the arm or head
    move(comp, under, "0 mm", "0 mm", f"{dip} - {radius}")
    cuts.append(under)
    combine(comp, body, cuts, CUT)


def handle(comp, height):
    """An oval handle with a flared base."""
    body = loft(comp, ellipse_sketch(comp, "gripD + 2 * flare", "gripDy + 2 * flare", "0 mm"),
                ellipse_sketch(comp, "gripD", "gripDy", "flareH"))
    combine(comp, body, [extrude(comp, ellipse_sketch(comp, "gripD", "gripDy", "flareH"), f"{height} - flareH")], JOIN)
    return body


def grip(comp, along="x"):
    """along "x": the unit on top, across the handle, tilted to the thumb; its cable down a side groove.
    along "y" (in line): the unit on the back face above the StickS3, facing the same way as the screen;
    their open ends face each other for a short cable."""
    unitZ = "gripStickZ + trayL + unitGap"
    height = "gripH" if along == "x" else f"{unitZ} + topL"
    body = handle(comp, height)
    joins, cuts = stick_back(comp, "gripStickZ")
    if along == "x":
        # neck: oval to the tray's footprint
        neck = loft(comp, ellipse_sketch(comp, "gripD", "gripDy", "gripH - neckH"), rect_sketch(comp, "topL", "topW", "gripH"))
        # top tray built at the origin, tilted, then lifted so its low edge sits on the neck;
        # a block fills the wedge under its high edge, and the pocket is cut after
        tray = box(comp, "topL", "topW", "trayBase + unitLip", r="edgeR")
        pocket = box(comp, "unitL + 2 * fit", "unitW + 2 * fit", "unitLip + 1 mm", "trayBase")
        notch = box(comp, "2 * wall + 2 mm", "unitW + 2 * fit - 6 mm", "unitLip + 1 mm", "trayBase", x="topL / 2")
        lift = "gripH"
        if tilt_x(comp, [tray, pocket, notch], "gripTilt"):
            lift = "gripH + topW / 2 * sin(gripTilt)"
        for b in (tray, pocket, notch):
            move(comp, b, "0 mm", "0 mm", lift)
        wedge = box(comp, "topL", "topW", "topW * sin(gripTilt) + 1 mm", "gripH - 1 mm", r="edgeR")
        joins += [neck, tray, wedge]
        cuts += [pocket, notch, box(comp, "groveD * 2", "groveW", "gripH", "gripH / 3", x="gripD / 2")]
    else:
        joins += [box(comp, "topW", "gripBack", "topL", unitZ, y="-gripBack / 2", r="edgeR"),
                  box(comp, "topW", "unitLip + 1 mm", "topL", unitZ, y="-(gripBack + unitLip / 2 - 0.5 mm)", r="edgeR")]
        uout = "-(gripBack + unitLip / 2 + 0.5 mm)"
        cuts += [box(comp, "unitW + 2 * fit", "unitLip + 1 mm", "unitL + 2 * fit", f"{unitZ} + wall", y=uout),
                 box(comp, "unitW + 2 * fit - 6 mm", "unitLip + 1 mm", "2 * wall + 2 mm", f"{unitZ} - 1 mm", y=uout)]
    combine(comp, body, joins, JOIN)
    # finger grooves on the front, a wrist-strap slot through the base, the mount insert underneath
    for i in range(3):
        f = side_cyl(comp, "2 * fingerR", "gripD + 4 mm", "x")
        move(comp, f, "0 mm", "gripDy / 2 + fingerR - 2 mm", f"fingerZ + {i} * fingerPitch")
        cuts.append(f)
    cuts.append(box(comp, "lanyardW", "gripDy + 2 * flare + 2 mm", "lanyardT", "mountDepth + 3 mm", r="lanyardT / 2 - 0.01 mm"))
    cuts.append(cyl(comp, "mountD", "mountDepth + 1 mm", "-1 mm"))
    combine(comp, body, cuts, CUT)


def remote(comp):
    """Held in the hand like a remote: the StickS3 and a unit (the Key under the thumb) end to end on
    one plate, their facing ends open for the cable; a mount insert underneath."""
    body = box(comp, "remL", "topW", "remT", r="edgeR")
    round_top(comp, body, "1 mm")
    xs, xu = "-(remL / 2) + trayL / 2", "remL / 2 - topL / 2"
    joins, cuts = stick_flat(comp, xs, "remT")
    joins.append(box(comp, "topL", "topW", "remT + unitLip", x=xu, r="edgeR"))
    combine(comp, body, joins, JOIN)
    cuts += [
        box(comp, "unitL + 2 * fit", "unitW + 2 * fit", "unitLip + 1 mm", "remT", x=xu),
        box(comp, "2 * wall + 2 mm", "unitW + 2 * fit - 6 mm", "unitLip + 1 mm", "remT", x="remL / 2 - topL"),
        cyl(comp, "mountD", "mountDepth + 1 mm", "-1 mm", x=xu),
    ]
    combine(comp, body, cuts, CUT)


def key_base(comp):
    body = box(comp, "keyBaseL", "keyBaseW", "keyBaseT", r="6 mm")
    round_top(comp, body, "1.5 mm")
    combine(comp, body, [box(comp, "topL", "topW", "keyBaseT + unitLip", r="edgeR")], JOIN)
    cuts = [
        box(comp, "unitL + 2 * fit", "unitW + 2 * fit", "unitLip + 1 mm", "keyBaseT"),
        box(comp, "2 * wall + 2 mm", "unitW + 2 * fit - 6 mm", "unitLip + 1 mm", "keyBaseT", x="topL / 2"),
        box(comp, "(keyBaseL - topL) / 2 + 2 mm", "6 mm", "3 mm", "keyBaseT - 2 mm", x="(keyBaseL + topL) / 4"),
        cyl(comp, "mountD", "mountDepth + 1 mm", "-1 mm"),
    ]
    for s in (1, -1):  # strap slots, to fix it to a chair arm or a table
        cuts.append(box(comp, "strapW", "strapT", "keyBaseT + 2 mm", "-1 mm", y=f"({s}) * (keyBaseW / 2 - 6 mm)", r="strapT / 2 - 0.01 mm"))
    for sx in (1, -1):
        for sy in (1, -1):
            cuts.append(cyl(comp, "footD", "2 mm", "-1 mm", x=f"({sx}) * (keyBaseL / 2 - 18 mm)", y=f"({sy}) * (keyBaseW / 2 - 9 mm)"))
    combine(comp, body, cuts, CUT)


def big_cap(comp):
    body = cyl(comp, "capD", "capTop")
    combine(comp, body, [cyl(comp, "5.6 mm", "capRiser + 4 mm", "capTop")], JOIN)
    combine(comp, body, [
        box(comp, "4.2 mm", "1.35 mm", "5 mm", "capTop + capRiser"),
        box(comp, "1.35 mm", "4.2 mm", "5 mm", "capTop + capRiser"),
    ], CUT)


def buff_clip(comp):
    """The StickS3 tray with a clip under it, like a pen clip: the closed edge (spine) along one long
    side, the tongue under the plate, open along the other side. Slide it down over the Buff's top edge
    so the StickS3 lies along the band, screen out."""
    body = box(comp, "trayL", "trayW", "buffFloor", r="edgeR")
    joins, cuts = stick_flat(comp, "0 mm", "buffFloor")
    low = "-(clipGap + clipT)"
    joins += [
        box(comp, "clipL", "clipSpine", "clipGap + clipT + 0.5 mm", low, y="trayW / 2 - clipSpine / 2"),
        box(comp, "clipL", "trayW", "clipT", low, r="edgeR"),
    ]
    ridge = side_cyl(comp, "2 * clipBump", "clipL", "x")
    move(comp, ridge, "0 mm", "-(trayW / 2 - clipBump - 2 mm)", "-clipGap")
    joins.append(ridge)
    combine(comp, body, joins, JOIN)
    combine(comp, body, cuts, CUT)


def band_saddle(comp):
    """The StickS3 tray on a saddle for a rolled band. Under the plate, a channel the shape of the roll
    (a rounded slot bandH x bandT, running along the band), closed behind by a separate thin back plate
    that slides in from one end along grooves in the side walls, so the saddle clamps round the roll
    without threading it. The StickS3 lies along the band, screen out; the back plate is against the head.
    The fabric pushes the back plate onto the groove lips, and that friction keeps it in."""
    body = box(comp, "trayL", "trayW", "saddleFloor", r="edgeR")
    joins, cuts = stick_flat(comp, "0 mm", "saddleFloor")
    bottom = "-(bandT + backT + fit + backLip)"
    joins.append(box(comp, "trayL", "bandH + 2 * (backSlot + saddleWall)", "bandT + backT + fit + backLip + 0.5 mm",
                     bottom, r="edgeR"))
    combine(comp, body, joins, JOIN)
    channel = box(comp, "trayL + 2 mm", "bandH", "bandT", "-bandT")
    round_along_x(comp, channel, "bandT / 2 - 0.2 mm", "the channel (it's square instead)")
    cuts += [
        channel,
        box(comp, "trayL + 2 mm", "bandH + 2 * backSlot", "backT + fit", "-(bandT + backT + fit)"),  # the grooves
        box(comp, "trayL + 2 mm", "bandH", "backLip + 1 mm", f"{bottom} - 1 mm"),  # open between the lips
    ]
    combine(comp, body, cuts, CUT)
    round_along_x(comp, body, "0.8 mm", "the lips", lowest=True)
    # the back plate, printed flat beside the saddle
    back = box(comp, "trayL - 0.5 mm", "bandH + 2 * backSlot - 2 * fit", "backT", r="1 mm",
               y="-(trayW / 2 + bandH / 2 + backSlot + 8 mm)")
    back.name = "Back plate (slides in)"
    body.name = "Saddle"


def run(context):
    global design, progress, log, part, started, count
    warnings.clear()
    try:
        steps = [
            ("Strap plate", lambda c: plate(c, "strapW", "strapT", "strapSide", "armR", "armDip", "strapFloor")),
            ("Head plate", lambda c: plate(c, "headW", "headT", "headSide", "headR", "headDip", "headFloor")),
            ("Grip", grip),
            ("Grip, unit in line", lambda c: grip(c, "y")),
            ("Remote", remote),
            ("Key base", key_base),
            ("Big cap", big_cap),
            ("Buff clip", buff_clip),
            ("Band saddle", band_saddle),
        ]
        menu = "\n".join(f"{i + 1}  {n}" for i, (n, _) in enumerate(steps))
        r = ui.inputBox("Which holders? all, or numbers such as 1 3 5\n\n" + menu, "XPlus holders", "all")
        text, cancelled = (r[0], r[1]) if isinstance(r, (list, tuple)) else (r, False)
        if cancelled:
            return
        text = (text or "").strip().lower()
        if text and text != "all":
            pick = {int(t) for t in text.replace(",", " ").split() if t.isdigit()}
            chosen = [(i, st) for i, st in enumerate(steps) if i + 1 in pick]
        else:
            chosen = list(enumerate(steps))
        if not chosen:
            ui.messageBox("No holders picked.")
            return

        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        doc.name = "XPlus holders"
        for p in PARAMS:
            name, expr, comment = p[:3]
            unit = p[3] if len(p) > 3 else "mm"
            design.userParameters.add(name, VI(expr), unit, comment)

        try:
            log = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "build.log"), "w")
        except Exception:
            log = None
        progress = ui.createProgressDialog()
        progress.isCancelButtonShown = True
        progress.show("XPlus holders", "Starting", 0, 100, 0)
        adsk.doEvents()
        started = time.time()
        failed, made, stopped = [], [], False
        timeline = design.timeline
        for i, (name, make) in chosen:
            part, count = name, 0
            first = timeline.count
            try:
                make(new_component(name, i * 11.0))  # 110 mm apart
                made.append(f"{name} ({count} steps)")
            except Cancelled:
                stopped = True
            except Exception:
                failed.append(f"{name}:\n{traceback.format_exc()}")
            try:  # one timeline group per holder keeps the timeline readable
                if timeline.count - 1 > first:
                    timeline.timelineGroups.add(first, timeline.count - 1).name = name
            except Exception:
                pass
            if stopped:
                break
        took = time.time() - started
        for comp in design.allComponents:  # hide the sketches (the loft ones stay showing otherwise)
            for sk in comp.sketches:
                try:
                    sk.isVisible = False
                except Exception:
                    pass
        progress.hide()
        if log:
            log.write(f"done in {took:.0f} s\n")
            log.close()
        app.activeViewport.fit()
        msg = f"Made in {took:.0f} s: " + (", ".join(made) or "nothing") + "."
        if stopped:
            msg += f"\n\nCancelled during {part}; the timeline keeps what was made."
        msg += "\n\nModify > Change Parameters to adjust; right-click a body > Save As Mesh for an STL."
        if warnings:
            msg += "\n\nNotes:\n" + "\n".join(warnings)
        if failed:
            msg += "\n\nThese failed (the others are fine):\n" + "\n".join(failed)
        ui.messageBox(msg)
    except Exception:
        if progress:
            progress.hide()
        ui.messageBox("XPlus holders failed:\n" + traceback.format_exc())
    finally:
        if log and not log.closed:
            log.close()
