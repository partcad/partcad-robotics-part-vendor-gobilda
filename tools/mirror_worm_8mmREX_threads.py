#!/usr/bin/env python3
#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""Correct goBILDA's model of the 2313 Series worm where it is not the real part.

    python tools/mirror_worm_8mmREX_threads.py <goBILDA's model>.step motion/worm_8mmREX.step

goBILDA's model of the 2313 Series Stainless Steel, MOD 1.25 Worm (8mm REX Bore,
33mm Length) -- '2313-4008-0033 assembly.STEP' on the product page, SolidWorks
2016, 2021 -- is the worm and its four M5 x 0.8 set screws, one solid each. Two
things in it are not what is sold, and this corrects both:

* The threads of the two tapped holes at the 'side1' end of the hub (+Y) are
  left-handed: that end of the hub is the other one mirrored, and a mirror turns
  a thread's hand. The holes at the 'side0' end are right-handed, as are the set
  screws. For each of the two holes, the worm's material inside a cylinder
  around it is cut out, mirrored across the plane through the hole's axis and
  the worm's axis, and fused back. Everything in that cylinder but the thread --
  the hole's wall and countersink, the bore's flats and corners -- is symmetric
  about that plane, so the thread is all that changes: its hand. The cylinder is
  5.1mm across, around a thread whose root is 5mm, and runs from 2.8mm out from
  the worm's axis, inside the bore, where the thread runs out against the bore's
  corners, to 7.1mm, inside the countersink: past both ends of the thread, and
  short of the hub's outside, which it would only split.

* Each set screw's thread is drawn at the very size of the thread it goes into,
  flank on flank: what would be a fit with no clearance at all, and what a CAD
  kernel cannot tell from an overlap. A real one is made to 6g, the tolerance
  class of a set screw's thread, which puts its diameters at least 0.024mm under
  the nominal ones that the tapped hole's (6H) start at. Each screw's thread is
  scaled across its axis, and not along it, by as much as takes its pitch
  diameter from the nominal 4.480mm to 4.456mm, the most 6g allows: its pitch is
  goBILDA's, and it clears the hole's thread by about 0.005mm a flank. The rest
  of the screw -- the hex socket the key goes into, and the tip -- is not
  touched.

The axes are the model's own, to the nanometre: a plane that is off by a few
tenths of a micrometre leaves the mirrored wall a sliver away from the wall
around it. Every solid is written in the order it is read. Run with the OCP of a
PartCAD sandbox; nothing else is needed.
"""

import math
import sys

from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform, BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Ax2, gp_Dir, gp_GTrsf, gp_Mat, gp_Pnt, gp_Trsf, gp_XYZ
from OCP.GProp import GProp_GProps
from OCP.Interface import Interface_Static
from OCP.ShapeCustom import ShapeCustom
from OCP.ShapeFix import ShapeFix_Shape
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListOfShape, TopTools_MapOfShape

# The worm's axis (along Y) and where the two holes at its 'side1' end cross it,
# as the model's cylinders have them.
AXIS_X, AXIS_Z = -5.256845472, 33.934024995
HOLES_Y = 11.531730399
# Each hole's axis, outwards from the worm's: '1' along +X, '2' 120 degrees round
# from it about +Y.
HOLES = {"side1-1": (1.0, 0.0, 0.0), "side1-2": (-0.5, 0.0, -math.sqrt(3) / 2)}
# The cylinder each thread is mirrored in, in mm: its radius, and where it starts
# and ends out from the worm's axis.
RADIUS, START, END = 2.55, 2.8, 7.1
# A set screw's thread: its nominal major diameter, which is the radius of the
# cylinder its axis is found by, and the scale across that axis that takes its
# pitch diameter, 4.480mm for an M5 x 0.8, down by 6g's 0.024mm.
SCREW_RADIUS = 2.5
SCREW_SCALE = (4.480 - 0.024) / 4.480
# The radius of the cylinder the thread is split from the rest of the screw at:
# outside its 2.5mm hex socket (1.443mm to a corner) and inside the root of its
# thread (2.01mm).
SCREW_CORE = 1.75


def volume(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props, 1e-7)
    return props.Mass()


def solids_of(shape):
    found = []
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    while explorer.More():
        found.append(TopoDS.Solid_s(explorer.Current()))
        explorer.Next()
    return found


def of_the_bore(face):
    """Whether the face is one of the REX bore's: a flat 3.5mm from the worm's axis, or a corner 4mm round it."""
    surface = BRepAdaptor_Surface(face)
    if surface.GetType() == GeomAbs_Plane:
        plane = surface.Plane()
        n, o = plane.Axis().Direction(), plane.Location()
        return abs(n.Y()) < 1e-9 and abs(abs((o.X() - AXIS_X) * n.X() + (o.Z() - AXIS_Z) * n.Z()) - 3.5) < 1e-6
    if surface.GetType() == GeomAbs_Cylinder:
        cylinder = surface.Cylinder()
        d, o = cylinder.Axis().Direction(), cylinder.Location()
        return (
            abs(abs(d.Y()) - 1) < 1e-9
            and math.hypot(o.X() - AXIS_X, o.Z() - AXIS_Z) < 1e-6
            and abs(cylinder.Radius() - 4.0) < 1e-6
        )
    return False


def mirror_threads(worm):
    """The worm with the threads of its two 'side1' holes mirrored into right-handed ones."""
    builder = BRep_Builder()
    cylinders = TopoDS_Compound()
    builder.MakeCompound(cylinders)
    mirrored = TopTools_ListOfShape()
    for name, (dx, dy, dz) in HOLES.items():
        start = gp_Pnt(AXIS_X + START * dx, HOLES_Y + START * dy, AXIS_Z + START * dz)
        cylinder = BRepPrimAPI_MakeCylinder(gp_Ax2(start, gp_Dir(dx, dy, dz)), RADIUS, END - START).Shape()
        builder.Add(cylinders, cylinder)
        region = BRepAlgoAPI_Common(worm, cylinder)
        if not region.IsDone():
            raise SystemExit("%s: the thread could not be taken out" % name)
        # The plane through the hole's axis and the worm's: its normal is the
        # hole's axis crossed with the worm's (+Y).
        mirror = gp_Trsf()
        mirror.SetMirror(gp_Ax2(gp_Pnt(AXIS_X, HOLES_Y, AXIS_Z), gp_Dir(-dz, 0.0, dx)))
        mirrored.Append(BRepBuilderAPI_Transform(region.Shape(), mirror, True).Shape())
        print("%s: %.4f mm^3 of thread mirrored" % (name, volume(region.Shape())))

    cut = BRepAlgoAPI_Cut(worm, cylinders)
    if not cut.IsDone():
        raise SystemExit("The threads could not be cut out")
    arguments = TopTools_ListOfShape()
    arguments.Append(cut.Shape())
    fuse = BRepAlgoAPI_Fuse()
    fuse.SetArguments(arguments)
    fuse.SetTools(mirrored)
    fuse.Build()
    if not fuse.IsDone():
        raise SystemExit("The mirrored threads could not be put back")
    # The REX shaft is drawn the very size of the bore, against its flats and
    # corners, and two solids drawn against each other share nothing only where a
    # kernel takes the two faces for one surface. goBILDA's model draws half of
    # the worm mirrored -- every surface of it in a left-handed frame -- and the
    # bore's faces as this leaves them, some mirrored and some not, split where
    # the cylinders cut them, made the shaft and the worm come out sharing
    # 0.077 mm^3 along the whole bore, where with goBILDA's model they share
    # nothing. So every surface is put in a right-handed frame, mended where that
    # leaves a face wrong, and the bore's faces are made one again where both
    # faces of an edge are the bore's. Every other edge is kept as goBILDA's
    # model has it: merged everywhere, some of the worm's own faces came out
    # wrong.
    direct = ShapeFix_Shape(ShapeCustom.DirectFaces_s(fuse.Shape()))
    direct.Perform()
    fused = direct.Shape()
    unify = ShapeUpgrade_UnifySameDomain(fused, True, True, False)
    keep = TopTools_MapOfShape()
    faces_of = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(fused, TopAbs_EDGE, TopAbs_FACE, faces_of)
    for index in range(1, faces_of.Extent() + 1):
        faces = list(faces_of.FindFromIndex(index))
        if not (len(faces) == 2 and all(of_the_bore(TopoDS.Face_s(face)) for face in faces)):
            keep.Add(faces_of.FindKey(index))
    unify.KeepShapes(keep)
    unify.Build()
    result = solids_of(unify.Shape())
    if len(result) != 1 or not BRepCheck_Analyzer(result[0]).IsValid():
        raise SystemExit("The corrected worm is not one valid solid")
    print("The worm: %.4f mm^3, was %.4f" % (volume(result[0]), volume(worm)))
    return result[0]


def to_6g(screw):
    """The set screw with its thread at the pitch diameter 6g allows at most, and the rest as it is.

    The thread is what is scaled, across the screw's axis and not along it: the
    screw is split by a cylinder around its axis, outside the hex socket and
    inside the root of the thread, and only what is outside it is scaled. The
    socket, and the tip that bears on the shaft, are goBILDA's. Where the tip's
    chamfer crosses the cylinder it is left 0.009mm proud of the scaled chamfer
    beyond it, which is where the two meet.
    """
    axis = None
    explorer = TopExp_Explorer(screw, TopAbs_FACE)
    while explorer.More() and axis is None:
        surface = BRepAdaptor_Surface(TopoDS.Face_s(explorer.Current()))
        explorer.Next()
        if surface.GetType() == GeomAbs_Cylinder and abs(surface.Cylinder().Radius() - SCREW_RADIUS) < 1e-6:
            axis = surface.Cylinder().Axis()
    if axis is None:
        raise SystemExit("A set screw with no %.1fmm cylinder to find its axis by" % (2 * SCREW_RADIUS))
    o, d = axis.Location(), axis.Direction()
    p = (o.X(), o.Y(), o.Z())
    n = (d.X(), d.Y(), d.Z())
    start = gp_Pnt(*(p[i] - 20 * n[i] for i in range(3)))
    split = BRepPrimAPI_MakeCylinder(gp_Ax2(start, d), SCREW_CORE, 40).Shape()
    core = BRepAlgoAPI_Common(screw, split)
    thread = BRepAlgoAPI_Cut(screw, split)
    if not (core.IsDone() and thread.IsDone()):
        raise SystemExit("A set screw could not be split at its thread")
    # Scale by SCREW_SCALE across the axis and by 1 along it, about a point on the
    # axis: M = k I + (1 - k) n n'.
    k = SCREW_SCALE
    m = [[k * (i == j) + (1 - k) * n[i] * n[j] for j in range(3)] for i in range(3)]
    shift = [p[i] - sum(m[i][j] * p[j] for j in range(3)) for i in range(3)]
    affinity = gp_GTrsf()
    affinity.SetVectorialPart(gp_Mat(*m[0], *m[1], *m[2]))
    affinity.SetTranslationPart(gp_XYZ(*shift))
    scaled = BRepBuilderAPI_GTransform(thread.Shape(), affinity, True).Shape()
    arguments = TopTools_ListOfShape()
    arguments.Append(core.Shape())
    tools = TopTools_ListOfShape()
    tools.Append(scaled)
    fuse = BRepAlgoAPI_Fuse()
    fuse.SetArguments(arguments)
    fuse.SetTools(tools)
    fuse.Build()
    result = solids_of(fuse.Shape()) if fuse.IsDone() else []
    if len(result) != 1 or not BRepCheck_Analyzer(result[0]).IsValid():
        raise SystemExit("A set screw at 6g is not one valid solid")
    return result[0]


def main(source, target):
    reader = STEPControl_Reader()
    if reader.ReadFile(source) != 1:
        raise SystemExit("Cannot read %s" % source)
    reader.TransferRoots()
    solids = solids_of(reader.OneShape())
    worm_index = max(range(len(solids)), key=lambda i: volume(solids[i]))
    corrected = []
    for index, solid in enumerate(solids):
        if index == worm_index:
            corrected.append(mirror_threads(solid))
        else:
            screw = to_6g(solid)
            print("A set screw: %.4f mm^3 at 6g, was %.4f" % (volume(screw), volume(solid)))
            corrected.append(screw)

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for solid in corrected:
        builder.Add(compound, solid)
    # Without the 2D parameter curve of every edge, which a reader works out
    # again: with them the file is more than twice the size.
    Interface_Static.SetIVal_s("write.surfacecurve.mode", 0)
    writer = STEPControl_Writer()
    writer.Transfer(compound, STEPControl_AsIs)
    writer.Write(target)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(sys.argv[1], sys.argv[2])
