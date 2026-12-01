"""Tessellate the five supplied workstation STEP models into metre-based USD layers."""

import argparse
from collections import Counter
import hashlib
from importlib.metadata import version
import json
from pathlib import Path

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pnt
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from pxr import UsdGeom

from build_station import new_stage


FILES = {
    "CameraBracket": "D435腕部相机支架v4.1.STEP",
    "RackDock": "固定基座v2.3.STEP",
    "Finger": "夹爪手指v4.0.STEP",
    "MarkerHolder": "放置位v1.0.STEP",
    "TubeBox": "试管盒.STEP",
}
DEFLECTION_MM = .035
ANGULAR_DEFLECTION_RAD = .14


def explore(shape, kind):
    cursor = TopExp_Explorer(shape, kind)
    while cursor.More():
        yield cursor.Current()
        cursor.Next()


def cad_bounds(shape):
    bounds = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, bounds, False, False)
    result = bounds.Get()
    return [list(result[:3]), list(result[3:])]


def read_step(path):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(f"Could not transfer {path.name}")
    shape = reader.OneShape()
    if len(list(explore(shape, TopAbs_SOLID))) != 1 or not BRepCheck_Analyzer(shape).IsValid():
        raise ValueError(f"Expected one valid solid in {path.name}")
    return shape


def split_box(shape):
    """Separate the lid and hollow body of the supplied closed box at the CAD seam."""
    extent = BRepPrimAPI_MakeBox(gp_Pnt(-75., 0., -75.), gp_Pnt(75., 54., 75.)).Shape()
    cut = BRepAlgoAPI_Common(shape, extent)
    parts = list(explore(cut.Shape(), TopAbs_SOLID)) if cut.IsDone() else []
    if len(parts) != 2:
        raise ValueError("Expected the bin and the lid skirt below the CAD seam")
    body = max(parts, key=lambda solid: cad_bounds(solid)[1][1])
    # Recover the complete lid, including its skirt, from the original solid.
    cut = BRepAlgoAPI_Cut(shape, body)
    lid = cut.Shape()
    if not cut.IsDone() or len(list(explore(lid, TopAbs_SOLID))) != 1:
        raise ValueError("Could not separate the complete lid from the box body")
    if not all(BRepCheck_Analyzer(part).IsValid() for part in (body, lid)):
        raise ValueError("Separating the lid produced an invalid CAD solid")
    return {"Body": body, "Lid": lid}


def tessellate(shape):
    mesher = BRepMesh_IncrementalMesh(shape, DEFLECTION_MM, False, ANGULAR_DEFLECTION_RAD, True)
    if not mesher.IsDone():
        raise RuntimeError("Open CASCADE could not tessellate the STEP surfaces")
    vertices, triangles, welded = [], [], {}
    for raw_face in explore(shape, TopAbs_FACE):
        face = TopoDS.Face_s(raw_face)
        location = TopLoc_Location()
        surface = BRep_Tool.Triangulation_s(face, location)
        if surface is None:
            raise RuntimeError("A STEP face produced no triangles")
        transform = location.Transformation()
        indices = []
        for i in range(1, surface.NbNodes() + 1):
            point = surface.Node(i).Transformed(transform)
            key = tuple(round(value, 6) for value in (point.X(), point.Y(), point.Z()))
            if key not in welded:
                welded[key] = len(vertices)
                vertices.append(tuple(value / 1000. for value in key))
            indices.append(welded[key])
        reversed_face = face.Orientation() == TopAbs_REVERSED
        for i in range(1, surface.NbTriangles() + 1):
            a, b, c = (indices[index-1] for index in surface.Triangle(i).Get())
            if len({a, b, c}) == 3:
                triangles.append((a, c, b) if reversed_face else (a, b, c))
    if not triangles:
        raise ValueError("Empty CAD mesh")
    return vertices, triangles


def convert(source, folder):
    manifest = {"CAD_reader": f"cadquery-ocp-novtk {version('cadquery-ocp-novtk')}",
                "tessellation_linear_deflection_mm": DEFLECTION_MM,
                "tessellation_angular_deflection_rad": ANGULAR_DEFLECTION_RAD, "parts": {}}
    folder.mkdir(parents=True, exist_ok=False)
    for name, filename in FILES.items():
        path = source / filename
        shape = read_step(path)
        layer = folder / f"{name}.usdc"
        stage = new_stage(layer, f"/{name}")
        stage.GetDefaultPrim().SetCustomDataByKey("sourceStep", filename)
        parts = split_box(shape) if name == "TubeBox" else {"Surface": shape}
        record = {"source": str(path), "source_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                  "source_bounds_mm": cad_bounds(shape), "meshes": {}}
        for key, part in parts.items():
            vertices, triangles = tessellate(part)
            surface = UsdGeom.Mesh.Define(stage, f"/{name}/{key}")
            surface.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            surface.CreatePointsAttr(vertices)
            surface.CreateFaceVertexCountsAttr([3] * len(triangles))
            surface.CreateFaceVertexIndicesAttr([i for triangle in triangles for i in triangle])
            surface.CreateExtentAttr([tuple(map(min, zip(*vertices))), tuple(map(max, zip(*vertices)))])
            edges = Counter(tuple(sorted((a, b))) for i, j, k in triangles for a, b in ((i, j), (j, k), (k, i)))
            record["meshes"][key] = {"bounds_mm": cad_bounds(part), "vertices": len(vertices),
                                      "triangles": len(triangles), "nonmanifold_edges": sum(n != 2 for n in edges.values())}
        stage.Save()
        record["layer_sha256"] = hashlib.sha256(layer.read_bytes()).hexdigest()
        manifest["parts"][name] = record
        print(name, record["source_bounds_mm"], record["meshes"], flush=True)
    (folder / "step_provenance.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    convert(args.step_dir.resolve(strict=True), args.output.resolve())


if __name__ == "__main__":
    main()
