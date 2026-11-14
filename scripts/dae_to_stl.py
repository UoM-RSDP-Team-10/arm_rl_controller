"""Convert COLLADA (.dae) meshes to metre-scale STL.

The Isaac Sim URDF importer (urdf-usd-converter) silently drops or truncates DAE files that use
legacy ``<polygons>`` primitives or nested ``<instance_node>`` references, as several of the
Elephant Robotics myCobot meshes do. This flattens the whole visual scene (node matrices and
``<unit>`` scale applied) into a single STL that the importer handles reliably.

Usage::

    uv run python scripts/dae_to_stl.py path/to/mesh.dae [more.dae ...]   # writes mesh.stl next to it
"""

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


def dae_to_mesh(path: Path) -> trimesh.Trimesh:
    root = ET.parse(path).getroot()
    unit = root.find("c:asset/c:unit", NS)
    scale = float(unit.get("meter")) if unit is not None else 1.0
    by_id = {e.get("id"): e for e in root.iter() if e.get("id")}

    def geometry_triangles(geom_id: str) -> list[np.ndarray]:
        mesh = by_id[geom_id].find("c:mesh", NS)
        pos_input = mesh.find("c:vertices/c:input[@semantic='POSITION']", NS)
        positions = by_id[pos_input.get("source").lstrip("#")].find("c:float_array", NS)
        vpos = np.array(positions.text.split(), float).reshape(-1, 3)
        out = []
        for prim in mesh:
            tag = prim.tag.split("}")[1]
            if tag not in ("polygons", "polylist", "triangles"):
                continue
            inputs = prim.findall("c:input", NS)
            stride = max(int(i.get("offset")) for i in inputs) + 1
            voff = int(next(i for i in inputs if i.get("semantic") == "VERTEX").get("offset"))
            if tag == "polygons":  # one <p> per polygon
                polys = [
                    np.array(p.text.split(), int).reshape(-1, stride)[:, voff]
                    for p in prim.findall("c:p", NS)
                    if p.text
                ]
            else:
                idx = np.array(prim.find("c:p", NS).text.split(), int).reshape(-1, stride)[:, voff]
                if tag == "triangles":
                    counts = [3] * (len(idx) // 3)
                else:
                    counts = list(map(int, prim.find("c:vcount", NS).text.split()))
                polys, k = [], 0
                for n in counts:
                    polys.append(idx[k : k + n])
                    k += n
            for poly in polys:  # fan triangulation
                for i in range(1, len(poly) - 1):
                    out.append(vpos[[poly[0], poly[i], poly[i + 1]]])
        return out

    triangles: list[np.ndarray] = []

    def walk(node: ET.Element, transform: np.ndarray) -> None:
        matrix = node.find("c:matrix", NS)
        if matrix is not None:
            transform = transform @ np.array(matrix.text.split(), float).reshape(4, 4)
        for inst in node.findall("c:instance_geometry", NS):
            for tri in geometry_triangles(inst.get("url").lstrip("#")):
                triangles.append((np.c_[tri, np.ones(3)] @ transform.T)[:, :3])
        for inst in node.findall("c:instance_node", NS):
            walk(by_id[inst.get("url").lstrip("#")], transform)
        for child in node.findall("c:node", NS):
            walk(child, transform)

    for node in root.findall("c:library_visual_scenes/c:visual_scene/c:node", NS):
        if node.find("c:instance_camera", NS) is not None or node.find("c:instance_light", NS) is not None:
            continue
        walk(node, np.eye(4))
    if not triangles:
        raise ValueError(f"{path}: no triangle geometry found")

    vertices = np.concatenate(triangles).reshape(-1, 3) * scale
    mesh = trimesh.Trimesh(vertices=vertices, faces=np.arange(len(vertices)).reshape(-1, 3), process=False)
    mesh.merge_vertices()
    return mesh


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("inputs", nargs="+", type=Path, help="DAE files to convert.")
    for path in parser.parse_args().inputs:
        mesh = dae_to_mesh(path)
        out = path.with_suffix(".stl")
        mesh.export(out)
        print(f"{path.name} -> {out.name}: {len(mesh.faces)} faces, extent {np.round(mesh.extents, 4)} m")


if __name__ == "__main__":
    main()
