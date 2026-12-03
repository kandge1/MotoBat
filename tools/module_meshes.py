"""Light display copies of a defectgen module's part meshes, for RViz on the line. (3 Dec 2026)

    ~/motobat/venv/bin/python tools/module_meshes.py <defectgen --out dir> [--faces 6000]

defectgen writes each stage's parts as full-detail STL (the busbars alone are 400k triangles, the
module ~700k): right for scanning, heavy for a viewer that draws seven stations' worth of pallets.
This writes <dir>/vis/<stage>/<part>.stl, each part cut to at most --faces triangles by quadric
decimation (open3d), so a whole module is ~40k triangles. Display only: scanning and detection
always read the full meshes. tools/station.py runs it once per module; line_scene.py draws them.
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

STAGES = ('pre_busbar', 'pre_weld', 'post_weld')


def light(src, dst, faces):
    m = o3d.io.read_triangle_mesh(str(src))
    n0 = len(m.triangles)
    if n0 > faces:
        m = m.simplify_quadric_decimation(target_number_of_triangles=faces)
    m.remove_degenerate_triangles()
    m.remove_unreferenced_vertices()
    m.compute_triangle_normals()
    dst.parent.mkdir(parents=True, exist_ok=True)
    o3d.io.write_triangle_mesh(str(dst), m, write_ascii=False)
    return n0, len(m.triangles)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('module', type=Path)
    ap.add_argument('--faces', type=int, default=6000, help='triangle budget per part (default 6000)')
    a = ap.parse_args()
    total = [0, 0]
    for st in STAGES:
        parts = sorted((a.module / st).glob('*.stl'))
        if not parts:
            sys.exit(f'{a.module / st}: no part meshes (make the module with python -m defectgen --out ...)')
        for p in parts:
            n0, n1 = light(p, a.module / 'vis' / st / p.name, a.faces)
            total[0] += n0
            total[1] += n1
    print(f'{a.module / "vis"}: {total[0]:,} triangles -> {total[1]:,} over {len(STAGES)} stages')


if __name__ == '__main__':
    np.seterr(all='ignore')
    main()
