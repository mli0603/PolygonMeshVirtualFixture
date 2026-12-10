#!/usr/bin/env python3
"""OSRR replication helper: write ASCII STL meshes (mm) of increasing size for the
run-time sweep (paper Fig. 7 used a Stanford bunny from 51,978 to 989,376 triangles).

  make_meshes.py <Skull.stl> <outdir> [max_triangles]

- skull_sub<k>.stl : upstream mesh/Skull.stl with k levels of 1->4 midpoint subdivision
  (same geometry, 4652 * 4^k triangles)
- sphere_<n>.stl   : icosphere (radius 40 mm) with n = 20 * 4^k triangles (curved surface)
"""
import sys, os
import numpy as np


def read_ascii_stl(path):
    v = []
    with open(path) as f:
        for line in f:
            s = line.split()
            if s and s[0] == 'vertex':
                v.append([float(x) for x in s[1:4]])
    v = np.asarray(v)
    verts, inv = np.unique(v, axis=0, return_inverse=True)
    return verts, inv.reshape(-1, 3)


def subdivide(V, F):
    # 1 -> 4 midpoint subdivision with shared edge midpoints (keeps the mesh watertight)
    e = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), axis=1)
    ue, inv = np.unique(e, axis=0, return_inverse=True)
    mid = (V[ue[:, 0]] + V[ue[:, 1]]) / 2.0
    m = inv.reshape(3, -1).T + len(V)
    a, b, c = F[:, 0], F[:, 1], F[:, 2]
    ab, bc, ca = m[:, 0], m[:, 1], m[:, 2]
    F2 = np.concatenate([np.stack([a, ab, ca], 1), np.stack([ab, b, bc], 1),
                         np.stack([ca, bc, c], 1), np.stack([ab, bc, ca], 1)])
    return np.concatenate([V, mid]), F2


def icosphere(level, r=40.0):
    t = (1 + 5 ** 0.5) / 2
    V = np.array([[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t],
                  [0, -1, -t], [0, 1, -t], [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]], float)
    F = np.array([[0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4],
                  [11, 10, 2], [10, 7, 6], [7, 1, 8], [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8],
                  [3, 8, 9], [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1]])
    V /= np.linalg.norm(V, axis=1)[:, None]
    for _ in range(level):
        V, F = subdivide(V, F)
        V /= np.linalg.norm(V, axis=1)[:, None]
    return V * r + 100.0, F


def write_ascii_stl(path, V, F):
    T = V[F]
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1)[:, None], 1e-30)
    blk = np.concatenate([n[:, None, :], T], axis=1).reshape(-1, 12)
    fmt = (" facet normal %.7g %.7g %.7g\n  outer loop\n   vertex %.7f %.7f %.7f\n"
           "   vertex %.7f %.7f %.7f\n   vertex %.7f %.7f %.7f\n  endloop\n endfacet\n")
    with open(path, 'w') as f:
        f.write("solid osrr\n")
        for i in range(0, len(blk), 100000):
            f.write(''.join(fmt % tuple(r) for r in blk[i:i + 100000]))
        f.write("endsolid osrr\n")


def main():
    skull, out = sys.argv[1], sys.argv[2]
    maxT = int(sys.argv[3]) if len(sys.argv) > 3 else 1_200_000
    os.makedirs(out, exist_ok=True)
    V, F = read_ascii_stl(skull)
    # orientation check: STL facet normals of the skull point outwards
    for k in range(0, 5):
        if len(F) > maxT:
            break
        if k > 0:
            write_ascii_stl(os.path.join(out, "skull_sub%d.stl" % k), V, F)
            print("skull_sub%d.stl %d triangles" % (k, len(F)), flush=True)
        V, F = subdivide(V, F)
    for lvl in range(4, 9):
        Vs, Fs = icosphere(lvl)
        if len(Fs) > maxT:
            break
        write_ascii_stl(os.path.join(out, "sphere_%d.stl" % len(Fs)), Vs, Fs)
        print("sphere_%d.stl %d triangles" % (len(Fs), len(Fs)), flush=True)


if __name__ == "__main__":
    main()
