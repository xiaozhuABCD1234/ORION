#!/usr/bin/env python3
"""把两次建图（各自 PCD）配准并融合成一张图。

两个 PCD 分别位于自己那次 session 的 map 系（原点≈各自起点），所以先做
多起点 yaw + trimmed ICP 求 SE(3)，再拼在一起。只用 z∈[0.3, 4] 的墙体点
估计位姿：地面点太薄、天花板点太少，会把解拉偏。

    python3 scripts/fuse_maps.py A.pcd B.pcd -o PCD/merged_map.pcd
    python3 scripts/fuse_maps.py A.pcd B.pcd -o out.pcd --print-transform

另外 --grid 参数会把两份 2D 占据图按同一变换合成一张（PGM/YAML 同名同目录）。
"""

import argparse
import numpy as np
from pathlib import Path
from scipy.spatial import cKDTree


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode('ascii', 'ignore').strip()
            if not line:
                continue
            parts = line.split()
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                break
        fields = header['FIELDS']
        sizes = list(map(int, header['SIZE']))
        types = header['TYPE']
        counts = list(map(int, header['COUNT'])) if 'COUNT' in header else [1] * len(fields)
        n = int(header['POINTS'][0])
        tmap = {'F': 'f', 'U': 'u', 'I': 'i'}
        dtype = np.dtype([(fn, tmap[ty] + str(sz), (ct,))
                          for fn, sz, ty, ct in zip(fields, sizes, types, counts)])
        arr = np.frombuffer(f.read(), dtype=dtype, count=n)
    cols = [arr[c].reshape(len(arr), -1)[:, 0] for c in ('x', 'y', 'z')]
    pts = np.stack(cols, axis=1).astype(np.float64)
    return pts[np.isfinite(pts).all(axis=1)]


def write_pcd(path, pts):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    pts = pts.astype(np.float32)
    header = ('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
              'WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'
              % (len(pts), len(pts)))
    with path.open('wb') as f:
        f.write(header.encode())
        f.write(pts.tobytes())


def voxel_downsample(pts, voxel):
    keys = np.floor(pts / voxel).astype(np.int64)
    _, index = np.unique(keys, axis=0, return_index=True)
    return pts[index]


def icp(src, tgt, T0, iterations=25, trim=0.8):
    """Point-to-point trimmed ICP（KDTree + SVD）。返回 (T, q_trim, median)。"""
    T = T0.copy()
    tree = cKDTree(tgt)
    for _ in range(iterations):
        moved = src @ T[:3, :3].T + T[:3, 3]
        dist, idx = tree.query(moved, k=1, workers=-1)
        keep = dist <= np.quantile(dist, trim)
        if keep.sum() < 50:
            break
        P, Q = moved[keep], tgt[idx[keep]]
        pc, qc = P.mean(0), Q.mean(0)
        U, _, Vt = np.linalg.svd((P - pc).T @ (Q - qc))
        D = np.eye(3)
        D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
        R = Vt.T @ D @ U.T
        t = qc - R @ pc
        step = np.eye(4)
        step[:3, :3] = R
        step[:3, 3] = t
        T = step @ T
        if np.linalg.norm(t) < 1e-4 and np.abs(R - np.eye(3)).max() < 1e-5:
            break
    moved = src @ T[:3, :3].T + T[:3, 3]
    dist, _ = tree.query(moved, k=1, workers=-1)
    return T, float(np.quantile(dist, trim)), float(np.median(dist))


def wall_points(pts, T=None):
    q = pts if T is None else pts @ T[:3, :3].T + T[:3, 3]
    return pts[(q[:, 2] > 0.3) & (q[:, 2] < 4.0)]


def align(a, b):
    """求把 b 对齐到 a 的 SE(3)（4x4）。"""
    lim = lambda p: p[(np.abs(p[:, 0]) < 130) & (np.abs(p[:, 1]) < 130) &
                      (p[:, 2] > -3) & (p[:, 2] < 15)]
    a, b = lim(a), lim(b)
    ca, cb = a.mean(0), b.mean(0)
    bs = voxel_downsample(b, 0.5)
    as_ = voxel_downsample(a, 0.5)

    best = None
    for yaw in np.arange(0, 360, 10):
        th = np.radians(yaw)
        R = np.array([[np.cos(th), -np.sin(th), 0],
                      [np.sin(th), np.cos(th), 0], [0, 0, 1]])
        T0 = np.eye(4)
        T0[:3, :3] = R
        T0[:3, 3] = ca - R @ cb
        T, q80, med = icp(bs, as_, T0, iterations=15, trim=0.7)
        if best is None or q80 < best[1]:
            best = (T, q80, med, yaw)
    T, q80, med, yaw = best
    print('粗配准: yaw=%d deg, q80=%.3f m' % (yaw, q80))

    T, q80, med = icp(voxel_downsample(wall_points(b), 0.15),
                      voxel_downsample(wall_points(a), 0.15), T, iterations=60, trim=0.9)
    print('墙体精配准: q80=%.3f m, median=%.3f m' % (q80, med))
    T, q80, med = icp(voxel_downsample(b, 0.1), voxel_downsample(a, 0.1),
                      T, iterations=40, trim=0.9)
    print('全图精配准: q80=%.3f m, median=%.3f m' % (q80, med))
    return T


def load_grid(pgm_path):
    pgm_path = Path(pgm_path)
    meta = dict(l.split(': ', 1) for l in
                pgm_path.with_suffix('.yaml').read_text().strip().split('\n') if ': ' in l)
    ox, oy, _ = eval(meta['origin'])
    res = float(meta['resolution'])
    with pgm_path.open('rb') as f:
        assert f.readline().strip() == b'P5'
        w, h = map(int, f.readline().split())
        f.readline()
        grid = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w).copy()
    return grid, ox, oy, res


def save_grid(pgm_path, grid, ox, oy, res):
    pgm_path = Path(pgm_path)
    with pgm_path.open('wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (grid.shape[1], grid.shape[0]))
        f.write(np.ascontiguousarray(grid).tobytes())
    pgm_path.with_suffix('.yaml').write_text(
        'image: %s\nmode: trinary\nresolution: %.3f\n'
        'origin: [%.3f, %.3f, 0.000]\nnegate: 0\n'
        'occupied_thresh: 0.650\nfree_thresh: 0.196\n'
        % (pgm_path.name, res, ox, oy))


def fuse_grids(a_path, b_path, out_path, T):
    """把 b 的占据图按 T 变换并入 a 的帧（a 为基准）。"""
    gA, oxA, oyA, res = load_grid(a_path)
    gB, oxB, oyB, _ = load_grid(b_path)
    R2, t2 = T[:2, :2], T[:2, 3]
    hB, wB = gB.shape
    rb, cb = np.nonzero(gB != 205)
    xb, yb = oxB + cb * res, oyB + (hB - 1 - rb) * res
    xa = R2[0, 0] * xb + R2[0, 1] * yb + t2[0]
    ya = R2[1, 0] * xb + R2[1, 1] * yb + t2[1]
    ca = np.round((xa - oxA) / res).astype(np.int64)
    ra = np.round((gA.shape[0] - 1) - (ya - oyA) / res).astype(np.int64)
    ok = (ca >= 0) & (ca < gA.shape[1]) & (ra >= 0) & (ra < gA.shape[0])
    ca, ra, vb = ca[ok], ra[ok], gB[rb[ok], cb[ok]]

    out = gA.copy()
    occ, free = vb == 0, vb == 254
    out[ra[occ], ca[occ]] = 0
    mask = free & (out[ra, ca] == 205)
    out[ra[mask], ca[mask]] = 254

    m = round(5.0 / res)
    r, c = np.nonzero(out != 205)
    r0, r1 = max(0, r.min() - m), min(out.shape[0] - 1, r.max() + m)
    c0, c1 = max(0, c.min() - m), min(out.shape[1] - 1, c.max() + m)
    crop = out[r0:r1 + 1, c0:c1 + 1]
    save_grid(out_path, crop, oxA + c0 * res, oyA + (out.shape[0] - 1 - r1) * res, res)
    print('2D 融合: %s  %dx%d px = %.1f x %.1f m, 占据 %d 格'
          % (out_path, crop.shape[1], crop.shape[0], crop.shape[1] * res,
             crop.shape[0] * res, (crop == 0).sum()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('a', help='基准 PCD（融合后保持它的坐标帧）')
    ap.add_argument('b', help='待对齐 PCD')
    ap.add_argument('-o', '--output', default='PCD/merged_map.pcd')
    ap.add_argument('--voxel', type=float, default=0.08)
    ap.add_argument('--grid-a', help='基准 2D 图（.pgm；同名 .yaml）')
    ap.add_argument('--grid-b', help='待融合 2D 图')
    ap.add_argument('--grid-out', default='PCD/merged_map_2d.pgm')
    args = ap.parse_args()

    a, b = read_pcd(args.a), read_pcd(args.b)
    print('A=%d 点  B=%d 点' % (len(a), len(b)))
    T = align(a, b)
    print('T (把 B→A):\n%s' % np.round(T, 4))

    b_aligned = b @ T[:3, :3].T + T[:3, 3]
    merged = voxel_downsample(np.vstack([a, b_aligned]), args.voxel)
    write_pcd(args.output, merged)
    print('融合点云: %d 点 (voxel %.2f m) -> %s' % (len(merged), args.voxel, args.output))

    if args.grid_a and args.grid_b:
        fuse_grids(args.grid_a, args.grid_b, args.grid_out, T)


if __name__ == '__main__':
    main()
