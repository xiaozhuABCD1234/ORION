#!/usr/bin/env python3
"""Generate a Gazebo collision mesh and Mid-360 voxel grid from a PCD."""

import argparse
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def load_xyz(path):
    with path.open('rb') as stream:
        header = {}
        for raw in stream:
            line = raw.decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            key, *values = line.split()
            header[key] = values
            if key == 'DATA':
                break

        fields = header['FIELDS']
        counts = list(map(int, header.get('COUNT', ['1'] * len(fields))))
        xyz_fields = tuple(fields.index(axis) for axis in 'xyz')
        if any(counts[index] != 1 for index in xyz_fields):
            raise ValueError('PCD 的 x、y、z 必须是标量字段')
        encoding = header['DATA'][0]
        if encoding == 'ascii':
            columns = tuple(sum(counts[:index]) for index in xyz_fields)
            points = np.loadtxt(stream, usecols=columns, ndmin=2)
        elif encoding == 'binary':
            formats = {'F': 'f', 'I': 'i', 'U': 'u'}
            data_type = np.dtype([
                (name, f'<{formats[kind]}{size}', (count,)) for name, kind, size, count in
                zip(fields, header['TYPE'], header['SIZE'], counts, strict=True)
            ])
            values = np.fromfile(stream, dtype=data_type)
            points = np.column_stack([values[name][:, 0] for name in 'xyz'])
        else:
            raise ValueError(f'不支持 PCD DATA {encoding}，请导出为 binary 或 ascii')

    if len(points) != int(header['POINTS'][0]):
        raise ValueError('PCD 数据点数与头部不一致')
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        raise ValueError('PCD 没有有效的三维点')
    return points


# Corners of each exposed face, wound with normals pointing out of the voxel.
FACES = (
    (0, -1, ((0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0))),
    (0, 1, ((1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1))),
    (1, -1, ((0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1))),
    (1, 1, ((0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0))),
    (2, -1, ((0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0))),
    (2, 1, ((0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1))),
)


def merge_faces(cells, axis, corners):
    """Merge exposed faces into coplanar rectangles without changing geometry."""
    if not len(cells):
        return np.empty((0, 4, 3), dtype=cells.dtype)
    u, v = [index for index in range(3) if index != axis]
    cells = cells[np.lexsort((cells[:, u], cells[:, v], cells[:, axis]))]
    diff = np.diff(cells, axis=0)
    breaks = np.flatnonzero((diff[:, axis] != 0) | (diff[:, v] != 0) | (diff[:, u] != 1)) + 1
    start = cells[np.r_[0, breaks]]
    end_u = cells[np.r_[breaks - 1, len(cells) - 1], u]

    order = np.lexsort((start[:, v], end_u, start[:, u], start[:, axis]))
    start, end_u = start[order], end_u[order]
    diff = np.diff(start, axis=0)
    breaks = np.flatnonzero((diff[:, axis] != 0) | (diff[:, u] != 0) | (diff[:, v] != 1) |
                           (np.diff(end_u) != 0)) + 1
    low = start[np.r_[0, breaks]]
    end = np.r_[breaks - 1, len(start) - 1]
    span = np.ones_like(low)
    span[:, u] = end_u[end] - low[:, u] + 1
    span[:, v] = start[end, v] - low[:, v] + 1
    return low[:, None, :] + span[:, None, :] * np.asarray(corners)


def write_mesh(path, occupied, indices, shape, origin, resolution):
    strides = (1, int(shape[0]), int(shape[0] * shape[1]))
    quads = []
    for axis, direction, corners in FACES:
        neighbor = indices + direction * strides[axis]
        positions = np.searchsorted(indices, neighbor).clip(max=len(indices) - 1)
        edge = 0 if direction < 0 else shape[axis] - 1
        exposed = (occupied[:, axis] == edge) | (indices[positions] != neighbor)
        quads.append(merge_faces(occupied[exposed], axis, corners))
    vertices, names = np.unique(np.concatenate(quads).reshape(-1, 3), axis=0,
                                return_inverse=True)
    with path.open('w', encoding='ascii') as stream:
        np.savetxt(stream, origin + resolution * vertices, fmt='v %.8f %.8f %.8f')
        normals = np.repeat(np.eye(3, dtype=int), 2, axis=0)
        normals[::2] *= -1
        np.savetxt(stream, normals, fmt='vn %d %d %d')
        begin = 0
        for normal, faces in enumerate(quads, 1):
            end = begin + len(faces) * 4
            vertices = names[begin:end].reshape(-1, 4) + 1
            triangles = vertices[:, ((0, 1, 2), (0, 2, 3))].reshape(-1, 3)
            np.savetxt(stream, triangles, fmt=f'f %d//{normal} %d//{normal} %d//{normal}')
            begin = end
    return 2 * sum(map(len, quads))


def write_world(path, spawn):
    sdf = ET.fromstring('''<sdf version="1.9">
  <world name="pcd_world">
    <physics name="1ms" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.65 0.65 0.65 1</ambient><shadows>false</shadows></scene>
    <light name="sun" type="directional">
      <direction>-0.4 0.2 -0.9</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
    </light>
    <model name="pcd_geometry">
      <static>true</static>
      <link name="terrain">
        <collision name="terrain_collision">
          <geometry><mesh><uri>terrain.obj</uri></mesh></geometry>
        </collision>
        <visual name="terrain_visual">
          <geometry><mesh><uri>terrain.obj</uri></mesh></geometry>
          <material><ambient>0.63 0.67 0.7 1</ambient><diffuse>0.63 0.67 0.7 1</diffuse></material>
        </visual>
      </link>
    </model>
    <include><uri>model://warehouse_agv</uri></include>
  </world>
</sdf>''')
    x, y, z, yaw = spawn
    ET.SubElement(sdf.find('world/include'), 'pose').text = f'{x} {y} {z} 0 0 {yaw}'
    ET.indent(sdf)
    ET.ElementTree(sdf).write(path, encoding='utf-8', xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('output', type=Path, help='新建输出目录')
    parser.add_argument('--resolution', type=float, default=0.25, help='体素边长（米）')
    parser.add_argument('--spawn', type=float, nargs=4, required=True, metavar=('X', 'Y', 'Z', 'YAW'),
                        help='机器人底面在原点云坐标系中的起始位置，航向用弧度')
    args = parser.parse_args()
    if not math.isfinite(args.resolution) or args.resolution <= 0:
        parser.error('--resolution 必须是有限正数')
    if not all(map(math.isfinite, args.spawn)):
        parser.error('--spawn 必须包含四个有限数值')

    try:
        points = load_xyz(args.pcd)
        scaled = points.astype(np.float64) / args.resolution
        if np.abs(scaled).max() >= 2**51:
            raise ValueError('坐标相对体素尺寸过大，请检查 PCD 单位或增大 --resolution')
        np.floor(scaled, out=scaled)
        cells = scaled.astype(np.int64)
        base = cells.min(axis=0)
        cells -= base
        shape = cells.max(axis=0) + 1
        total = math.prod(map(int, shape))
        if total > 128 * 1024 * 1024 * 8:
            raise ValueError('体素网格超过 128 MiB，请增大 --resolution')
        nz, ny, nx = reversed(shape)
        indices = np.unique(np.ravel_multi_index(cells.T[::-1], (nz, ny, nx)))
        occupied = np.asarray(np.unravel_index(indices, (nz, ny, nx)))[::-1].T
        origin = base * args.resolution
        bits = np.zeros((total + 7) // 8, dtype=np.uint8)
        np.bitwise_or.at(bits, indices // 8, (1 << (indices % 8)).astype(np.uint8))

        args.output.mkdir(parents=True)
        with (args.output / 'world.voxels').open('wb') as stream:
            stream.write(f'ORION_VOXELS_1\n{nx} {ny} {nz}\n'.encode('ascii'))
            stream.write(' '.join(map(str, (args.resolution, *origin))).encode('ascii') + b'\n')
            bits.tofile(stream)
        faces = write_mesh(args.output / 'terrain.obj', occupied, indices, shape, origin,
                           args.resolution)
        write_world(args.output / 'world.sdf', args.spawn)
    except (KeyError, OSError, ValueError) as error:
        parser.exit(1, f'转换失败：{error}\n')
    print(f'{len(points):,} points, {len(indices):,} occupied voxels, {faces:,} triangles')
    print(args.output.resolve() / 'world.sdf')


if __name__ == '__main__':
    main()
