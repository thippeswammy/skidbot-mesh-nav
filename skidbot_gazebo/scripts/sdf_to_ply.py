#!/usr/bin/env python3
"""Make the navigation mesh for mesh_navigation from a Gazebo world.

The mesh is the surface a robot can drive on, seen from above: one connected sheet sampled on a
grid. Triangles steeper than --max-slope are left out, and only the part connected to the start
position is kept, so walls and obstacles become holes in the mesh.

    python3 sdf_to_ply.py ../worlds/uneven_terrain.world \\
        ../../skidbot_mapping/maps/uneven_terrain.ply

Handles box, sphere, cylinder and ground plane collision shapes of models placed directly in
the world. Needs only numpy.
"""
import argparse
import xml.etree.ElementTree as ET

import numpy as np


def pose_matrix(element):
    """4x4 matrix of an element's <pose> 'x y z roll pitch yaw', identity if it has none."""
    x, y, z, roll, pitch, yaw = (float(v) for v in (element.findtext('pose') or '0 0 0 0 0 0').split())
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch),
                              np.cos(yaw), np.sin(yaw))
    matrix = np.identity(4)
    matrix[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                      [-sp, cp * sr, cp * cr]]
    matrix[:3, 3] = x, y, z
    return matrix


def read_world(path):
    """Return the world's shapes as (kind, size, pose matrix)."""
    shapes = []
    for model in ET.parse(path).getroot().find('world').findall('model'):
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                matrix = pose_matrix(model) @ pose_matrix(link) @ pose_matrix(collision)
                geometry = collision.find('geometry')[0]
                if geometry.tag == 'box':
                    size = np.array([float(v) for v in geometry.findtext('size').split()])
                elif geometry.tag == 'sphere':
                    size = float(geometry.findtext('radius'))
                elif geometry.tag == 'cylinder':
                    size = float(geometry.findtext('radius')), float(geometry.findtext('length'))
                elif geometry.tag == 'plane':
                    size = None
                else:
                    raise ValueError(f'unsupported shape {geometry.tag} in {model.get("name")}')
                shapes.append((geometry.tag, size, matrix))
    return shapes


def extent(shapes):
    """Lowest and highest x, y covered by any shape other than the endless ground plane."""
    corners = []
    for kind, size, matrix in shapes:
        if kind == 'plane':
            continue
        if kind == 'box':
            half = size / 2
        elif kind == 'sphere':
            half = np.full(3, size)
        else:
            half = np.array([size[0], size[0], size[1] / 2])
        signs = np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1])).reshape(3, -1).T
        corners.append(signs * half @ matrix[:3, :3].T + matrix[:3, 3])
    corners = np.vstack(corners)
    return corners[:, :2].min(0), corners[:, :2].max(0)


def top_height(kind, size, matrix, points):
    """Highest z of the shape above each (x, y) in points; -inf where the shape is not under it."""
    heights = np.full(len(points), -np.inf)
    if kind == 'plane':
        heights[:] = matrix[2, 3]
        return heights
    # a vertical line through each point, in the shape's own frame: origin + z * direction
    rotation = matrix[:3, :3]
    origin = (np.column_stack([points, np.zeros(len(points))]) - matrix[:3, 3]) @ rotation
    direction = rotation[2]

    def keep(z, inside):
        heights[inside] = np.maximum(heights[inside], z[inside])

    with np.errstate(divide='ignore', invalid='ignore'):
        if kind == 'box':
            half = size / 2 + 1e-6
            enter, leave = np.full(len(points), -np.inf), np.full(len(points), np.inf)
            for axis in range(3):
                if abs(direction[axis]) < 1e-9:
                    leave[np.abs(origin[:, axis]) > half[axis]] = -np.inf
                    continue
                a = (-half[axis] - origin[:, axis]) / direction[axis]
                b = (half[axis] - origin[:, axis]) / direction[axis]
                enter, leave = np.maximum(enter, np.minimum(a, b)), np.minimum(leave, np.maximum(a, b))
            keep(leave, leave >= enter)
        elif kind == 'sphere':
            b = origin @ direction
            root = b * b - (np.einsum('ij,ij->i', origin, origin) - size * size)
            keep(-b + np.sqrt(np.maximum(root, 0)), root >= 0)
        else:
            radius, length = size
            a = direction[:2] @ direction[:2]
            if a > 1e-12:  # the side, for a cylinder that does not stand upright
                b = origin[:, :2] @ direction[:2] / a
                root = b * b - (np.einsum('ij,ij->i', origin[:, :2], origin[:, :2]) - radius ** 2) / a
                z = -b + np.sqrt(np.maximum(root, 0))
                keep(z, (root >= 0) & (np.abs(origin[:, 2] + z * direction[2]) <= length / 2))
            if abs(direction[2]) > 1e-9:  # the two end caps
                for end in (-length / 2, length / 2):
                    z = (end - origin[:, 2]) / direction[2]
                    across = origin[:, :2] + z[:, None] * direction[:2]
                    keep(z, np.einsum('ij,ij->i', across, across) <= radius ** 2)
    return heights


def connected_to(vertex, faces, count):
    """Boolean mask of the vertices that can be reached from vertex along the faces' edges."""
    label = np.arange(count)
    while True:
        lowest = label[faces].min(axis=1)
        new = label.copy()
        for corner in range(3):
            np.minimum.at(new, faces[:, corner], lowest)
        new = new[new]
        if np.array_equal(new, label):
            return label == label[vertex]
        label = new


def navigation_mesh(shapes, resolution, max_slope, start):
    low, high = extent(shapes)
    xs, ys = (np.arange(low[i], high[i] + resolution / 2, resolution) for i in (0, 1))
    grid_x, grid_y = np.meshgrid(xs, ys)
    points = np.column_stack([grid_x.ravel(), grid_y.ravel()])
    heights = np.max([top_height(*shape, points) for shape in shapes], axis=0)
    vertices = np.column_stack([points, np.where(np.isfinite(heights), heights, 0.0)])

    index = np.arange(len(points)).reshape(len(ys), len(xs))
    a, b = index[:-1, :-1].ravel(), index[:-1, 1:].ravel()
    c, d = index[1:, 1:].ravel(), index[1:, :-1].ravel()
    faces = np.vstack([np.column_stack([a, b, c]), np.column_stack([a, c, d])])  # counterclockwise

    normals = np.cross(vertices[faces[:, 1]] - vertices[faces[:, 0]],
                       vertices[faces[:, 2]] - vertices[faces[:, 0]])
    faces = faces[normals[:, 2] / np.linalg.norm(normals, axis=1) >= np.cos(np.radians(max_slope))]

    used = np.zeros(len(vertices), bool)
    used[faces] = True
    first = np.where(used)[0][np.argmin(np.linalg.norm(vertices[used, :2] - start, axis=1))]
    reachable = connected_to(first, faces, len(vertices))
    faces = faces[reachable[faces[:, 0]]]
    used[:] = False
    used[faces] = True
    renumber = np.cumsum(used) - 1
    return vertices[used], renumber[faces]


def write_ply(path, vertices, faces):
    header = ('ply\nformat binary_little_endian 1.0\n'
              f'element vertex {len(vertices)}\nproperty float x\nproperty float y\nproperty float z\n'
              f'element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n')
    records = np.empty(len(faces), dtype=[('count', 'u1'), ('corners', '<i4', 3)])
    records['count'], records['corners'] = 3, faces
    with open(path, 'wb') as file:
        file.write(header.encode() + vertices.astype('<f4').tobytes() + records.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('world')
    parser.add_argument('output')
    parser.add_argument('--resolution', type=float, default=0.1, help='grid spacing in metres')
    parser.add_argument('--max-slope', type=float, default=35.0, help='steepest drivable slope, degrees')
    parser.add_argument('--start', type=float, nargs=2, default=(0.0, 0.0), metavar=('X', 'Y'),
                        help='a position the robot can drive from, normally where it spawns')
    args = parser.parse_args()
    vertices, faces = navigation_mesh(read_world(args.world), args.resolution, args.max_slope,
                                      np.array(args.start))
    write_ply(args.output, vertices, faces)
    print(f'{args.output}: {len(vertices)} vertices, {len(faces)} faces, '
          f'height {vertices[:, 2].min():.2f} to {vertices[:, 2].max():.2f} m')


if __name__ == '__main__':
    main()
