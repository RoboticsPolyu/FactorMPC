"""Visual-only ground grid and CSV reference for the PX4 Gazebo world."""
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

from csv_reference import Reference


def layer(world, name):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    return ET.SubElement(model, 'link', name='lines')


def line(link, start, end, width, color):
    delta = end - start
    length = np.linalg.norm(delta)
    if length < 1e-6:
        return
    x, y, z = delta
    angles = (0, -math.atan2(z, math.hypot(x, y)), math.atan2(y, x))
    visual = ET.SubElement(link, 'visual', name=f'line_{len(link)}')
    ET.SubElement(visual, 'pose').text = ' '.join(map(str, [*(start + delta/2), *angles]))
    ET.SubElement(visual, 'cast_shadows').text = 'false'
    box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
    ET.SubElement(box, 'size').text = f'{length + width/2} {width} {width}'
    material = ET.SubElement(visual, 'material')
    for field in ('ambient', 'diffuse'):
        ET.SubElement(material, field).text = color


def build(source, output, csv):
    tree = ET.parse(source)
    world = tree.find('world')
    grid = layer(world, 'grid_1m')
    for i in range(-15, 16):
        width = .025 if i % 5 == 0 else .012
        for axis in (0, 1):
            a = np.array([i, -15, 0.])
            b = np.array([i, 15, 0.])
            line(grid, a if not axis else a[[1, 0, 2]],
                 b if not axis else b[[1, 0, 2]], width, '.26 .31 .37 1')
    if csv:
        ref = Reference(csv)
        # PX4 reports height relative to the resting S500 body centre.
        ref.place([0, 0], .148)
        path = layer(world, 'csv_reference')
        points = ref.values[:, :3] + ref.offset
        # Limit scene complexity while preserving both endpoints.
        samples = points[np.linspace(0, len(points)-1, min(len(points), 201), dtype=int)]
        for a, b in zip(samples, samples[1:]):
            line(path, a, b, .035, '.02 .30 .95 1')
    ET.indent(tree)
    tree.write(output, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    build(sys.argv[1], sys.argv[2], os.getenv('SITL_CSV'))
