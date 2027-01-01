"""Build a Holybro S500 approximation using PX4 v1.16 sensor and motor plugins."""
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

models, output = map(Path, sys.argv[1:])
tree = ET.parse(models / 'x500_base/model.sdf')
model = tree.find('model')
model.set('name', 's500')
model.find('pose').text = '0 0 .16 0 0 0'
body = model.find("link[@name='base_link']")
for link in model.findall('link'):
    for part in link.findall('visual') + link.findall('collision'):
        link.remove(part)


def box(link, name, pose, size, color='.12 .14 .16 1'):
    geometry = f'<pose>{pose}</pose><geometry><box><size>{size}</size></box></geometry>'
    link.append(ET.fromstring(f'<collision name="{name}_collision">{geometry}</collision>'))
    link.append(ET.fromstring(f'<visual name="{name}">{geometry}'
                              f'<material><diffuse>{color}</diffuse></material></visual>'))


# 0.908 kg including four 12 g rotor assemblies. Inertia is estimated.
body.find('inertial/mass').text = '.860'
for axis, value in zip(('ixx', 'iyy', 'izz'), ('.009', '.009', '.016')):
    body.find('inertial/inertia/' + axis).text = value
box(body, 'plate', '0 0 0 0 0 0', '.18 .14 .05')
for side in (-1, 1):
    box(body, f'leg_{side}', f'0 {side*.07} -.08 0 0 0', '.015 .015 .12')
    box(body, f'skid_{side}', f'0 {side*.07} -.14 0 0 0', '.22 .016 .016')

# Gazebo FLU coordinates in PX4 motor order, 500 mm diagonal.
motors = ET.parse(models / 'x500/model.sdf').findall('model/plugin[motorNumber]')
assert len(motors) == 4
for motor in motors:
    i = int(motor.findtext('motorNumber'))
    x, y = [(1, -1), (-1, 1), (1, 1), (-1, -1)][i]
    link = model.find(f"link[@name='rotor_{i}']")
    link.find('pose').text = f'{x*.176777} {y*.176777} .055 0 0 0'
    link.find('inertial/mass').text = '.012'
    box(body, f'arm_{i}', f'{x*.088388} {y*.088388} 0 0 0 {x*y*.785398}',
        '.25 .025 .02', '.1 .4 .9 1' if x > 0 else '.1 .1 .1 1')
    box(link, 'prop', '0 0 0 0 0 0', '.254 .02 .004')
    # Approximate 0.49 hover at 150 + 850 * 0.49 rad/s.
    motor.find('motorConstant').text = '6.94e-6'
    model.append(motor)
ET.indent(tree)
tree.write(output)
