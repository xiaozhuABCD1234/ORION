#!/usr/bin/env python3
"""Generate a primitive-geometry approximation of the main 152546 PCD scene."""

from pathlib import Path
from xml.etree import ElementTree as ET


OUTPUT = Path(__file__).resolve().parents[1] / 'world' / 'pcd_layout.sdf'


def add_shape(link, name, kind, size, pose, color):
    collision = ET.SubElement(link, 'collision', name=f'{name}_collision')
    visual = ET.SubElement(link, 'visual', name=f'{name}_visual')
    for element in (collision, visual):
        ET.SubElement(element, 'pose').text = pose
        geometry = ET.SubElement(element, 'geometry')
        shape = ET.SubElement(geometry, kind)
        if kind == 'box':
            ET.SubElement(shape, 'size').text = size
        elif kind == 'cylinder':
            radius, length = size.split()
            ET.SubElement(shape, 'radius').text = radius
            ET.SubElement(shape, 'length').text = length
        elif kind == 'sphere':
            ET.SubElement(shape, 'radius').text = size
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = color
    ET.SubElement(material, 'diffuse').text = color


def add_surface(link, name, size, pose, color):
    visual = ET.SubElement(link, 'visual', name=f'{name}_visual')
    ET.SubElement(visual, 'pose').text = pose
    geometry = ET.SubElement(visual, 'geometry')
    box = ET.SubElement(geometry, 'box')
    ET.SubElement(box, 'size').text = size
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = color
    ET.SubElement(material, 'diffuse').text = color


def main():
    sdf = ET.fromstring('''<sdf version="1.9">
  <world name="pcd_layout">
    <physics name="1ms" type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.62 0.65 0.68 1</ambient><background>0.40 0.45 0.50 1</background><shadows>false</shadows></scene>
    <light name="sun" type="directional"><direction>-0.4 0.2 -0.9</direction><diffuse>0.9 0.9 0.9 1</diffuse></light>
    <model name="modeled_site"><static>true</static></model>
    <include><uri>model://warehouse_agv</uri><pose>29 -19 -0.48 0 0 1.5708</pose></include>
  </world>
</sdf>''')
    world = sdf.find('world')
    site = world.find("model[@name='modeled_site']")
    link = ET.SubElement(site, 'link', name='geometry')

    # The map's useful traversable section sits around two large building blocks.
    ground_collision = ET.SubElement(link, 'collision', name='ground_collision')
    ground_visual = ET.SubElement(link, 'visual', name='ground_visual')
    for element in (ground_collision, ground_visual):
        ET.SubElement(element, 'pose').text = '0 0 -0.50 0 0 0'
        geometry = ET.SubElement(element, 'geometry')
        plane = ET.SubElement(geometry, 'plane')
        ET.SubElement(plane, 'normal').text = '0 0 1'
        ET.SubElement(plane, 'size').text = '180 140'
    material = ET.SubElement(ground_visual, 'material')
    ET.SubElement(material, 'ambient').text = '0.45 0.49 0.52 1'
    ET.SubElement(material, 'diffuse').text = '0.45 0.49 0.52 1'
    add_surface(link, 'south_asphalt', '84 9 0.02', '-20 -26 -0.49 0 0 0',
                '0.23 0.26 0.29 1')
    add_surface(link, 'east_asphalt', '11 47 0.02', '29 -2 -0.49 0 0 0',
                '0.23 0.26 0.29 1')

    buildings = [
        # name, center x/y, size x/y, height, color
        ('west_block', -52.0, -8.0, 16.0, 17.0, 5.5, '0.62 0.59 0.54 1'),
        ('east_block', 4.5, -5.0, 29.0, 22.0, 5.0, '0.67 0.64 0.59 1'),
        ('south_annex', -20.0, -12.5, 11.0, 8.0, 3.4, '0.58 0.61 0.63 1'),
    ]
    for name, x, y, sx, sy, height, color in buildings:
        add_shape(link, name, 'box', f'{sx} {sy} {height}',
                  f'{x} {y} {-0.50 + height / 2} 0 0 0', color)

    # Low walls and curbs trace the southern loop and the eastern access road.
    walls = [
        ('south_curb_west', -41.0, -23.7, 31.0, 0.25, 0.32),
        ('south_curb_east', 4.0, -23.7, 27.0, 0.25, 0.32),
        ('west_curb', -63.0, -12.0, 0.25, 23.0, 0.32),
        ('east_curb_south', 23.0, -14.5, 0.25, 14.0, 0.32),
        ('east_curb_north', 23.0, 8.5, 0.25, 18.0, 0.32),
    ]
    for name, x, y, sx, sy, h in walls:
        add_shape(link, name, 'box', f'{sx} {sy} {h}',
                  f'{x} {y} {-0.50 + h / 2} 0 0 0', '0.36 0.39 0.42 1')

    # Tree trunks and canopies make the scan's irregular roadside clusters.
    trees = [
        (-66, -23), (-61, -29), (-55, -28), (-47, -29), (-39, -29),
        (-31, -30), (-23, -29), (-15, -30), (-7, -29), (2, -29),
        (11, -28), (19, -25), (34, -19), (35, -13), (34, -7),
        (36, 0), (34, 6), (35, 13), (29, 19), (21, 19),
        (14, 15), (7, 17), (-3, 16), (-14, 18), (-25, 17),
        (-35, 18), (-46, 17), (-57, 13), (-67, 7), (-69, -4),
        (-91, 21), (-83, 24), (-75, 26), (-66, 27), (-57, 29),
        (-48, 31), (-39, 33), (-30, 34), (-20, 35), (-10, 35),
        (1, 37), (12, 38), (23, 37), (34, 38), (45, 37),
    ]
    for index, (x, y) in enumerate(trees):
        trunk_height = 2.7 + (index % 3) * 0.35
        radius = 0.18 + (index % 2) * 0.07
        add_shape(link, f'trunk_{index}', 'cylinder', f'{radius} {trunk_height}',
                  f'{x} {y} {-0.50 + trunk_height / 2} 0 0 0', '0.34 0.26 0.18 1')
        add_shape(link, f'canopy_{index}', 'sphere', f'{0.9 + (index % 3) * 0.12}',
                  f'{x} {y} {-0.50 + trunk_height + 0.65} 0 0 0', '0.22 0.38 0.25 1')

    # A few small roadside objects reproduce the isolated scan returns.
    for i, (x, y, sx, sy) in enumerate([
            (-57, -20, 0.9, 0.7), (-43, -22, 0.8, 0.8),
            (-8, -20, 1.0, 0.7), (18, -18, 0.9, 0.9),
            (27, -3, 0.8, 0.8), (25, 11, 0.7, 0.7)]):
        add_shape(link, f'roadside_object_{i}', 'box', f'{sx} {sy} 0.8',
                  f'{x} {y} -0.10 0 0 0', '0.48 0.46 0.41 1')

    ET.indent(sdf, space='  ')
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(sdf).write(OUTPUT, encoding='utf-8', xml_declaration=True)
    print(OUTPUT)


if __name__ == '__main__':
    main()
