#!/usr/bin/env python3
"""Install the GarudaNEX sensor model into the isolated patched PX4 tree."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def prepare(px4):
    models = px4 / 'Tools/simulation/gz/models'
    # Flatten the base model rather than relying on SDF include merge support.
    tree = ET.parse(models / 'x500/model.sdf')
    model = tree.getroot().find('model')
    model.set('name', 'x500_lidar_2d')
    sensor_model = ET.parse(ROOT / 'src/garudanex_sim/models/lidar_2d_v2/model.sdf')
    link = sensor_model.getroot().find('model/link')
    visual = link.find('visual')
    # Original repository references a mesh that is not distributed.
    geometry = visual.find('geometry')
    geometry.clear()
    ET.SubElement(ET.SubElement(geometry, 'cylinder'), 'radius').text = '0.03'
    ET.SubElement(geometry.find('cylinder'), 'length').text = '0.087'
    sensor = link.find('sensor')
    sensor.find('ray/scan/vertical/samples').text = '16'
    sensor.find('always_on').text = 'true'
    frame = sensor.find('gz_frame_id')
    if frame is not None:
        sensor.remove(frame)
    model.append(link)
    model.find("link[@name='base_link']").append(ET.fromstring("""
      <sensor name="airmouse_rgb" type="camera">
        <pose>0.18 0 0 0 0.18 0</pose>
        <topic>/airmouse/camera/image</topic>
        <always_on>false</always_on>
        <update_rate>15</update_rate>
        <camera>
          <horizontal_fov>1.57</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.08</near><far>20</far></clip>
        </camera>
      </sensor>
    """))
    joint = ET.SubElement(model, 'joint', name='lidar_joint', type='fixed')
    ET.SubElement(joint, 'parent').text = 'base_link'
    ET.SubElement(joint, 'child').text = 'link'
    dest = models / 'x500_lidar_2d'
    dest.mkdir(exist_ok=True)
    tree.write(dest / 'model.sdf', encoding='utf-8', xml_declaration=True)
    (dest / 'model.config').write_text('''<?xml version="1.0"?>
<model><name>x500_lidar_2d</name><version>1.0</version>
<sdf version="1.8">model.sdf</sdf><description>GarudaNEX Fortress x500</description></model>
''')
    airframes = px4 / 'ROMFS/px4fmu_common/init.d-posix/airframes'
    airframe = (airframes / '4001_gz_x500').read_text()
    airframe = airframe.replace('@name Gazebo x500', '@name GarudaNEX Fortress x500 LiDAR')
    airframe = airframe.replace('PX4_SIM_MODEL:=x500}', 'PX4_SIM_MODEL:=x500_lidar_2d}')
    (airframes / '4013_gz_x500_lidar_2d').write_text(airframe)
    cmake = airframes / 'CMakeLists.txt'
    text = cmake.read_text()
    if '4013_gz_x500_lidar_2d' not in text:
        cmake.write_text(text.replace('4001_gz_x500', '4001_gz_x500\n\t4013_gz_x500_lidar_2d'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('px4', type=Path)
    prepare(parser.parse_args().px4.resolve())
