"""Offline detector evaluation only. Never imported by the flight stack."""
from pathlib import Path
import sys
import math
import xml.etree.ElementTree as ET
import time


def make(root, dest):
    from prepare_sar import sensor_world
    sensor_world(root/'src/typhon_sim/worlds/nidar_airmouse.sdf',dest/'fixture.sdf')
    doc = ET.parse(dest/'fixture.sdf')
    world = doc.find('world')
    for i, actor in enumerate(world.findall('actor')):
        x, y, _, _, _, yaw = map(float, actor.findtext('.//waypoint/pose').split())
        x += math.cos(yaw)*1.1
        y += math.sin(yaw)*1.1
        world.append(ET.fromstring(f"""
        <model name="fixture{i}"><static>true</static><pose>{x} {y} 1.5 0 0 {yaw+math.pi}</pose>
        <link name="camera"><sensor name="test" type="camera">
        <pose>0 0 0 0 0.18 0</pose><topic>/fixture{i}</topic>
        <always_on>true</always_on><update_rate>2</update_rate>
        <camera><visibility_mask>1</visibility_mask><horizontal_fov>1.57</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.08</near><far>20</far></clip></camera></sensor></link></model>"""))
    link = world.find("model[@name='fixture0']/link")
    link.append(ET.fromstring("""<sensor name="test_scan" type="gpu_lidar">
       <topic>/test_scan</topic><always_on>true</always_on><update_rate>5</update_rate>
       <ray><scan><horizontal><samples>21</samples><resolution>1</resolution>
       <min_angle>-0.1</min_angle><max_angle>0.1</max_angle></horizontal></scan>
       <range><min>0.1</min><max>5.0</max><resolution>0.005</resolution></range></ray></sensor>"""))
    doc.write(dest/'fixture.sdf')


def capture(dest):
    import rclpy
    import cv2
    import numpy as np
    from sensor_msgs.msg import Image
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    n = rclpy.create_node('fixture')
    from sensor_msgs.msg import LaserScan
    scans = []
    n.create_subscription(LaserScan, '/test_scan', scans.append, qos_profile_sensor_data)
    frames = {}
    for i in range(6):
        n.create_subscription(Image, f'/fixture{i}', lambda m, j=i: frames.update({j:m}),
                              qos_profile_sensor_data)
    end = time.monotonic()+40
    while time.monotonic()<end and (len(frames)<6 or not scans):
        rclpy.spin_once(n, timeout_sec=.5)
    for i, m in frames.items():
        cv2.imwrite(str(dest/f'view{i}.jpg'), np.frombuffer(m.data,np.uint8).reshape(480,640,3)[:,:,::-1])
    assert len(frames)==6
    print('centre beam', scans[-1].ranges[10])
    assert abs(scans[-1].ranges[10]-.86)<.02


def compare(dest, models):
    from ultralytics import YOLO
    for model in models:
        net = YOLO(model)
        scores = []
        for path in sorted(dest.glob('view*.jpg')):
            result = net.predict(str(path), verbose=False, device='cpu', classes=[0], conf=.05)[0]
            scores.append(round(max(result.boxes.conf.tolist(), default=0),3))
        print(model, scores, flush=True)


if __name__ == '__main__':
    dest = Path(sys.argv[2])
    if sys.argv[1]=='make':
        make(Path(__file__).resolve().parents[1],dest)
    elif sys.argv[1]=='capture':
        capture(dest)
    else:
        compare(dest,sys.argv[3:])
