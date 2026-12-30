import json
import math
import os
from pathlib import Path
import subprocess
from collections import deque
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data as sensor
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from typhon_localization.registration import rays
from .tracks import project, Tracks


def stamp(m):
    return m.header.stamp.sec+m.header.stamp.nanosec*1e-9


class Detector(Node):
    def __init__(self):
        super().__init__('airmouse_detector')
        self.dest = Path(os.environ['SAR_RUN'])
        (self.dest/'evidence').mkdir(exist_ok=True)
        self.history = deque(maxlen=15)
        self.scans = deque(maxlen=15)
        self.tracks = Tracks()
        self.image = None
        self.create_subscription(Odometry, '/odom', self.history.append, sensor)
        self.create_subscription(LaserScan, '/scan', self.scans.append, sensor)
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/airmouse/camera/image', self.receive, latest)
        self.out = self.create_publisher(String, '/sar/people', 2)
        self.preview = self.create_publisher(Image, '/sar/preview', 1)
        self.worker = subprocess.Popen([os.environ['SAR_PYTHON'], str(Path(__file__).with_name('worker.py')),
                                        os.environ['SAR_WEIGHTS']], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.create_timer(.15, self.detect)

    def receive(self, msg):
        if msg.width==640 and msg.height==480 and msg.encoding in ('rgb8','bgr8'):
            self.image = msg

    def detect(self):
        if not self.image or not self.history or not self.scans:
            return
        image, self.image = self.image, None
        ts = stamp(image)
        odom, scan = [min(seq,key=lambda m:abs(stamp(m)-ts)) for seq in (self.history,self.scans)]
        if max(abs(ts-stamp(odom)),abs(ts-stamp(scan)))>.16:
            return
        p = odom.pose.pose
        pose = (p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w))
        raw = np.frombuffer(image.data, np.uint8).reshape(480,image.step)[:,:1920].reshape(480,640,3)
        raw = np.ascontiguousarray(raw[:,:,::-1] if image.encoding=='rgb8' else raw)
        self.worker.stdin.write(raw.tobytes())
        self.worker.stdin.flush()
        boxes = json.loads(self.worker.stdout.readline())
        frame = raw.copy()
        obs = []
        for box in boxes:
            xy = project(box,rays(scan),pose)
            if xy is None or not (-.5075 < xy[0] < 14.4925 and .3048 < xy[1] < 15.3048):
                continue
            obs.append((xy,box[4]))
            x,y,r,b = map(int,box[:4])
            cv2.rectangle(frame,(x,y),(r,b),(50,225,90),2)
            cv2.putText(frame,f'person {box[4]:.0%}',(x,max(20,y-5)),0,.6,(50,225,90),2)
        for ident in self.tracks.update(obs):
            for suffix, img in [('.jpg',frame),('-raw.jpg',raw)]:
                if not cv2.imwrite(str(self.dest/'evidence'/(ident+suffix)),img):
                    raise IOError('Cannot save survivor evidence')
        record = json.dumps(dict(time=ts,people=self.tracks.report()))
        (self.dest/'detections.json').write_text(record)
        self.out.publish(String(data=record))
        self.preview.publish(Image(header=image.header, height=180,width=240,step=720,
            encoding='rgb8',data=cv2.resize(frame,(240,180))[:,:,::-1].tobytes()))


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    finally:
        node.worker.terminate()
        node.worker.wait()


if __name__ == '__main__':
    main()
