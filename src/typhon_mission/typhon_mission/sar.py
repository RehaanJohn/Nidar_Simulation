"""AirMouse SITL mission. All coordinates are estimates in the pad frame."""
import csv
import json
import math
import os
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import time
import numpy as np
import rclpy
from std_msgs.msg import String
from .fence import LEFT, RIGHT, TOP, GATE, allowed
from .flight import Flight, wrap
from .search import Search

ENTRY = np.array([0., 1.10])
BOUNDARY = [[.4975,GATE],[RIGHT,GATE],[RIGHT,TOP],[LEFT,TOP],[LEFT,GATE],[-.5025,GATE],
            [-.5025,-GATE],[.4975,-GATE],[.4975,GATE]]


def reserve(length):
    return 1.4*length/.14+35.


def retrace(outbound, xy):
    if not outbound:
        return []
    distances = np.linalg.norm(np.asarray(outbound)-xy,axis=1)
    nearest = int(distances.argmin())
    if distances[nearest]>.16:
        return []
    start = int(np.argmin(np.linalg.norm(np.asarray(outbound)-ENTRY,axis=1)))
    return outbound[start:nearest+1][::-1]+[ENTRY] if nearest>=start else []


class Rescue(Flight):
    def __init__(self, read_power):
        super().__init__()
        self.search = Search()
        self.route = []
        self.trail = []
        self.outbound = []
        self.inspected = []
        self.camera_wait = None
        self.people = []
        self.reason = 'searching'
        self.last_image = self.last_report = self.last_observation = -100.
        self.last_power = self.checked = -100.
        self.remaining = None
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.read_power = read_power
        self.future = None
        self.distance = 0.
        self.reserve = reserve(0.)
        self.attempts = 0
        self.last_plan = -100.
        self.last_progress = 0.
        self.anchor = ENTRY.copy()
        self.out = self.create_publisher(String,'/sar/status',2)
        self.create_subscription(String,'/sar/people',self.on_image,2)
        self.dest = Path(os.environ['SAR_RUN'])
        self.file = (self.dest/'trajectory.csv').open('w',newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['sim_s','phase','x','y','altitude','yaw','battery','reserve_s','nearest_m'])
        self.wall_start = time.monotonic()

    def on_image(self, msg):
        data = json.loads(msg.data)
        if data['time'] > self.last_image:
            self.last_image = data['time']
            self.people = data['people']
            for person in self.people:
                if person['id']:
                    centre = np.array(person['xy'])
                    self.search.people[person['id']] = centre
                    if any(np.linalg.norm(p-centre)<.60 for p in self.route):
                        self.route = []

    def record(self):
        t = self.now()
        if self.xy is None or self.points is None:
            return
        inside = allowed(*self.xy)
        confirmed = sum(bool(p['id']) for p in self.people)
        nearest = float(np.linalg.norm(self.points-self.xy,axis=1).min(initial=30.))
        self.csv.writerow([t,self.phase,*self.xy,self.z,self.yaw,self.remaining,self.reserve,nearest])
        self.file.flush()
        stride = max(1,math.ceil(len(self.trail)/1000))
        report = dict(frame='odom',phase=self.phase,elapsed=t-self.start if self.start else 0.,
                      remaining=self.remaining or 0.,reserve=self.reserve,
                      localization='LiDAR + IMU / GNSS off' if t-self.checked<10 else 'Fusion unverified',
                      fence_state='Inside' if inside else ('Gate / pad' if allowed(*self.xy, True) else 'Outside'),
                      people=self.people,confirmed=confirmed,boundary=BOUNDARY,
                      trail=[a.tolist() for a in self.trail[::stride]],
                      route=[a.tolist() for a in self.route[::4]],result_dir=str(self.dest),
                      outcome=('aborted' if self.phase=='ABORT' else 'in progress' if self.phase!='LANDED'
                               else 'complete' if confirmed==6 and self.reason=='six confirmed' else 'partial'),
                      reason=self.reason,distance=self.distance)
        text = json.dumps(report,allow_nan=False)
        self.out.publish(String(data=text))
        pending = self.dest/'summary.tmp'
        pending.write_text(text)
        pending.replace(self.dest/'mission_summary.json')

    def tick(self):
        t = self.now()
        if self.future and self.future.done():
            try:
                self.remaining = self.future.result()
                if self.start:
                    # PX4's simulated voltage estimator can stay at 100% for
                    # several minutes. Also budget against the configured drain.
                    self.remaining = min(self.remaining, max(0., 1-(t-self.start)/1200.))
                self.checked = t
            except Exception as exc:
                self.get_logger().error(str(exc))
            self.future = None
        if self.future is None and t-self.last_power>3:
            self.last_power = t
            self.future = self.pool.submit(self.read_power)
        if self.phase == 'WAIT':
            if time.monotonic()-self.wall_start>45:
                raise RuntimeError('Waiting for valid pose, estimator, battery or detector timed out')
            if self.remaining is None or self.remaining<.35 or t-self.last_image>2 or t-self.checked>6:
                return
        if self.phase not in ('WAIT','LAND') and t-self.checked>10:
            self.reason = 'lost fusion verification'
            self.phase_to('ABORT')
            self.done = True
        super().tick()
        if self.phase=='ABORT' and self.reason=='searching':
            self.reason = 'flight safety abort'
        if self.done or t-self.last_report>.4:
            self.last_report = t
            self.record()

    def return_home(self, reason):
        self.reason = reason
        self.route = []
        self.attempts = 0
        self.outbound = [p for p in self.trail if allowed(*p)]
        self.phase_to('RETURN')
        self.last_progress = self.now()

    def mission(self):
        t = self.now()
        if not self.trail or np.linalg.norm(self.trail[-1]-self.xy)>.08:
            if self.trail:
                self.distance += np.linalg.norm(self.trail[-1]-self.xy)
            self.trail.append(self.xy.copy())
        if t-self.last_observation>.19:
            self.search.observe(self.xy,self.points)
            self.last_observation = t
        if (self.dest/'return.request').exists():
            self.reason = 'operator return'
            if self.phase in ('ENTER','HOVER'):
                self.phase_to('EXIT')
            elif self.phase in ('SEARCH','INSPECT'):
                self.return_home(self.reason)
        if self.phase == 'HOVER':
            self.phase_to('ENTER')
        if self.phase in ('ENTER','EXIT'):
            enter = self.phase=='ENTER'
            if self.move(ENTRY if enter else [0.,0.],.14,True,math.pi/2)<.045:
                self.phase_to('SEARCH' if enter else 'LAND')
                self.last_progress = t
            elif t-self.since>25:
                if enter:
                    self.reason = 'entrance blocked'
                    self.phase_to('EXIT')
                else:
                    self.phase_to('LAND')
            return
        if not allowed(*self.xy):
            self.reason = 'boundary deviation'
            self.phase_to('LAND')
            return
        returning = self.phase=='RETURN'
        self.reserve = reserve(self.distance)
        if not returning:
            if sum(bool(p['id']) for p in self.people)>=6:
                self.return_home('six confirmed')
                return
            if (self.remaining-.20)*1200 < self.reserve:
                self.return_home('battery reserve')
                return
            if t-self.last_image > 1.:
                self.v[:] = 0
                self.yaw_rate = 0.
                self.last_progress = t
                if self.camera_wait is None:
                    self.camera_wait = t
                if t-self.camera_wait > 5.:
                    self.return_home('camera unavailable')
                return
            self.camera_wait = None
        if returning and np.linalg.norm(self.xy-ENTRY)<.09:
            self.phase_to('EXIT')
            return
        if self.phase=='INSPECT':
            self.v[:] = 0
            self.yaw_rate = .40
            if t-self.since>16:
                self.phase_to('SEARCH')
                self.last_progress = t
            return
        if np.linalg.norm(self.xy-self.anchor)>.12:
            self.anchor = self.xy.copy()
            self.last_progress = t
        if t-self.last_progress>7:
            if self.route and not returning:
                self.search.black.append(self.route[-1])
            self.route = []
            self.last_progress = t
            self.attempts += 1
            if self.attempts>3:
                if returning:
                    self.reason = 'return obstructed'
                    self.phase_to('LAND')
                else:
                    self.return_home('no progress')
                return
        if self.route and np.linalg.norm(self.route[-1]-self.xy)<.10:
            self.route = []
            self.attempts = 0
            if not returning and all(np.linalg.norm(self.xy-p)>.85 for p in self.inspected):
                self.inspected.append(self.xy.copy())
                self.phase_to('INSPECT')
                return
        if not self.route or (returning and t-self.last_plan>3):
            self.route = self.search.plan(self.xy,self.yaw,ENTRY if returning else None)
            self.last_plan = t
            if not self.route:
                self.v[:] = 0.
                if returning:
                    # Retrace validated breadcrumb segments if the grid disconnected.
                    # Never replay the return leg backwards on the next replan.
                    self.route = retrace(self.outbound,self.xy)
                    if not self.route:
                        self.phase_to('LAND')
                        return
                else:
                    self.return_home('reachable viewpoints exhausted')
                    return
        while len(self.route)>1 and np.linalg.norm(self.route[0]-self.xy)<.12:
            self.route.pop(0)
        target = self.route[0]
        delta = target-self.xy
        heading = math.atan2(delta[1],delta[0])
        speed = .20 if abs(wrap(heading-self.yaw))<.5 else .12
        self.move(target,speed,False,heading)


def main():
    from sar_check import check, listen
    def power():
        check()
        return float(listen('battery_status')['remaining'])
    rclpy.init()
    mission = Rescue(power)
    try:
        while rclpy.ok() and not mission.done:
            rclpy.spin_once(mission,timeout_sec=.25)
        if mission.phase != 'LANDED':
            raise SystemExit('Mission aborted')
    finally:
        mission.file.close()
        mission.search.save(mission.dest)
        mission.pool.shutdown()
        mission.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
