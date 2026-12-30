"""Offline ULog evaluation. No Gazebo truth is supplied to the flight process."""
import argparse
import json
from pathlib import Path
import numpy as np
from pyulog import ULog


def evaluate(path):
    topics = ['vehicle_local_position_groundtruth', 'vehicle_status',
              'estimator_status_flags', 'sensor_combined']
    log = ULog(str(path), topics)
    pos, status, flags, imu = [log.get_dataset(n).data for n in topics]
    t = status['timestamp'][status['arming_state']==2]
    if not len(t):
        raise ValueError('No armed samples')
    def flying(d):
        return (d['timestamp']>=t[0]) & (d['timestamp']<=t[-1])
    x, y, z = pos['y']+6.9925, pos['x']+7.8048, -pos['z']
    airborne = (z>.4) & flying(pos)
    crossing = airborne & (np.abs(y-.3048)<.04)
    active = flying(flags)
    a = np.linalg.norm([imu[f'accelerometer_m_s2[{i}]'] for i in range(3)],axis=0)
    cruise = np.interp(imu['timestamp'], pos['timestamp'],z)>.45
    return dict(log=path.name, duration_s=float(t[-1]-t[0])/1e6,
                gps_free=bool(active.any() and not (flags['cs_gps'][active].any() or flags['cs_gps_hgt'][active].any())),
                external_xy=bool(active.any() and flags['cs_ev_pos'][active].all()),
                max_inside_m=float(y.max()-.3048),
                gate_offset_m=float(abs(x[crossing]).max()) if crossing.any() else None,
                peak_accel=float(a[cruise].max()) if cruise.any() else None,
                pad_error_m=float(np.hypot(x[-1],y[-1])),
                disarmed=bool(status['arming_state'][-1]!=2 and z[-1]<.35))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('logs', type=Path, nargs='+')
    for path in parser.parse_args().logs:
        print(json.dumps(evaluate(path)))
