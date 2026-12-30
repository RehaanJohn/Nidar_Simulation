"""Offline ULog evaluation. No Gazebo truth is supplied to the flight process."""
import argparse
import xml.etree.ElementTree as ET
from scipy.optimize import linear_sum_assignment
import json
from pathlib import Path
import numpy as np


def score_people(run, people):
    """One-to-one scoring against simulator poses after a flight, never onboard."""
    models = ET.parse(run/'nidar_airmouse.sdf').findall('.//model')
    truth = [list(map(float, m.findtext('pose').split()[:2])) for m in models
             if m.get('name','').startswith('survivor_') and m.get('name').endswith('_collision')]
    if len(truth) != 6:
        raise ValueError('Expected six simulated people')
    confirmed = [p for p in people if p['id']]
    positions = np.array([p['xy'] for p in confirmed]).reshape(-1,2)
    errors = np.linalg.norm(positions[:,None,:]-(np.array(truth)+[6.9925,7.8048]),axis=2)
    rows, cols = linear_sum_assignment(np.where(errors<=.75,errors,100.))
    matched = int((errors[rows,cols]<=.75).sum())
    evidence = sum(all((run/'evidence'/(p['id']+suffix)).is_file()
                       for suffix in ('.jpg','-raw.jpg')) for p in confirmed)
    return dict(confirmed=len(confirmed), matched=matched, unmatched=len(confirmed)-matched,
                evidence_pairs=evidence)


def evaluate(path):
    from pyulog import ULog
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
    side = y > .3048
    changes = np.diff(side.astype(int))[airborne[1:] & airborne[:-1] & (abs(x[1:]+.0025)<.5)]
    envelope = ((x>=-.5075)&(x<=14.4925)&(y>=.3048)&(y<=15.3048)) | (
        (x>=-.5025)&(x<=.4975)&(y>=-.3048)&(y<=.3048))
    report = dict(gate_entries=int(sum(changes==1)),gate_exits=int(sum(changes==-1)),
                outside_samples=int(sum(~envelope & airborne)),log=path.name, duration_s=float(t[-1]-t[0])/1e6,
                gps_free=bool(active.any() and not (flags['cs_gps'][active].any() or flags['cs_gps_hgt'][active].any())),
                external_xy=bool(active.any() and flags['cs_ev_pos'][active].all()),
                max_inside_m=float(y.max()-.3048),
                gate_offset_m=float(abs(x[crossing]).max()) if crossing.any() else None,
                peak_accel=float(a[cruise].max()) if cruise.any() else None,
                pad_error_m=float(np.hypot(x[-1],y[-1])),
                disarmed=bool(status['arming_state'][-1]!=2 and z[-1]<.35))

    run = path.resolve().parents[2]
    if (run/'mission_summary.json').exists():
        summary = json.loads((run/'mission_summary.json').read_text())
        report.update(score_people(run,summary['people']))
        report.update(phase=summary['phase'],reason=summary['reason'])
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('logs', type=Path, nargs='+')
    for path in parser.parse_args().logs:
        print(json.dumps(evaluate(path)))
