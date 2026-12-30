"""Verify actual fusion on this run's SITL instance before mission entry."""
import os
from pathlib import Path
import subprocess


def listen(topic):
    instance = os.environ['SAR_INSTANCE']
    if instance not in ('8', '9'):
        raise ValueError('unexpected instance')
    exe = Path(os.environ['SAR_BUILD'])/'bin/px4-listener'
    text = subprocess.check_output([str(exe), '--instance', instance, topic],
                                   timeout=3, text=True)
    return dict(line.strip().split(': ', 1) for line in text.splitlines() if ': ' in line)


def check():
    state = listen('estimator_status_flags')
    for k, expected in [('cs_gps', 'False'), ('cs_gps_hgt', 'False'), ('cs_ev_pos', 'True')]:
        if state.get(k) != expected:
            raise RuntimeError(f'{k} expected {expected}, got {state.get(k)}')
    print('SITL estimator verified: external XY, no GPS fusion')


if __name__ == '__main__':
    check()
