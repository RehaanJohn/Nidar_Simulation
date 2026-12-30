"""Launch-relative geometry for the 15 m AirMouse envelope. No interior map."""
import numpy as np

LEFT, RIGHT = -.5075, 14.4925
GATE, TOP = .3048, 15.3048
RADIUS = .386
CLEAR = .425
PAD = .3048


def allowed(x, y, transit=False, margin=CLEAR):
    if not np.isfinite([x, y]).all() or not LEFT+margin <= x <= RIGHT-margin:
        return False
    if GATE+margin <= y <= TOP-margin:
        return True
    if not transit or y < -PAD/2:
        return False
    # Clearance around the right gatepost, including the arc inside the arena.
    dy = max(0., y-GATE)
    return x <= .4975-np.sqrt(max(0., margin**2-dy**2))


def guard(position, request, velocity, points, transit):
    """Reject unsafe swept paths and throttle for measured stopping distance."""
    if not len(points) or not np.isfinite([position, request, velocity]).all():
        return np.zeros(2)
    speed = np.linalg.norm(request)
    if speed < 1e-5:
        return np.zeros(2)
    direction = request/speed
    # 250 ms tracking latency plus braking at 0.65 m/s².
    for limit in (.35, .20, .12, .07, .035):
        v = min(speed, limit)
        travel = velocity*.25 + direction*(.2*v + v*v/1.3)
        if any(not allowed(*(position+t*travel), transit) for t in (.25, .5, .75, 1.)):
            continue
        rel = points-position
        ahead = rel@travel
        near = rel-np.clip(ahead/max(1e-9,travel@travel),0,1)[:,None]*travel
        # A wall behind us must never prevent moving away from it.
        if np.any((ahead > 0) & ((near*near).sum(axis=1) < .407**2)):
            continue
        return v*direction
    return np.zeros(2)
