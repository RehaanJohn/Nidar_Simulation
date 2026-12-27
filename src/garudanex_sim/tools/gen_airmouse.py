#!/usr/bin/env python3
"""Generate the AirMouse Fortress world with a repeatable survivor seed."""
import argparse
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

WORLD = Path(__file__).resolve().parents[1] / 'worlds' / 'nidar_airmouse.sdf'
HALF = 7.5
HEIGHT = 2.4384  # 8 ft clear below the net
WALL = 0.005
PAD = 0.6096  # 2 ft
ENTRY_X = -6.9925

# Figure 2 traced from the northwest corner in metres. Each tuple gives
# (fixed coordinate, start, end). Offsets allow for panel thickness and
# stagger two pairs of opposing tips to keep the openings at least 1 m.
VERTICAL = [
    (0.0025, 0.0025, 14.9975),
    (1.0075, 2.11, 3.0175), (1.0075, 5.0275, 5.995), (1.0075, 7.0, 7.9675), (1.0075, 10.9825, 12.9875), (1.0075, 13.9925, 14.9975),
    (1.995, 1.0075, 1.90), (2.0125, 7.0325, 7.9675), (2.0125, 12.0, 13.9925),
    (3.0, 0.0025, 1.0075), (2.9375, 4.0225, 5.0275), (3.0175, 6.0325, 6.9625), (3.0, 7.9675, 9.9775), (3.0175, 12.9875, 13.9925),
    (3.9425, 3.0175, 3.9475), (4.0175, 7.9675, 11.9825),
    (4.9475, 2.0125, 4.9525), (5.0225, 7.20, 9.9775), (5.0225, 12.0, 12.9875),
    (5.9525, 4.0225, 6.80), (6.0275, 8.0, 8.9675), (6.0275, 9.9725, 11.9825), (6.0, 13.9925, 14.9975),
    (6.9575, 3.0175, 4.0), (6.9975, 6.01, 6.995), (7.0325, 9.005, 9.9725),
    (7.9625, 2.0125, 2.995), (8.0375, 10.01, 10.9775),
    (8.9675, 1.0075, 1.99), (8.9675, 5.005, 6.01), (9.0425, 8.02, 9.9725), (8.9675, 10.9775, 12.9875),
    (9.9725, 1.0075, 1.99), (9.9725, 4.0, 6.0), (10.0475, 7.015, 7.9625), (9.9725, 10.9775, 12.9875),
    (10.9775, 1.0075, 2.995), (10.9775, 5.005, 6.0), (10.9775, 8.9675, 12.9875),
    (11.9825, 0.0025, 1.99), (11.9825, 4.0, 5.9525), (11.995, 7.9625, 10.0), (11.9825, 13.01, 13.9925),
    (12.9875, 1.0075, 1.99), (12.9875, 6.0, 6.9575), (13.0, 7.99, 10.0), (12.9875, 12.01, 14.9975),
    (13.9925, 1.0075, 4.995), (13.9925, 7.005, 7.99), (13.9925, 10.0, 11.005), (13.9925, 12.01, 13.9925),
    (14.9975, 0.0025, 14.9975),
]
HORIZONTAL = [
    (0.0025, 0.0025, 14.9975),
    (1.0075, 1.0075, 1.995), (1.0075, 3.0, 8.9675),
    (2.0125, 3.0, 6.9575), (1.99, 8.9675, 9.9725), (1.99, 11.9825, 12.9875),
    (3.0175, 1.0075, 3.9425), (3.0175, 6.0, 6.9575), (2.995, 7.9625, 13.9925),
    (4.0225, 0.0025, 1.9325), (4.0225, 4.9475, 5.9525), (4.0, 6.9575, 11.9825),
    (5.0275, 1.0075, 2.9375), (4.9525, 4.0, 4.9475), (5.005, 5.9525, 8.9675),
    (5.9575, 4.0225, 5.9525), (6.01, 8.0025, 8.9675), (6.0, 9.9725, 10.9775), (6.0, 12.9875, 14.9975),
    (6.9625, 3.0175, 4.0), (7.015, 9.0025, 10.0475), (6.9575, 12.0, 12.9875),
    (7.9675, 2.0125, 4.0175), (8.0, 6.0275, 7.0), (7.9625, 10.0475, 11.995), (7.99, 13.0, 13.9925),
    (8.9725, 0.0025, 1.995), (8.9675, 5.0225, 6.0275), (9.005, 7.0325, 9.0425), (8.9675, 10.0475, 10.9775), (8.995, 14.005, 14.9975),
    (9.9775, 1.0075, 3.0), (9.9725, 6.0275, 7.0325), (9.9725, 9.0425, 10.9775), (10.0, 13.0, 13.9925),
    (10.9825, 1.0075, 6.0275), (10.9775, 7.0325, 9.9725), (11.005, 10.9775, 13.9925),
    (11.9825, 6.0275, 7.9625), (12.01, 12.9875, 13.9925),
    (12.9875, 0.0025, 1.0075), (12.9875, 3.0175, 5.9975), (12.9875, 8.0025, 8.9675),
    (13.9925, 1.0075, 2.0125), (13.9925, 4.0225, 6.0), (13.9925, 7.005, 10.9775),
    (14.9975, 1.0075, 14.9975),
]
ROOMS = [(3.015, 11.985), (7.0, 12.99), (11.985, 12.0075), (2.01, 6.03), (8.0, 7.0125), (12.99, 4.9975)]
WALL_COLOR = '0.70 0.76 0.81 1'
TRIM_COLOR = '0.26 0.41 0.53 1'
ACTOR = 'file://stand.dae'


def element(parent, tag, value=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if value is not None:
        node.text = str(value)
    return node


def numbers(*values):
    return ' '.join(f'{value:.5f}'.rstrip('0').rstrip('.') for value in values)


def box(link, name, center, size, color=None, collision=True):
    for kind in ('collision', 'visual'):
        if (kind == 'collision' and not collision) or (kind == 'visual' and color is None):
            continue
        item = element(link, kind, name=f'{name}_collision' if kind == 'collision' else name)
        element(item, 'pose', numbers(*center, 0, 0, 0))
        geometry = element(element(item, 'geometry'), 'box')
        element(geometry, 'size', numbers(*size))
        if kind == 'visual':
            material = element(item, 'material')
            element(material, 'ambient', color)
            element(material, 'diffuse', color)


def add_survivor(world, name, x, y, yaw):
    actor = element(world, 'actor', name=name)
    # The Collada skeleton's origin is at the hips. Script waypoints place it
    # in world coordinates, with a fixed heading and no ground translation.
    actor_pose = numbers(x, y, 0.95, 0, 0, yaw)
    skin = element(actor, 'skin')
    element(skin, 'filename', ACTOR)
    element(skin, 'scale', 1)
    animation = element(actor, 'animation', name='standing')
    element(animation, 'filename', ACTOR)
    script = element(actor, 'script')
    element(script, 'loop', 'true')
    element(script, 'auto_start', 'true')
    trajectory = element(script, 'trajectory', id='0', type='standing')
    for time in (0, 8):
        waypoint = element(trajectory, 'waypoint')
        element(waypoint, 'time', time)
        element(waypoint, 'pose', actor_pose)

    model = element(world, 'model', name=f'{name}_collision')
    element(model, 'static', 'true')
    element(model, 'pose', numbers(x, y, 0, 0, 0, yaw))
    link = element(model, 'link', name='body')
    collision = element(link, 'collision', name='body')
    element(collision, 'pose', '0 0 0.84 0 0 0')
    cylinder = element(element(collision, 'geometry'), 'cylinder')
    element(cylinder, 'radius', 0.24)
    element(cylinder, 'length', 1.68)


def build(seed):
    # Reuse the existing Fortress physics and PX4 environment systems.
    sdf = ET.parse(WORLD.with_name('garudanex_facility.sdf')).getroot()
    world = sdf.find('world')
    world.set('name', WORLD.stem)
    for model in world.findall('model'):
        if model.get('name') != 'ground_plane':
            world.remove(model)

    arena = element(world, 'model', name='airmouse_arena')
    element(arena, 'static', 'true')
    link = element(arena, 'link', name='architecture')
    for index, (x, top, bottom) in enumerate(VERTICAL):
        box(link, f'vertical_{index}', (x - HALF, HALF - (top + bottom) / 2, HEIGHT / 2),
            (WALL, bottom - top + WALL, HEIGHT), WALL_COLOR)
    for index, (y, left, right) in enumerate(HORIZONTAL):
        box(link, f'horizontal_{index}', ((left + right) / 2 - HALF, HALF - y, HEIGHT / 2),
            (right - left + WALL, WALL, HEIGHT), WALL_COLOR)

    # Collision keeps the aircraft inside. Thin cords show the net in the camera.
    box(link, 'roof_net', (0, 0, HEIGHT + 0.01), (15, 15, 0.02))
    for index in range(31):
        offset = (index - 15) * 0.498
        box(link, f'net_x_{index}', (0, offset, HEIGHT + 0.01), (15, 0.008, 0.008),
            TRIM_COLOR, collision=False)
        box(link, f'net_y_{index}', (offset, 0, HEIGHT + 0.01), (0.008, 15, 0.008),
            TRIM_COLOR, collision=False)
    box(link, 'launch_and_exit_pad', (ENTRY_X, -HALF - PAD / 2, 0.002),
        (PAD, PAD, 0.004), '0.22 0.62 0.29 1', collision=False)
    box(link, 'entry_threshold', (ENTRY_X, -HALF, 0.002), (1, 0.06, 0.004),
        '0.80 0.68 0.23 1', collision=False)

    # S1 sits farther inside its room to clear the only route from the pad.
    markers = [(0.02, 0.48), (0.50, -0.58), (-0.58, -0.48),
               (0.50, 0.48), (-0.38, 0.32), (0.30, -0.42)]
    rng = random.Random(seed)
    for index, ((col, row), (dx, dy)) in enumerate(zip(ROOMS, markers), start=1):
        x, y = col - HALF, HALF - row
        box(link, f'room_{index}_floor', (x, y, 0.001), (2, 2, 0.002),
            '0.65 0.85 0.57 1', collision=False)
        if seed is not None:
            dx += rng.uniform(-0.06, 0.06)
            dy += rng.uniform(-0.06, 0.06)
        add_survivor(world, f'survivor_{index:02}', x + dx, y + dy, math.atan2(-dy, -dx))
    return sdf


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, help="Randomize positions inside the six marked rooms")
    args = parser.parse_args()
    root = build(args.seed)
    if args.seed is not None:
        root.insert(0, ET.Comment(f' Generated by gen_airmouse.py with seed {args.seed} '))
    ET.indent(root)
    ET.ElementTree(root).write(WORLD, encoding='utf-8', xml_declaration=True)
