#!/usr/bin/env python3
"""Generate test worlds for the Go2 sim: rough terrain and randomized variants.

    # a staircase + ramp + scattered obstacle course
    ./tools/make_worlds.py terrain -o unitree_go2_description/worlds/terrain.sdf

    # domain randomization: lighting, ground friction, obstacle layout
    ./tools/make_worlds.py random --seed 3 -o /tmp/random_3.sdf

    ros2 launch unitree_go2_sim unitree_go2_launch.py world:=/tmp/random_3.sdf

Why bother: a controller or a perception stack that only ever sees one flat,
evenly-lit world silently overfits to it. Running the same scenario across N
randomized worlds turns "it worked" into a success rate with a denominator.

The geographic datum is kept identical to default.sdf so GPS results stay
comparable across worlds.
"""

import argparse
import os
import random

LAT, LON, ELEV = 10.8506, 106.7718, 10.0

HEADER = """<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{name}">
    <!-- Same datum as default.sdf: GPS numbers stay comparable across worlds -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat}</latitude_deg>
      <longitude_deg>{lon}</longitude_deg>
      <elevation>{elev}</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <physics name="1ms" type="bullet-featherstone">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{diffuse} 1</diffuse>
      <specular>{specular} 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>{direction}</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <surface>
            <friction><ode>
              <mu>{mu}</mu>
              <mu2>{mu2}</mu2>
            </ode></friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material>
            <ambient>{ground} 1</ambient>
            <diffuse>{ground} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

FOOTER = """  </world>
</sdf>
"""

BOX = """
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material>
            <ambient>{colour} 1</ambient>
            <diffuse>{colour} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

CYLINDER = """
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
          <material>
            <ambient>{colour} 1</ambient>
            <diffuse>{colour} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def staircase(x0, y0, steps=8, rise=0.10, run=0.30, width=1.6, yaw=0.0):
    """A gentle staircase — 10 cm rise is about what a Go2 climbs comfortably."""
    out = []
    for i in range(steps):
        # Each step is a box resting on the ground, growing taller as we go up,
        # so no step floats and physics stays cheap.
        h = rise * (i + 1)
        out.append(BOX.format(
            name=f'stair_{i}', x=x0 + run * i, y=y0, z=h / 2.0, yaw=yaw,
            sx=run, sy=width, sz=h, colour='0.6 0.6 0.62'))
    # A landing at the top.
    out.append(BOX.format(
        name='stair_landing', x=x0 + run * steps + 0.6, y=y0,
        z=rise * steps / 2.0, yaw=yaw,
        sx=1.4, sy=width, sz=rise * steps, colour='0.55 0.55 0.58'))
    return out


def ramp(x0, y0, length=3.0, width=1.6, height=0.5, slices=10):
    """A ramp approximated by stacked slabs (SDF has no wedge primitive)."""
    out = []
    for i in range(slices):
        h = height * (i + 1) / slices
        out.append(BOX.format(
            name=f'ramp_{i}', x=x0 + (length / slices) * i, y=y0, z=h / 2.0, yaw=0.0,
            sx=length / slices, sy=width, sz=h, colour='0.5 0.45 0.4'))
    return out


def terrain_world():
    parts = [HEADER.format(name='terrain', lat=LAT, lon=LON, elev=ELEV,
                           diffuse='0.8 0.8 0.8', specular='0.2 0.2 0.2',
                           direction='-0.5 0.1 -0.9', mu=1.0, mu2=1.0,
                           ground='0.75 0.75 0.75')]
    parts += staircase(x0=6.0, y0=3.0)
    parts += ramp(x0=6.0, y0=-3.0)
    # A slalom of pillars and blocks to give the costmaps something to do.
    for i, (x, y) in enumerate([(3, 0), (5, 1.2), (7, -1.2), (9, 0.8), (11, -0.6)]):
        parts.append(CYLINDER.format(name=f'pillar_{i}', x=x, y=y, z=0.5,
                                     r=0.18, h=1.0, colour='0.8 0.3 0.2'))
    for i, (x, y, sx, sy, sz) in enumerate([
            (14, 2.0, 1.0, 1.0, 0.8), (14, -2.0, 1.2, 0.6, 1.2),
            (17, 0.0, 2.0, 0.4, 1.0)]):
        parts.append(BOX.format(name=f'block_{i}', x=x, y=y, z=sz / 2.0, yaw=0.0,
                                sx=sx, sy=sy, sz=sz, colour='0.3 0.5 0.75'))
    parts.append(FOOTER)
    return ''.join(parts)


def random_world(seed, n_obstacles=14, area=18.0, clear_radius=2.0):
    rng = random.Random(seed)
    brightness = rng.uniform(0.35, 1.0)
    parts = [HEADER.format(
        name=f'random_{seed}', lat=LAT, lon=LON, elev=ELEV,
        diffuse=f'{brightness:.2f} {brightness:.2f} {brightness * 0.98:.2f}',
        specular=f'{brightness * 0.25:.2f} {brightness * 0.25:.2f} {brightness * 0.25:.2f}',
        direction=f'{rng.uniform(-1, 1):.2f} {rng.uniform(-1, 1):.2f} '
                  f'{-rng.uniform(0.4, 1.0):.2f}',
        # Friction from wet tiles to dry asphalt.
        mu=round(rng.uniform(0.35, 1.2), 3), mu2=round(rng.uniform(0.35, 1.2), 3),
        ground=f'{rng.uniform(0.3, 0.9):.2f} {rng.uniform(0.3, 0.9):.2f} '
               f'{rng.uniform(0.3, 0.9):.2f}')]

    placed = 0
    while placed < n_obstacles:
        x = rng.uniform(-area / 2, area / 2)
        y = rng.uniform(-area / 2, area / 2)
        if (x * x + y * y) ** 0.5 < clear_radius:
            continue                      # keep the spawn point free
        colour = f'{rng.random():.2f} {rng.random():.2f} {rng.random():.2f}'
        if rng.random() < 0.5:
            sx, sy = rng.uniform(0.3, 1.5), rng.uniform(0.3, 1.5)
            sz = rng.uniform(0.4, 1.6)
            parts.append(BOX.format(name=f'obs_{placed}', x=x, y=y, z=sz / 2,
                                    yaw=rng.uniform(0, 3.14), sx=sx, sy=sy, sz=sz,
                                    colour=colour))
        else:
            h = rng.uniform(0.5, 1.8)
            parts.append(CYLINDER.format(name=f'obs_{placed}', x=x, y=y, z=h / 2,
                                         r=rng.uniform(0.1, 0.5), h=h, colour=colour))
        placed += 1

    parts.append(FOOTER)
    return ''.join(parts)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('kind', choices=['terrain', 'random'])
    ap.add_argument('-o', '--output', required=True)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--obstacles', type=int, default=14)
    args = ap.parse_args()

    sdf = terrain_world() if args.kind == 'terrain' else \
        random_world(args.seed, args.obstacles)
    parent = os.path.dirname(os.path.abspath(args.output))
    os.makedirs(parent, exist_ok=True)
    with open(args.output, 'w') as f:
        f.write(sdf)
    print(f'wrote {args.output} ({len(sdf)} bytes)')
    print('check it with:  gz sdf -k ' + args.output)


if __name__ == '__main__':
    main()
