#!/usr/bin/env python3
"""Membuat worlds/pj1_world.sdf (lapangan 5x5 m + bola pingpong + kotak target).
Jalankan:  python3 tools/make_world.py   (dari folder pj1_gazebo)"""
import importlib.util
import pathlib

here = pathlib.Path(__file__).resolve()
layout_path = here.parents[2] / 'pj1_control' / 'pj1_control' / 'field_layout.py'
spec = importlib.util.spec_from_file_location('field_layout', layout_path)
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)

RED = (0.85, 0.0, 0.0)
GREEN = (0.0, 0.70, 0.0)
BLUE = (0.0, 0.0, 0.85)
GREY = (0.85, 0.85, 0.85)
WALL = (0.30, 0.30, 0.30)


def mat(c):
    r, g, b = c
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0 0 0 1</specular></material>')


def ball(name, x, y, c):
    return f'''
    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {L.BALL_R} 0 0 0</pose>
      <link name="l">
        <collision name="c"><geometry><sphere><radius>{L.BALL_R}</radius></sphere></geometry></collision>
        <visual name="v"><geometry><sphere><radius>{L.BALL_R}</radius></sphere></geometry>{mat(c)}</visual>
      </link></model>'''


def flat_box(name, x, y, sx, sy, c):
    return f'''
    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} 0.001 0 0 0</pose>
      <link name="l">
        <visual name="v"><geometry><box><size>{sx} {sy} 0.002</size></box></geometry>{mat(c)}</visual>
      </link></model>'''


def wall(name, x, y, sx, sy):
    return f'''
    <model name="{name}"><static>true</static><pose>{x} {y} 0.05 0 0 0</pose>
      <link name="l">
        <collision name="c"><geometry><box><size>{sx} {sy} 0.1</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} 0.1</size></box></geometry>{mat(WALL)}</visual>
      </link></model>'''


reds, greens = L.balls()
h = L.FIELD / 2.0
t = 0.05
parts = []
for i, (x, y) in enumerate(reds):
    parts.append(ball(f'bola_merah_{i}', x, y, RED))
for i, (x, y) in enumerate(greens):
    parts.append(ball(f'bola_hijau_{i}', x, y, GREEN))
parts.append(flat_box('kotak_biru', L.BOX_BLUE[0], L.BOX_BLUE[1], *L.BOX_SIZE, BLUE))
parts.append(flat_box('kotak_hijau', L.BOX_GREEN[0], L.BOX_GREEN[1], *L.BOX_SIZE, GREEN))
parts.append(flat_box('start_biru', L.START_PAD[0], L.START_PAD[1], *L.START_PAD_SIZE, BLUE))
parts.append(wall('dinding_utara', 0, h + t / 2, L.FIELD + 2 * t, t))
parts.append(wall('dinding_selatan', 0, -h - t / 2, L.FIELD + 2 * t, t))
parts.append(wall('dinding_timur', h + t / 2, 0, t, L.FIELD))
parts.append(wall('dinding_barat', -h - t / 2, 0, t, L.FIELD))

sdf = f'''<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="pj1_world">
    <physics name="step" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.7 0.7 0.7 1</ambient>
      <background>0.85 0.85 0.9 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.6 0.6 0.6 1</diffuse>
      <specular>0 0 0 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>

    <model name="lapangan_3x3"><static>true</static>
      <link name="l">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{L.FIELD} {L.FIELD}</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>{L.FIELD} {L.FIELD}</size></plane></geometry>{mat(GREY)}</visual>
      </link>
    </model>
{''.join(parts)}
  </world>
</sdf>
'''
out = here.parents[1] / 'worlds' / 'pj1_world.sdf'
out.write_text(sdf)
print('World ditulis ke', out, '| bola merah:', len(reds), '| bola hijau:', len(greens))
