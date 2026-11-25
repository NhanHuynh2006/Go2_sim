#!/usr/bin/env python3
"""Generate voice_house.sdf: an open-plan flat whose furniture matches GoVoice's
location vocabulary (cửa, cửa sổ, bàn, ghế, bếp, chỗ sạc, góc phòng, phòng khách)."""
import sys

# usage: gen_voice_house.py unitree_go2_description/worlds/default.sdf > .../voice_house.sdf
HEADER = open(sys.argv[1]).read().split('<!-- Ground Plane -->')[0]
HEADER = HEADER.replace('<world name="default">', '<world name="voice_house">')

def box(name, x, y, z, sx, sy, sz, rgba, collide=True, yaw=0.0):
    r, g, b, a = rgba
    col = f"""
        <collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>""" if collide else ""
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose>
      <link name="link">{col}
        <visual name="v">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse></material>
        </visual>
      </link>
    </model>"""

WALL = (0.92, 0.90, 0.85, 1)
H, T = 1.0, 0.15          # low walls so the GUI camera sees inside
m = []
m.append(box('floor_wood', 0, 0, 0.001, 10, 8, 0.002, (0.80, 0.70, 0.55, 1), collide=False))
# outer walls; front door gap x in [-0.6, 0.6] on the south wall,
# window x in [1.5, 3.0] on the north wall
m.append(box('wall_south_w', -2.8, -4, H / 2, 4.4, T, H, WALL))
m.append(box('wall_south_e', 2.8, -4, H / 2, 4.4, T, H, WALL))
m.append(box('wall_north_w', -1.75, 4, H / 2, 6.5, T, H, WALL))
m.append(box('wall_north_e', 4.0, 4, H / 2, 2.0, T, H, WALL))
m.append(box('window', 2.25, 4, H / 2, 1.5, T, H, (0.55, 0.80, 1.0, 0.5)))
m.append(box('wall_west', -5, 0, H / 2, T, 8.15, H, WALL))
m.append(box('wall_east', 5, 0, H / 2, T, 8.15, H, WALL))
m.append(box('door_mat', 0, -3.6, 0.003, 1.2, 0.6, 0.004, (0.45, 0.25, 0.15, 1), collide=False))
# furniture against the walls, so straight lines between waypoints stay clear
m.append(box('table', -2.0, 3.25, 0.375, 1.4, 0.8, 0.75, (0.55, 0.33, 0.18, 1)))
m.append(box('chair', -0.6, 3.35, 0.225, 0.5, 0.5, 0.45, (0.30, 0.20, 0.12, 1)))
m.append(box('kitchen_counter', 4.6, 2.2, 0.45, 0.7, 2.4, 0.9, (0.75, 0.75, 0.78, 1)))
m.append(box('fridge', 4.6, 3.65, 0.9, 0.7, 0.5, 1.8, (0.95, 0.95, 0.95, 1)))
m.append(box('kitchen_tiles', 3.9, 2.3, 0.003, 2.0, 3.2, 0.004, (0.85, 0.85, 0.9, 1), collide=False))
m.append(box('sofa', 2.5, -3.5, 0.4, 2.0, 0.8, 0.8, (0.20, 0.35, 0.60, 1)))
m.append(box('rug', 2.5, -2.0, 0.003, 2.6, 1.8, 0.004, (0.70, 0.30, 0.30, 1), collide=False))
m.append(box('charger_pad', -4.55, 0.0, 0.004, 0.6, 0.8, 0.006, (0.10, 0.80, 0.30, 1), collide=False))
m.append(box('charger_post', -4.85, 0.0, 0.25, 0.15, 0.3, 0.5, (0.10, 0.60, 0.25, 1)))
m.append(box('plant', -4.6, 3.6, 0.4, 0.4, 0.4, 0.8, (0.15, 0.55, 0.20, 1)))
# CLUTTER giua nha: moi mon chan duong thang tu cho spawn (0, 0) toi 1 diem,
# de go_to buoc phai ne (va de so sanh co/khong ne vat can).
m.append(box('carton_box', 0.0, -1.7, 0.225, 0.6, 0.6, 0.45, (0.72, 0.55, 0.35, 1)))      # -> cua
m.append(box('armchair', -2.2, 0.0, 0.35, 0.8, 0.8, 0.7, (0.45, 0.25, 0.45, 1)))         # -> cho sac
m.append(box('plant_stand', 1.8, 1.2, 0.45, 0.45, 0.45, 0.9, (0.20, 0.45, 0.20, 1)))      # -> bep
m.append(box('coffee_table', 1.3, -1.0, 0.225, 1.0, 0.6, 0.45, (0.12, 0.12, 0.12, 1)))    # -> phong khach (DEN: 2 cai ban khac mau, de thu 'ban mau den')
m.append(box('toy_box', -2.2, -1.7, 0.2, 0.5, 0.5, 0.4, (0.90, 0.75, 0.20, 1)))           # -> goc phong
# VAT THAP 12 cm: LiDAR (cao ~0.36 m, tia thap nhat -15 do) chi thay no khi con xa
# hon ~0.9 m, toi gan thi mat hut; D435i chui xuong thi thay toi sat mat.
m.append(box('low_step', -3.0, -1.0, 0.06, 0.3, 1.0, 0.12, (0.85, 0.25, 0.20, 1)))

def cylinder(name, x, y, r, h, rgba):
    rr, g, b, a = rgba
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {h / 2} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
        <visual name="v">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <material><ambient>{rr} {g} {b} {a}</ambient><diffuse>{rr} {g} {b} {a}</diffuse></material>
        </visual>
      </link>
    </model>"""


# VAT CAN DONG: "nguoi" (tru 0.25 x 1.6 m) dung o goc tay-bac; movers.py dat lai vi tri
# 20 Hz qua gz set_pose de no di qua lai cat ngang duong robot (bai thu dyn:* cua eval_sim).
m.append(cylinder('person', -4.2, 2.6, 0.22, 1.6, (0.95, 0.55, 0.45, 1)))
# them 2 nguoi cho bai "dam dong" (movers.Crowd — Social Force Model); dung ngoai nha
m.append(cylinder('person2', 20.0, 20.0, 0.22, 1.7, (0.35, 0.45, 0.85, 1)))
m.append(cylinder('person3', 22.0, 20.0, 0.20, 1.5, (0.55, 0.80, 0.40, 1)))

GROUND = """
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.5 0.6 0.5 1</ambient><diffuse>0.5 0.6 0.5 1</diffuse></material>
        </visual>
      </link>
    </model>"""

print(HEADER + '<!-- Ground Plane -->' + GROUND + ''.join(m) + '\n  </world>\n</sdf>')
