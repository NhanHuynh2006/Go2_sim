#!/usr/bin/env python3
"""Generate voice_office.sdf: a 30 x 20 m office + warehouse, dense with clutter, for
testing GoVoice's local planner (MPPI / DWA / pure pursuit) and crowd avoidance.

    python3 tools/gen_voice_office.py unitree_go2_description/worlds/default.sdf \
        > unitree_go2_description/worlds/voice_office.sdf

Zones (x right, y up, spawn at (0, 0) facing +x):
  lobby (centre)        open, spawn area; staggered box field south of it
  west  x -15..-5       open office: desk clusters + chairs, pillars, cabinets, kitchen (NW)
  east  x   5..15       warehouse: shelf rows, staggered pallets in the aisles, cone slalom
                        down the central corridor, 3 moving carts (movers.py --carts)
  north x  -5..5        meeting room behind a door
  south x  -5..5        entrance hall: reception, benches, a 12 cm step
Internal walls have 1.2-1.6 m door gaps (narrow passages). 12 pedestrians (person,
person2..person12) are parked off-map; movers.Crowd walks them (Social Force).

Model names "<noun>__<k>" map to GoVoice object nouns (objects.py), so "đi tới cái kệ
hàng màu cam" works. Deterministic (seeded) so evaluations are repeatable.
"""
import math
import random
import sys

rng = random.Random(7)
HEADER = open(sys.argv[1]).read().split('<!-- Ground Plane -->')[0]
HEADER = HEADER.replace('<world name="default">', '<world name="voice_office">')

m = []
count = {}


def name_of(noun):
    count[noun] = count.get(noun, 0) + 1
    return f"{noun}__{count[noun]}"


def box(name, x, y, z, sx, sy, sz, rgba, collide=True, yaw=0.0, static=True):
    r, g, b, a = rgba
    col = (f'\n        <collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box>'
           f'</geometry></collision>') if collide else ""
    m.append(f"""
    <model name="{name}">
      <static>{'true' if static else 'false'}</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}</pose>
      <link name="link">{col}
        <visual name="v">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse></material>
        </visual>
      </link>
    </model>""")


def obj(noun, x, y, sx, sy, sz, rgba, yaw=0.0):
    box(name_of(noun), x, y, sz / 2, sx, sy, sz, rgba, yaw=yaw)


def cylinder(name, x, y, r, h, rgba):
    rr, g, b, a = rgba
    m.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
        <visual name="v">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <material><ambient>{rr} {g} {b} {a}</ambient><diffuse>{rr} {g} {b} {a}</diffuse></material>
        </visual>
      </link>
    </model>""")


def wall(name, x0, y0, x1, y1, gaps=()):
    """Tuong thang (ngang hoac doc) tu (x0,y0) toi (x1,y1), chua khe cua `gaps`
    = [(tu, toi)] theo truc cua tuong."""
    horiz = abs(y1 - y0) < 1e-6
    a, b = (min(x0, x1), max(x0, x1)) if horiz else (min(y0, y1), max(y0, y1))
    cuts = [a] + [v for g in sorted(gaps) for v in g] + [b]
    for k in range(0, len(cuts), 2):
        s, e = cuts[k], cuts[k + 1]
        if e - s < 0.05:
            continue
        c, L = (s + e) / 2, e - s
        if horiz:
            box(f"{name}_{k // 2}", c, y0, H / 2, L, T, H, WALL)
        else:
            box(f"{name}_{k // 2}", x0, c, H / 2, T, L, H, WALL)


WALL = (0.92, 0.90, 0.85, 1)
H, T = 1.0, 0.15
BROWN, DARK, GREY, WHITE = (0.55, 0.33, 0.18, 1), (0.12, 0.12, 0.12, 1), (0.6, 0.6, 0.62, 1), (0.95, 0.95, 0.95, 1)
ORANGE, YELLOW, RED, BLUE = (1.0, 0.55, 0.10, 1), (0.95, 0.80, 0.20, 1), (0.85, 0.20, 0.20, 1), (0.20, 0.40, 0.85, 1)
GREEN, PURPLE, PINK, CARTON = (0.20, 0.65, 0.30, 1), (0.55, 0.30, 0.65, 1), (1.0, 0.5, 0.7, 1), (0.72, 0.55, 0.35, 1)

# ---------------------------------------------------------------- san + tuong
box('floor_office', -10, 0, 0.001, 10, 20, 0.002, (0.78, 0.74, 0.66, 1), collide=False)
box('floor_lobby', 0, 0, 0.001, 10, 20, 0.002, (0.80, 0.70, 0.55, 1), collide=False)
box('floor_warehouse', 10, 0, 0.001, 10, 20, 0.002, (0.62, 0.62, 0.60, 1), collide=False)
wall('wall_south', -15, -10, 15, -10, gaps=[(-1.0, 1.0)])          # cua chinh
wall('wall_north', -15, 10, 15, 10)
wall('wall_west', -15, -10, -15, 10)
wall('wall_east', 15, -10, 15, 10)
wall('part_west', -5, -10, -5, 10, gaps=[(-0.8, 0.8), (6.0, 7.4), (-7.6, -6.2)])
wall('part_east', 5, -10, 5, 10, gaps=[(-1.2, 1.2), (-7.4, -6.0), (6.2, 7.6)])
wall('part_meeting', -5, 5, 5, 5, gaps=[(-0.7, 0.7)])              # phong hop (bac)
wall('part_hall', -5, -5, 5, -5, gaps=[(-2.6, -1.2), (1.2, 2.6)])  # sanh (nam): 2 cua
box('door_mat', 0, -9.5, 0.003, 2.0, 0.8, 0.004, (0.45, 0.25, 0.15, 1), collide=False)

# ---------------------------------------------------------------- sanh trung tam
# khoi SO LE giua sanh va sanh vao: hop + thung xep zic-zac, khe ~0.9-1.1 m
for row, yy in enumerate((-2.4, -3.5)):
    for k in range(5):
        xx = -3.2 + 1.6 * k + (0.8 if row % 2 else 0.0)
        if abs(xx) < 0.5 and row == 0:
            continue
        noun = "carton_box" if (k + row) % 2 else "toy_box"
        obj(noun, xx, yy, 0.5, 0.5, 0.45, CARTON if noun == "carton_box" else YELLOW)
obj("plant", -4.4, 4.4, 0.4, 0.4, 0.8, GREEN)
obj("plant", 4.4, 4.4, 0.4, 0.4, 0.8, GREEN)
obj("plant", 4.4, -4.4, 0.4, 0.4, 0.8, GREEN)
obj("armchair", -3.6, 1.8, 0.8, 0.8, 0.7, PURPLE)
obj("armchair", 3.4, 2.4, 0.8, 0.8, 0.7, PINK)
obj("coffee_table", 2.0, 2.6, 1.0, 0.6, 0.45, DARK)
obj("sofa", -2.6, 3.9, 2.0, 0.8, 0.8, BLUE)

# ---------------------------------------------------------------- sanh vao (nam)
obj("reception", 0.0, -6.6, 2.6, 0.7, 1.0, WHITE)
obj("bench", -3.4, -8.6, 1.6, 0.5, 0.45, BROWN)
obj("bench", 3.4, -8.6, 1.6, 0.5, 0.45, BROWN)
obj("low_step", -2.2, -7.8, 1.2, 0.3, 0.12, RED)                   # vat thap 12 cm
obj("plant", -4.4, -9.4, 0.4, 0.4, 0.8, GREEN)
obj("trash_bin", 1.6, -8.0, 0.4, 0.4, 0.6, GREY)
for xx, yy in ((-3.6, -6.4), (3.4, -6.0), (2.6, -9.2)):                # chau cay/thung rai rac
    obj("plant", xx, yy, 0.4, 0.4, 0.8, GREEN)

# ---------------------------------------------------------------- phong hop (bac)
obj("meeting_table", 0.0, 7.6, 3.2, 1.2, 0.75, BROWN)
for k in range(4):
    obj("chair", -1.2 + 0.8 * k, 6.6, 0.5, 0.5, 0.45, DARK)
    obj("chair", -1.2 + 0.8 * k, 8.6, 0.5, 0.5, 0.45, DARK)
obj("whiteboard", 0.0, 9.75, 2.4, 0.15, 1.2, WHITE)
obj("plant", 4.4, 9.4, 0.4, 0.4, 0.8, GREEN)

# ---------------------------------------------------------------- van phong (tay)
DESK_COLS = [(-13.0, ORANGE), (-10.4, WHITE), (-7.8, BLUE)]
for cx, col in DESK_COLS:
    for cy in (-7.6, -4.6, 2.2):
        for side in (-0.42, 0.42):                                     # cum 2 ban doi dien
            obj("desk", cx, cy + side, 1.6, 0.8, 0.75, col)
        for s in (-1, 1):                                              # ghe so le
            obj("chair", cx + rng.uniform(-0.5, 0.5), cy + s * 1.25, 0.5, 0.5, 0.45,
                DARK if s < 0 else GREY)
# loi di giua van phong: thung/ghe SO LE (phai lach trai-phai lien tuc)
for k, xx in enumerate((-13.8, -12.3, -10.9, -9.2, -7.6, -6.2)):
    yy = -1.4 if k % 2 else -0.1
    noun = ("carton_box", "chair", "trash_bin")[k % 3]
    obj(noun, xx, yy, 0.5, 0.5, 0.5, (CARTON, DARK, GREY)[k % 3])
for py in (-1.8, 4.6):
    obj("pillar", -10.4, py, 0.45, 0.45, 1.0, GREY)
for k in range(4):
    obj("cabinet", -14.6, -8.5 + 1.0 * k, 0.6, 0.9, 1.4, GREY)
obj("printer", -6.0, -9.2, 0.7, 0.6, 1.0, WHITE)
obj("water_cooler", -6.0, 3.8, 0.4, 0.4, 1.2, BLUE)
# bep (tay-bac)
obj("kitchen_counter", -12.0, 9.5, 4.0, 0.7, 0.9, GREY)
obj("fridge", -14.5, 8.0, 0.7, 0.7, 1.8, WHITE)
obj("table", -11.0, 7.2, 1.4, 0.8, 0.75, BROWN)
obj("chair", -11.0, 6.4, 0.5, 0.5, 0.45, BROWN)
obj("chair", -12.2, 7.2, 0.5, 0.5, 0.45, BROWN)
# cho sac (tuong tay)
box('charger_pad', -14.4, -2.4, 0.004, 0.6, 0.8, 0.006, (0.10, 0.80, 0.30, 1), collide=False)
obj("charger_post", -14.8, -2.4, 0.15, 0.3, 0.5, (0.10, 0.60, 0.25, 1))

# ---------------------------------------------------------------- kho hang (dong)
SHELF_X = (7.0, 9.6, 12.2)
SHELF_COL = [ORANGE, BLUE, YELLOW]
for i, sx in enumerate(SHELF_X):
    for (y0, y1) in ((-8.6, -2.6), (2.6, 8.6)):
        obj("shelf", sx, (y0 + y1) / 2, 0.6, y1 - y0, 1.6, SHELF_COL[i])
# pallet SO LE trong cac loi di (chan nua loi, phai len lach)
for i, ax in enumerate((8.3, 10.9, 13.6)):
    for k, ay in enumerate((-7.2, -4.6, 4.0, 6.8)):
        off = 0.35 if (i + k) % 2 else -0.35
        obj("pallet", ax + off, ay, 0.8, 0.8, 0.35, CARTON)
# hanh lang giua kho: SLALOM coc giao thong (so le +-0.55 m, cach 1.4 m)
for k in range(6):
    cylinder(name_of("traffic_cone"), 6.4 + 1.4 * k, 0.55 if k % 2 else -0.55, 0.16, 0.6,
             (1.0, 0.45, 0.05, 1))
obj("carton_box", 14.2, -1.0, 0.6, 0.6, 0.6, CARTON)
obj("carton_box", 14.2, 1.2, 0.6, 0.6, 0.9, CARTON)

# ---------------------------------------------------------------- vat DONG
# xe day hang chay qua lai trong loi kho (movers.py --carts / eval_sim): dong (static=false
# khong can - set_pose dich chuyen ca model tinh)
for k, (cx, cy) in enumerate(((8.3, -5.9), (10.9, 5.4), (13.6, -5.9))):
    box(f"cart__{k + 1}", cx, cy, 0.45, 0.6, 0.9, 0.9, (0.25, 0.30, 0.35, 1))
# 12 nguoi dung ngoai ban do; movers.Crowd dat vao (Social Force)
COLORS = [(0.95, 0.55, 0.45, 1), (0.35, 0.45, 0.85, 1), (0.55, 0.80, 0.40, 1), (0.9, 0.8, 0.3, 1)]
for k in range(12):
    nm = "person" if k == 0 else f"person{k + 1}"
    cylinder(nm, 30.0 + 2 * k, 30.0, 0.22, 1.6 + 0.05 * (k % 3), COLORS[k % 4])

GROUND = """
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.5 0.6 0.5 1</ambient><diffuse>0.5 0.6 0.5 1</diffuse></material>
        </visual>
      </link>
    </model>"""

print(HEADER + '<!-- Ground Plane -->' + GROUND + ''.join(m) + '\n  </world>\n</sdf>')
print(f"<!-- {sum(count.values())} do vat, {len(m)} model -->", file=sys.stderr)
