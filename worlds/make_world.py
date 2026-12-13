#!/usr/bin/env python3
"""Generate neighborhood.sdf, a visual world for PX4 Gazebo SITL.

The stock PX4 `default` world is a featureless grey plane, which makes it hard
to judge altitude, motion and orientation. This world adds:

  * a green ground with a 10 m checkerboard around the home pad
  * two roads with dashed centre lines
  * a helipad with an H at the origin
  * coloured distance poles at 5/10/15/20 m along each axis
  * buildings, trees, fields and a pond for depth and parallax

All geometry is built from primitives, so no internet or external models are
needed. Run this script to (re)generate the .sdf next to it.
"""

import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "neighborhood.sdf")

# ---------------------------------------------------------------- helpers ----
def mat(rgb, spec=0.05):
    r, g, b = rgb
    return (f"<material><ambient>{r} {g} {b} 1</ambient>"
            f"<diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>{spec} {spec} {spec} 1</specular></material>")


def box(sx, sy, sz):
    return f"<box><size>{sx} {sy} {sz}</size></box>"


def cylinder(radius, length):
    return f"<cylinder><radius>{radius}</radius><length>{length}</length></cylinder>"


def sphere(radius):
    return f"<sphere><radius>{radius}</radius></sphere>"


def cone(radius, length):
    return f"<cone><radius>{radius}</radius><length>{length}</length></cone>"


def visual(name, geom, xyz, color, shadows=True, yaw=0.0, spec=0.05):
    x, y, z = xyz
    shadow = "" if shadows else "<cast_shadows>false</cast_shadows>"
    return (f'<visual name="{name}"><pose>{x} {y} {z} 0 0 {yaw}</pose>'
            f"{shadow}<geometry>{geom}</geometry>{mat(color, spec)}</visual>")


def collision(name, geom, xyz):
    x, y, z = xyz
    return (f'<collision name="{name}"><pose>{x} {y} {z} 0 0 0</pose>'
            f"<geometry>{geom}</geometry></collision>")


def static_model(name, x, y, visuals, collisions="", yaw=0.0):
    return (f'<model name="{name}"><static>true</static>'
            f"<pose>{x} {y} 0 0 0 {yaw}</pose>"
            f'<link name="link">{collisions}{visuals}</link></model>')


def building(name, x, y, w, d, h, body, roof, yaw=0.0):
    visuals = visual("body", box(w, d, h), (0, 0, h / 2), body, spec=0.08)
    visuals += visual("roof", box(w + 0.4, d + 0.4, 0.3), (0, 0, h + 0.15), roof)
    coll = collision("collision", box(w, d, h), (0, 0, h / 2))
    return static_model(name, x, y, visuals, coll, yaw)


def tree(name, x, y, kind="round", scale=1.0):
    trunk_h = 1.8 * scale
    trunk_r = 0.18 * scale
    visuals = visual("trunk", cylinder(trunk_r, trunk_h),
                     (0, 0, trunk_h / 2), (0.38, 0.26, 0.16))
    coll = collision("collision", cylinder(trunk_r, trunk_h),
                     (0, 0, trunk_h / 2))
    if kind == "pine":
        length = 2.8 * scale
        radius = 1.15 * scale
        visuals += visual("canopy", cone(radius, length),
                          (0, 0, trunk_h + length / 2 - 0.2),
                          (0.10, 0.32, 0.12))
    else:
        radius = 1.25 * scale
        visuals += visual("canopy", sphere(radius),
                          (0, 0, trunk_h + radius * 0.75),
                          (0.16, 0.42, 0.16))
    return static_model(name, x, y, visuals, coll)


def pole(name, x, y, color):
    visuals = visual("post", box(0.14, 0.14, 0.7), (0, 0, 0.35), color)
    visuals += visual("cap", box(0.14, 0.14, 0.7), (0, 0, 1.05),
                      (0.95, 0.95, 0.95))
    coll = collision("collision", box(0.16, 0.16, 1.4), (0, 0, 0.7))
    return static_model(name, x, y, visuals, coll)


def overlay(name, geom, xyz, color, yaw=0.0):
    """A flat, non-colliding ground overlay (no shadow casting)."""
    return static_model(name, 0, 0,
                        visual("visual", geom, xyz, color, shadows=False,
                               yaw=yaw))


# ---------------------------------------------------------------- world ------
parts = []
parts.append("""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <world name="neighborhood">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <sky>
        <clouds>
          <speed>10</speed>
        </clouds>
      </sky>
      <grid>false</grid>
      <ambient>0.50 0.50 0.50 1</ambient>
      <background>0.55 0.72 0.92 1</background>
      <shadows>true</shadows>
    </scene>""")

# Ground plane: green, with collision.
parts.append("""    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry>
          <surface>
            <friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
            <bounce/><contact/>
          </surface>
        </collision>
        <visual name="visual">
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>500 500</size></plane></geometry>
          <material>
            <ambient>0.30 0.47 0.20 1</ambient>
            <diffuse>0.30 0.47 0.20 1</diffuse>
            <specular>0.02 0.02 0.02 1</specular>
          </material>
        </visual>
        <pose>0 0 0 0 0 0</pose>
      </link>
      <pose>0 0 0 0 0 0</pose>
      <self_collide>false</self_collide>
    </model>""")

# Checkerboard tiles around home: 6 x 6 tiles of 10 m, centred on the pad.
tile_a = (0.38, 0.56, 0.26)
tile_b = (0.27, 0.43, 0.18)
for ix in range(-3, 3):
    for iy in range(-3, 3):
        cx, cy = ix * 10 + 5, iy * 10 + 5
        color = tile_a if (ix + iy) % 2 == 0 else tile_b
        parts.append(overlay(f"tile_{ix + 3}_{iy + 3}",
                             box(10, 10, 0.004), (cx, cy, 0.003), color))

# Roads (east-west and north-south) with dashed centre lines.
parts.append(overlay("road_ew", box(58, 3, 0.008), (0, 0, 0.010),
                     (0.20, 0.20, 0.22)))
parts.append(overlay("road_ns", box(3, 58, 0.008), (0, 0, 0.0115),
                     (0.19, 0.19, 0.21)))
for x in range(-28, 29, 4):
    if abs(x) >= 4:
        parts.append(overlay(f"dash_ew_{x + 28}", box(1.4, 0.12, 0.006),
                             (x, 0, 0.017), (0.92, 0.92, 0.92)))
for y in range(-28, 29, 4):
    if abs(y) >= 4:
        parts.append(overlay(f"dash_ns_{y + 28}", box(0.12, 1.4, 0.006),
                             (0, y, 0.0185), (0.92, 0.92, 0.92)))

# Helipad: orange disc, grey inner disc, white H.
parts.append(overlay("pad_orange", cylinder(2.6, 0.02), (0, 0, 0.030),
                     (0.90, 0.38, 0.05)))
parts.append(overlay("pad_grey", cylinder(2.3, 0.02), (0, 0, 0.032),
                     (0.42, 0.42, 0.44)))
parts.append(overlay("pad_h_left", box(0.35, 1.8, 0.012), (-1.0, 0, 0.049),
                     (0.95, 0.95, 0.95)))
parts.append(overlay("pad_h_right", box(0.35, 1.8, 0.012), (1.0, 0, 0.049),
                     (0.95, 0.95, 0.95)))
parts.append(overlay("pad_h_bar", box(1.6, 0.35, 0.012), (0, 0, 0.049),
                     (0.95, 0.95, 0.95)))

# Distance poles: colour encodes the direction (E red, N green, W blue,
# S yellow), two poles per distance flanking each axis.
directions = {
    "e": ((0.85, 0.15, 0.12), lambda d: (d, 2.5)),
    "n": ((0.15, 0.65, 0.25), lambda d: (2.5, d)),
    "w": ((0.15, 0.35, 0.85), lambda d: (-d, 2.5)),
    "s": ((0.95, 0.80, 0.15), lambda d: (2.5, -d)),
}
for key, (color, pos) in directions.items():
    for d in (5, 10, 15, 20):
        for side in (+1, -1):
            x, y = pos(d)
            if key in "ns":
                x *= side
            else:
                y *= side
            parts.append(pole(f"pole_{key}_{d}_{'p' if side > 0 else 'm'}",
                              x, y, color))

# Buildings around the perimeter (x east, y north, sizes in metres).
buildings = [
    ("bldg_beige", 22, 14, 6, 5, 4.0, (0.78, 0.70, 0.55), (0.35, 0.24, 0.18), 0.10),
    ("bldg_brick", 29, 24, 5, 6, 6.0, (0.62, 0.30, 0.24), (0.28, 0.18, 0.15), -0.20),
    ("bldg_blue", 17, 27, 4, 4, 3.2, (0.52, 0.60, 0.68), (0.35, 0.36, 0.38), 0.30),
    ("bldg_tan", -20, 18, 5, 4, 3.8, (0.72, 0.62, 0.45), (0.35, 0.24, 0.18), -0.10),
    ("bldg_grey", -28, 9, 4, 7, 5.2, (0.60, 0.60, 0.60), (0.38, 0.38, 0.40), 0.0),
    ("bldg_rose", -24, -16, 6, 5, 2.6, (0.78, 0.60, 0.50), (0.45, 0.30, 0.22), 0.20),
    ("bldg_brick2", 18, -24, 5, 5, 4.2, (0.62, 0.30, 0.24), (0.28, 0.18, 0.15), -0.30),
    ("bldg_tower", 33, -9, 4, 4, 7.0, (0.75, 0.76, 0.78), (0.45, 0.45, 0.47), 0.0),
    ("bldg_shed", -9, 27, 3.5, 3.5, 2.4, (0.85, 0.84, 0.80), (0.45, 0.45, 0.47), 0.40),
    ("bldg_hangar", 13, -12, 7, 5, 3.0, (0.85, 0.82, 0.70), (0.45, 0.45, 0.47), 0.0),
]
for args in buildings:
    parts.append(building(*args))

# Trees: round and pine, kept clear of the takeoff/landing pad and of the
# eastward corridor used by the lidar demo.
trees = [
    (-8, 12, "round", 1.00), (7, 15, "pine", 1.10),
    (12, 9, "round", 0.90), (-14, -7, "pine", 1.00),
    (9, -14, "round", 0.95), (-7, -18, "round", 1.15),
    (16, 19, "pine", 0.90), (-20, 25, "round", 1.10),
    (25, 6, "pine", 1.00), (-30, -20, "round", 1.20),
    (22, -17, "pine", 0.95), (-16, 30, "round", 1.00),
    (33, 18, "round", 1.05), (4, -26, "pine", 1.10),
    (-32, 5, "round", 0.90), (28, -26, "pine", 1.00),
    (6, 24, "round", 1.00), (-36, -32, "pine", 1.15),
]
for i, (x, y, kind, scale) in enumerate(trees):
    parts.append(tree(f"tree_{i}", x, y, kind, scale))

# Fields and a pond outside the checkerboard for large-scale colour variation.
parts.append(overlay("field_ne", box(26, 18, 0.003), (42, 42, 0.0015),
                     (0.45, 0.52, 0.22), yaw=0.20))
parts.append(overlay("field_nw", box(24, 20, 0.003), (-40, 38, 0.0015),
                     (0.62, 0.55, 0.33), yaw=-0.15))
parts.append(overlay("field_se", box(30, 16, 0.003), (42, -38, 0.0015),
                     (0.26, 0.42, 0.18), yaw=0.10))
parts.append(overlay("field_sw", box(22, 26, 0.003), (-40, -40, 0.0015),
                     (0.50, 0.48, 0.28), yaw=0.30))
parts.append(overlay("pond", cylinder(6.0, 0.004), (-33, 33, 0.003),
                     (0.12, 0.32, 0.55)))

# Corner markers: tall white/orange posts at the checkerboard corners.
for sx, sy in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
    name = f"corner_{'n' if sy > 0 else 's'}{'e' if sx > 0 else 'w'}"
    v = visual("post", box(0.6, 0.6, 3.2), (0, 0, 1.6), (0.92, 0.92, 0.92))
    v += visual("cap", box(0.9, 0.9, 0.4), (0, 0, 3.4), (0.95, 0.45, 0.08))
    c = collision("collision", box(0.6, 0.6, 3.2), (0, 0, 1.6))
    parts.append(static_model(name, sx * 30, sy * 30, v, c))

# Sun and world origin (same location as the stock default world).
parts.append("""    <light name="sunUTC" type="directional">
      <pose>0 0 500 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>0.001 0.625 -0.78</direction>
      <diffuse>0.95 0.95 0.92 1</diffuse>
      <specular>0.30 0.30 0.30 1</specular>
      <attenuation>
        <range>2000</range>
        <linear>0</linear>
        <constant>1</constant>
        <quadratic>0</quadratic>
      </attenuation>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>488</elevation>
    </spherical_coordinates>
  </world>
</sdf>
""")

with open(OUT, "w") as fh:
    fh.write("\n".join(parts))

print(f"wrote {OUT} ({os.path.getsize(OUT)} bytes)")
