"""
Combined Competition Terrain Generator
Creates all 3 zones side by side for full course testing.

Layout:
  Zone 1: K-Rails    (X: 0 to 10m,   Y: -4m)
  Zone 2: Ramps      (X: 0 to 6m,    Y:  0m)
  Zone 3: Pallets    (X: 0 to 10m,   Y: +4m)
"""

import sys
import os

# Add current directory to path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from terrain_krails import KRailsGenerator
from terrain_ramps import RampsGenerator
from terrain_pallets import PalletsGenerator

import xml.etree.ElementTree as xml_et
import math

ROBOT = "go2"
INPUT_SCENE_PATH = "./scene.xml"
OUTPUT_SCENE_PATH = "../unitree_robots/" + ROBOT + "/scene_competition.xml"


def euler_to_quat(roll, pitch, yaw):
    cx = math.cos(roll / 2)
    sx = math.sin(roll / 2)
    cy = math.cos(pitch / 2)
    sy = math.sin(pitch / 2)
    cz = math.cos(yaw / 2)
    sz = math.sin(yaw / 2)
    return [
        cx * cy * cz + sx * sy * sz,
        sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz,
        cx * cy * sz - sx * sy * cz,
    ]


def list_to_str(vec):
    return " ".join(str(round(s, 6)) for s in vec)


class CompetitionGenerator:
    def __init__(self):
        self.scene = xml_et.parse(INPUT_SCENE_PATH)
        self.root = self.scene.getroot()
        self.worldbody = self.root.find("worldbody")
        self.asset = self.root.find("asset")
        self._add_materials()

    def _add_materials(self):
        tex = xml_et.SubElement(self.asset, "texture")
        tex.attrib["name"] = "wood_tex"
        tex.attrib["type"] = "2d"
        tex.attrib["builtin"] = "flat"
        tex.attrib["rgb1"] = "0.82 0.59 0.35"
        tex.attrib["rgb2"] = "0.72 0.49 0.25"
        tex.attrib["width"] = "64"
        tex.attrib["height"] = "64"

        for name, rgba in [
            ("wood", "0.82 0.59 0.35 1"),
            ("wall_mat", "0.85 0.78 0.70 1"),
            ("ramp_mat", "0.75 0.65 0.50 1"),
            ("pallet_mat", "0.70 0.55 0.35 1"),
            ("pipe_mat", "0.75 0.75 0.75 1"),
        ]:
            mat = xml_et.SubElement(self.asset, "material")
            mat.attrib["name"] = name
            mat.attrib["rgba"] = rgba

    def _add_box(self, pos, euler, size, material="wood"):
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(pos)
        geo.attrib["type"] = "box"
        geo.attrib["size"] = list_to_str([s * 0.5 for s in size])
        quat = euler_to_quat(euler[0], euler[1], euler[2])
        geo.attrib["quat"] = list_to_str(quat)
        geo.attrib["material"] = material

    def _add_pipe(self, pos, euler, radius=0.05, half_length=0.50):
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(pos)
        geo.attrib["type"] = "cylinder"
        geo.attrib["size"] = list_to_str([radius, half_length])
        quat = euler_to_quat(euler[0], euler[1], euler[2])
        geo.attrib["quat"] = list_to_str(quat)
        geo.attrib["material"] = "pipe_mat"

    def _build_walls(self, ox, oy, length, width=2.4, height=0.6):
        w = 0.018
        self._add_box([ox + length/2, oy - width/2 - w/2, height/2], [0,0,0], [length, w, height], "wall_mat")
        self._add_box([ox + length/2, oy + width/2 + w/2, height/2], [0,0,0], [length, w, height], "wall_mat")

    def _build_floor(self, ox, oy, length, width=2.4):
        self._add_box([ox + length/2, oy, 0.009], [0,0,0], [length, width, 0.018], "wall_mat")

    def build_zone_label(self, text, x, y, z=0.7):
        """Labels are just visual markers (small colored boxes)"""
        pass  # MuJoCo doesn't support text labels in geom

    # ===================== ZONE 1: K-RAILS =====================
    def build_krails_zone(self, ox, oy):
        print(f"Building K-Rails zone at ({ox}, {oy})")
        lane_length = 9.6
        lane_width = 2.4

        self._build_floor(ox, oy, lane_length, lane_width)
        self._build_walls(ox, oy, lane_length, lane_width)

        floor_z = 0.018
        rail_h = 0.10
        rail_w = 0.11
        rail_l = 1.69

        # 4 X-patterns along the lane
        for i, cx_off in enumerate([1.2, 3.6, 6.0, 8.4]):
            cx = ox + cx_off
            cy = oy
            self._add_box([cx, cy, floor_z + rail_h/2], [0, 0,  math.pi/4], [rail_l, rail_w, rail_h])
            self._add_box([cx, cy, floor_z + rail_h/2], [0, 0, -math.pi/4], [rail_l, rail_w, rail_h])

    # ===================== ZONE 2: RAMPS =====================
    def build_ramps_zone(self, ox, oy):
        print(f"Building Ramps zone at ({ox}, {oy})")
        lane_length = 5.5
        lane_width = 2.4

        self._build_floor(ox, oy, lane_length, lane_width)
        self._build_walls(ox, oy, lane_length, lane_width)

        floor_z = 0.018
        ramp_sx = 0.55
        ramp_sy = 0.55
        ramp_thick = 0.018
        tilt = math.radians(15)
        ramp_cz = floor_z + 0.08

        orientations = [0, math.pi/2, math.pi, 3*math.pi/2]
        cols, rows = 4, 8
        sp_x = ramp_sx + 0.02
        sp_y = ramp_sy + 0.02

        start_x = ox + 0.6
        start_y = oy - (cols - 1) * sp_y / 2

        for row in range(rows):
            for col in range(cols):
                cx = start_x + row * sp_x
                cy = start_y + col * sp_y
                idx = (row + col) % 4
                if idx in [0, 2]:
                    r, p = 0, tilt if idx == 0 else -tilt
                else:
                    r, p = (tilt if idx == 1 else -tilt), 0
                self._add_box([cx, cy, ramp_cz], [r, p, 0], [ramp_sx, ramp_sy, ramp_thick], "ramp_mat")

                # Legs (3 per ramp)
                leg_h = 0.12
                leg_size = 0.05
                yaw = [0, math.pi/2, math.pi, 3*math.pi/2][idx]
                for lx, ly in [(-0.2, -0.2), (0.2, -0.2), (0.0, 0.2)]:
                    leg_x = cx + lx * math.cos(yaw) - ly * math.sin(yaw)
                    leg_y = cy + lx * math.sin(yaw) + ly * math.cos(yaw)
                    self._add_box([leg_x, leg_y, leg_h/2 + floor_z], [0,0,0], [leg_size, leg_size, leg_h])

    # ===================== ZONE 3: PALLETS =====================
    def build_pallets_zone(self, ox, oy):
        print(f"Building Pallets zone at ({ox}, {oy})")
        lane_length = 9.6
        lane_width = 2.4

        self._build_walls(ox, oy, lane_length, lane_width)

        floor_z = 0.018
        pw, pl, ph = 1.00, 1.20, 0.15
        pr = 0.05  # pipe radius

        layout = [
            (0, 0, 0), (0, 1, 0),
            (1, 0, 1), (1, 1, 1),
            (2, 0, 0), (2, 1, 2),
            (3, 0, 1), (3, 1, 4),
            (4, 0, 0), (4, 1, 3),
            (5, 0, 1), (5, 1, 2),
            (6, 0, 0),
        ]

        sx = ox + 0.7
        sy = oy - pw/2 - 0.05

        for gx, gy, n in layout:
            cx = sx + gx * (pl + 0.05)
            cy = sy + gy * (pw + 0.10)
            h = n * ph

            if n == 0:
                self._add_box([cx, cy, floor_z + 0.009], [0,0,0], [pl, pw, 0.018], "wall_mat")
            else:
                for layer in range(n):
                    lz = floor_z + layer * ph + ph/2
                    self._add_box([cx, cy, lz], [0,0,0], [pl, pw, ph], "pallet_mat")
                pz = floor_z + h + pr
                self._add_pipe([cx - pl/2 - pr, cy, pz], [math.pi/2, 0, 0], pr, pw/2)
                self._add_pipe([cx + pl/2 + pr, cy, pz], [math.pi/2, 0, 0], pr, pw/2)

    def save(self):
        self.scene.write(OUTPUT_SCENE_PATH)
        print(f"\nCompetition terrain saved to {OUTPUT_SCENE_PATH}")


if __name__ == "__main__":
    gen = CompetitionGenerator()

    # Zone 1: K-Rails (bottom lane)
    gen.build_krails_zone(ox=1.0, oy=-4.0)

    # Zone 2: Ramps (middle lane)
    gen.build_ramps_zone(ox=1.0, oy=0.0)

    # Zone 3: Pallets (top lane)
    gen.build_pallets_zone(ox=1.0, oy=4.0)

    gen.save()
    print("\nDone! Run MuJoCo with: ./unitree_mujoco -r go2 -s scene_competition.xml")
    print("\nZone layout:")
    print("  Y=-4m : K-Rails zone")
    print("  Y= 0m : Ramps zone")
    print("  Y=+4m : Pallets zone")
