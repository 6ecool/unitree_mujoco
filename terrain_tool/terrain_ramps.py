"""
Ramps (15°) Terrain Generator for RoboCup Rescue (Simplified)
Based on ICRA2024 QRC Simulation Map + NIST Fabrication Guide

Ramp tile: ~54cm x 55cm x 17cm (from QRC OBJ mesh)
- Square platform tilted at 15 degrees
- 32 ramps fill a lane, alternating orientations
- Creates constantly changing pitch/roll surface
- Slip disks (50cm rotating disks) added at higher difficulty
"""

import xml.etree.ElementTree as xml_et
import math

ROBOT = "go2"
INPUT_SCENE_PATH = "./scene.xml"
OUTPUT_SCENE_PATH = "../unitree_robots/" + ROBOT + "/scene_ramps.xml"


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


class RampsGenerator:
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

        mat = xml_et.SubElement(self.asset, "material")
        mat.attrib["name"] = "wood"
        mat.attrib["texture"] = "wood_tex"

        mat2 = xml_et.SubElement(self.asset, "material")
        mat2.attrib["name"] = "wall_mat"
        mat2.attrib["rgba"] = "0.85 0.78 0.70 1"

        mat3 = xml_et.SubElement(self.asset, "material")
        mat3.attrib["name"] = "ramp_mat"
        mat3.attrib["rgba"] = "0.75 0.65 0.50 1"

    def _add_box(self, pos, euler, size, material="wood"):
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(pos)
        geo.attrib["type"] = "box"
        geo.attrib["size"] = list_to_str([s * 0.5 for s in size])
        quat = euler_to_quat(euler[0], euler[1], euler[2])
        geo.attrib["quat"] = list_to_str(quat)
        geo.attrib["material"] = material

    def _add_cylinder(self, pos, euler, radius, half_length, material="wood"):
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(pos)
        geo.attrib["type"] = "cylinder"
        geo.attrib["size"] = list_to_str([radius, half_length])
        quat = euler_to_quat(euler[0], euler[1], euler[2])
        geo.attrib["quat"] = list_to_str(quat)
        geo.attrib["material"] = material

    def build_lane_walls(self, lane_origin, lane_length, lane_width=2.4, wall_height=0.6):
        ox, oy, oz = lane_origin
        wall_thick = 0.018
        self._add_box(
            [ox + lane_length / 2, oy - lane_width / 2 - wall_thick / 2, wall_height / 2],
            [0, 0, 0], [lane_length, wall_thick, wall_height], "wall_mat"
        )
        self._add_box(
            [ox + lane_length / 2, oy + lane_width / 2 + wall_thick / 2, wall_height / 2],
            [0, 0, 0], [lane_length, wall_thick, wall_height], "wall_mat"
        )

    def build_floor(self, lane_origin, lane_length, lane_width=2.4):
        ox, oy, oz = lane_origin
        self._add_box(
            [ox + lane_length / 2, oy, 0.009],
            [0, 0, 0], [lane_length, lane_width, 0.018], "wall_mat"
        )

    def build_ramps(self, lane_origin, lane_width=2.4):
        """
        Build 15-degree crossing ramps.
        Each ramp: ~55cm square, 15cm front height, tilted 15 degrees.
        Arranged in alternating orientations (0, 90, 180, 270 deg yaw).
        """
        ox, oy, oz = lane_origin
        floor_z = 0.018

        ramp_size_x = 0.55  # square ramp footprint
        ramp_size_y = 0.55
        ramp_thick = 0.018  # OSB thickness
        tilt_angle = math.radians(15)  # 15 degree tilt
        ramp_center_z = floor_z + 0.08  # center height of tilted ramp

        # Orientations cycle: 0°, 90°, 180°, 270° for crossing effect
        orientations = [0, math.pi / 2, math.pi, 3 * math.pi / 2]

        # Grid: 4 columns x 8 rows = 32 ramps
        cols = 4
        rows = 8
        spacing_x = ramp_size_x + 0.02  # small gap
        spacing_y = ramp_size_y + 0.02

        start_x = ox + 0.6  # leave entry space
        start_y = oy - (cols - 1) * spacing_y / 2

        ramp_count = 0
        for row in range(rows):
            for col in range(cols):
                cx = start_x + row * spacing_x
                cy = start_y + col * spacing_y

                # Alternate orientations in checkerboard pattern
                orient_idx = (row + col) % 4
                yaw = orientations[orient_idx]

                # Tilt the ramp: pitch for 0/180, roll for 90/270
                if orient_idx in [0, 2]:
                    pitch = tilt_angle if orient_idx == 0 else -tilt_angle
                    roll = 0
                else:
                    pitch = 0
                    roll = tilt_angle if orient_idx == 1 else -tilt_angle

                self._add_box(
                    [cx, cy, ramp_center_z],
                    [roll, pitch, 0],
                    [ramp_size_x, ramp_size_y, ramp_thick],
                    "ramp_mat"
                )

                # Legs (3 per ramp) - simplified as small boxes
                leg_h = 0.12
                leg_size = 0.05
                for lx, ly in [(-0.2, -0.2), (0.2, -0.2), (0.0, 0.2)]:
                    leg_x = cx + lx * math.cos(yaw) - ly * math.sin(yaw)
                    leg_y = cy + lx * math.sin(yaw) + ly * math.cos(yaw)
                    self._add_box(
                        [leg_x, leg_y, leg_h / 2 + floor_z],
                        [0, 0, 0],
                        [leg_size, leg_size, leg_h],
                        "wood"
                    )
                ramp_count += 1

        print(f"  Built {ramp_count} ramps")

    def save(self):
        self.scene.write(OUTPUT_SCENE_PATH)
        print(f"Ramps terrain saved to {OUTPUT_SCENE_PATH}")


if __name__ == "__main__":
    gen = RampsGenerator()

    lane_origin = [0, 0, 0]
    lane_length = 5.5
    lane_width = 2.4

    gen.build_floor(lane_origin, lane_length, lane_width)
    gen.build_lane_walls(lane_origin, lane_length, lane_width)
    gen.build_ramps(lane_origin, lane_width)
    gen.save()
    print("Done! Run MuJoCo with: ./unitree_mujoco -r go2 -s scene_ramps.xml")
