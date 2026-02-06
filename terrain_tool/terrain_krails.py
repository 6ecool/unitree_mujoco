"""
K-Rails Terrain Generator for RoboCup Rescue (Simplified)
Based on ICRA2024 QRC Simulation Map + NIST Fabrication Guide

K-Rail: diagonal wooden 2x4 barriers arranged in X-pattern
- Rail dimensions: 1.1m x 2.3m x 0.1m (from QRC OBJ mesh)
- Base height: 10cm (4in)
- Pattern: diagonal pairs crossing from corner to wall
- Lane width: ~2.4m with walls
"""

import xml.etree.ElementTree as xml_et
import math

ROBOT = "go2"
INPUT_SCENE_PATH = "./scene.xml"
OUTPUT_SCENE_PATH = "../unitree_robots/" + ROBOT + "/scene_krails.xml"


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


class KRailsGenerator:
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
        mat.attrib["rgba"] = "1 1 1 1"

        mat2 = xml_et.SubElement(self.asset, "material")
        mat2.attrib["name"] = "wall_mat"
        mat2.attrib["rgba"] = "0.85 0.78 0.70 1"

    def _add_box(self, pos, euler, size, material="wood", rgba=None):
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(pos)
        geo.attrib["type"] = "box"
        geo.attrib["size"] = list_to_str([s * 0.5 for s in size])
        quat = euler_to_quat(euler[0], euler[1], euler[2])
        geo.attrib["quat"] = list_to_str(quat)
        if rgba:
            geo.attrib["rgba"] = rgba
        else:
            geo.attrib["material"] = material

    def build_lane_walls(self, lane_origin, lane_length, lane_width=2.4, wall_height=0.6):
        """Build walls around the lane"""
        ox, oy, oz = lane_origin
        wall_thick = 0.018

        # Left wall
        self._add_box(
            [ox + lane_length / 2, oy - lane_width / 2 - wall_thick / 2, wall_height / 2],
            [0, 0, 0],
            [lane_length, wall_thick, wall_height],
            material="wall_mat"
        )
        # Right wall
        self._add_box(
            [ox + lane_length / 2, oy + lane_width / 2 + wall_thick / 2, wall_height / 2],
            [0, 0, 0],
            [lane_length, wall_thick, wall_height],
            material="wall_mat"
        )

    def build_floor(self, lane_origin, lane_length, lane_width=2.4):
        """Build subfloor panels"""
        ox, oy, oz = lane_origin
        floor_thick = 0.018
        self._add_box(
            [ox + lane_length / 2, oy, floor_thick / 2],
            [0, 0, 0],
            [lane_length, lane_width, floor_thick],
            material="wall_mat"
        )

    def build_krails(self, lane_origin, lane_width=2.4):
        """
        Build K-Rail diagonal barriers.
        Based on NIST specs: 2x4 lumber (5x11cm cross-section), 169cm long,
        arranged diagonally at 45 degrees from corner to wall center.
        Base layer: 10cm tall (double thick).
        """
        ox, oy, oz = lane_origin
        floor_z = 0.018  # subfloor height

        rail_height = 0.10   # 10cm base layer
        rail_width = 0.11    # 11cm (2x4 lumber width)
        rail_length = 1.69   # 169cm diagonal

        # Section 1: First X-pattern (entry)
        cx1 = ox + 1.2
        cy1 = oy
        # Diagonal from bottom-left to top-right
        self._add_box(
            [cx1, cy1, floor_z + rail_height / 2],
            [0, 0, math.pi / 4],
            [rail_length, rail_width, rail_height],
        )
        # Diagonal from top-left to bottom-right
        self._add_box(
            [cx1, cy1, floor_z + rail_height / 2],
            [0, 0, -math.pi / 4],
            [rail_length, rail_width, rail_height],
        )

        # Section 2: Second X-pattern (middle)
        cx2 = ox + 3.6
        cy2 = oy
        self._add_box(
            [cx2, cy2, floor_z + rail_height / 2],
            [0, 0, math.pi / 4],
            [rail_length, rail_width, rail_height],
        )
        self._add_box(
            [cx2, cy2, floor_z + rail_height / 2],
            [0, 0, -math.pi / 4],
            [rail_length, rail_width, rail_height],
        )

        # Section 3: Third X-pattern (exit area)
        cx3 = ox + 6.0
        cy3 = oy
        self._add_box(
            [cx3, cy3, floor_z + rail_height / 2],
            [0, 0, math.pi / 4],
            [rail_length, rail_width, rail_height],
        )
        self._add_box(
            [cx3, cy3, floor_z + rail_height / 2],
            [0, 0, -math.pi / 4],
            [rail_length, rail_width, rail_height],
        )

        # Section 4: Fourth X-pattern
        cx4 = ox + 8.4
        cy4 = oy
        self._add_box(
            [cx4, cy4, floor_z + rail_height / 2],
            [0, 0, math.pi / 4],
            [rail_length, rail_width, rail_height],
        )
        self._add_box(
            [cx4, cy4, floor_z + rail_height / 2],
            [0, 0, -math.pi / 4],
            [rail_length, rail_width, rail_height],
        )

    def save(self):
        self.scene.write(OUTPUT_SCENE_PATH)
        print(f"K-Rails terrain saved to {OUTPUT_SCENE_PATH}")


if __name__ == "__main__":
    gen = KRailsGenerator()

    lane_origin = [0, 0, 0]
    lane_length = 9.6
    lane_width = 2.4

    gen.build_floor(lane_origin, lane_length, lane_width)
    gen.build_lane_walls(lane_origin, lane_length, lane_width)
    gen.build_krails(lane_origin, lane_width)
    gen.save()
    print("Done! Run MuJoCo with: ./unitree_mujoco -r go2 -s scene_krails.xml")
