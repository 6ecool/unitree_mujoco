"""
Pallets & Pipes Terrain Generator for RoboCup Rescue (Simplified)
Based on ICRA2024 QRC Simulation Map + NIST Fabrication Guide

Pallets: 100cm x 120cm x 10-15cm wooden pallets stacked at different heights
- Elevation levels: 0 (ground), 1 pallet (15cm), 2 (30cm), 3 (45cm), 4 (60cm)
- PVC pipes: 10cm diameter, 100cm long, strapped to leading edges (they roll!)
- QRC mesh: pallet_step = 1.2m x 1.2m x 0.218m
- QRC mesh: pallet_step_with_pipe = 1.2m x 1.22m x 0.6m
"""

import xml.etree.ElementTree as xml_et
import math

ROBOT = "go2"
INPUT_SCENE_PATH = "./scene.xml"
OUTPUT_SCENE_PATH = "../unitree_robots/" + ROBOT + "/scene_pallets.xml"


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


class PalletsGenerator:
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
        mat3.attrib["name"] = "pallet_mat"
        mat3.attrib["rgba"] = "0.70 0.55 0.35 1"

        mat4 = xml_et.SubElement(self.asset, "material")
        mat4.attrib["name"] = "pipe_mat"
        mat4.attrib["rgba"] = "0.75 0.75 0.75 1"

    def _add_box(self, pos, euler, size, material="wood"):
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(pos)
        geo.attrib["type"] = "box"
        geo.attrib["size"] = list_to_str([s * 0.5 for s in size])
        quat = euler_to_quat(euler[0], euler[1], euler[2])
        geo.attrib["quat"] = list_to_str(quat)
        geo.attrib["material"] = material

    def _add_pipe(self, pos, euler, radius=0.05, half_length=0.50):
        """Add a PVC pipe (cylinder) - these roll on real track!"""
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(pos)
        geo.attrib["type"] = "cylinder"
        geo.attrib["size"] = list_to_str([radius, half_length])
        quat = euler_to_quat(euler[0], euler[1], euler[2])
        geo.attrib["quat"] = list_to_str(quat)
        geo.attrib["material"] = "pipe_mat"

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

    def build_pallets(self, lane_origin, lane_width=2.4):
        """
        Build pallet stacks with pipes on leading edges.
        Layout based on NIST fabrication guide page 43:
        - 13 pallets total
        - Heights: 0 (ground), 1 (15cm), 2 (30cm), 3 (45cm), 4 (60cm)
        - Pipes on ascending edges
        """
        ox, oy, oz = lane_origin
        floor_z = 0.018

        pallet_w = 1.00   # 100cm width
        pallet_l = 1.20   # 120cm length
        pallet_h = 0.15   # 15cm per pallet layer

        pipe_radius = 0.05  # 10cm diameter / 2
        pipe_length = 1.00  # 100cm

        # Pallet layout (based on NIST guide page 43)
        # Format: (grid_x, grid_y, num_stacked_pallets)
        # Row 0 (entry): ground level
        # Row 1: ascending
        # Row 2: peak
        # Row 3: descending
        layout = [
            # Row 0 - entry (ground level pallets)
            (0, 0, 0), (0, 1, 0),
            # Row 1 - step up
            (1, 0, 1), (1, 1, 1),
            # Row 2 - higher
            (2, 0, 0), (2, 1, 2),
            # Row 3 - peak area
            (3, 0, 1), (3, 1, 4),
            # Row 4 - transition
            (4, 0, 0), (4, 1, 3),
            # Row 5 - descend
            (5, 0, 1), (5, 1, 2),
            # Row 6 - exit
            (6, 0, 0),
        ]

        start_x = ox + 0.7
        start_y = oy - pallet_w / 2 - 0.05  # center two pallets in lane

        for gx, gy, n_stacked in layout:
            cx = start_x + gx * (pallet_l + 0.05)
            cy = start_y + gy * (pallet_w + 0.10)
            height = n_stacked * pallet_h

            if n_stacked == 0:
                # Ground level: just the floor, add thin OSB panel
                self._add_box(
                    [cx, cy, floor_z + 0.009],
                    [0, 0, 0],
                    [pallet_l, pallet_w, 0.018],
                    "wall_mat"
                )
            else:
                # Stacked pallets
                for layer in range(n_stacked):
                    layer_z = floor_z + layer * pallet_h + pallet_h / 2
                    self._add_box(
                        [cx, cy, layer_z],
                        [0, 0, 0],
                        [pallet_l, pallet_w, pallet_h],
                        "pallet_mat"
                    )

                # Add pipe on the leading edge (ascending side)
                pipe_z = floor_z + height + pipe_radius
                # Front edge pipe
                self._add_pipe(
                    [cx - pallet_l / 2 - pipe_radius, cy, pipe_z],
                    [math.pi / 2, 0, 0],  # rotate to lie along Y axis
                    pipe_radius,
                    pallet_w / 2
                )
                # Back edge pipe
                self._add_pipe(
                    [cx + pallet_l / 2 + pipe_radius, cy, pipe_z],
                    [math.pi / 2, 0, 0],
                    pipe_radius,
                    pallet_w / 2
                )

    def save(self):
        self.scene.write(OUTPUT_SCENE_PATH)
        print(f"Pallets terrain saved to {OUTPUT_SCENE_PATH}")


if __name__ == "__main__":
    gen = PalletsGenerator()

    lane_origin = [0, 0, 0]
    lane_length = 9.6
    lane_width = 2.4

    gen.build_lane_walls(lane_origin, lane_length, lane_width)
    gen.build_pallets(lane_origin, lane_width)
    gen.save()
    print("Done! Run MuJoCo with: ./unitree_mujoco -r go2 -s scene_pallets.xml")
