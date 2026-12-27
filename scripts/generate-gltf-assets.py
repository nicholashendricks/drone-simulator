#!/usr/bin/env python3
"""Generate the prototype's self-contained, standards-compliant glTF assets."""

import base64
import json
import math
import struct
import zlib
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
ASSET_DIR = ROOT / "web" / "assets"


def png_data_uri(width, height, pixel):
    raw = bytearray()
    for y in range(height):
        raw.append(0)
        for x in range(width):
            raw.extend(pixel(x, y))

    def chunk(kind, data):
        body = kind + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    data = b"\x89PNG\r\n\x1a\n"
    data += chunk(b"IHDR", struct.pack(">2I5B", width, height, 8, 2, 0, 0, 0))
    data += chunk(b"IDAT", zlib.compress(bytes(raw), 9))
    data += chunk(b"IEND", b"")
    return "data:image/png;base64," + base64.b64encode(data).decode("ascii")


def terrain_pixel(x, y):
    noise = (x * 37 + y * 57 + x * y * 13) % 31
    return (58 + noise, 91 + noise, 62 + noise // 2)


def concrete_pixel(x, y):
    noise = (x * 23 + y * 43 + x * y * 7) % 24
    seam = x in (0, 31) or y in (0, 31)
    tone = 112 + noise - (25 if seam else 0)
    return (tone, tone + 4, tone + 5)


def drone_pixel(x, y):
    noise = (x * 19 + y * 29 + x * y * 3) % 18
    return (43 + noise, 163 + noise, 193 + noise)


class GltfBuilder:
    def __init__(self, name):
        self.name = name
        self.binary = bytearray()
        self.buffer_views = []
        self.accessors = []
        self.materials = []
        self.images = []
        self.textures = []
        self.samplers = [{"magFilter": 9729, "minFilter": 9987, "wrapS": 10497, "wrapT": 10497}]
        self.primitives = []
        self.minmax = {}

    def add_material(self, name, color, texture_uri, metallic=0.0, roughness=0.9, emissive=None):
        image_index = len(self.images)
        self.images.append({"name": name + " texture", "uri": texture_uri})
        texture_index = len(self.textures)
        self.textures.append({"sampler": 0, "source": image_index})
        material_index = len(self.materials)
        material = {
            "name": name,
            "pbrMetallicRoughness": {
                "baseColorFactor": color,
                "baseColorTexture": {"index": texture_index},
                "metallicFactor": metallic,
                "roughnessFactor": roughness,
            },
            "doubleSided": True,
        }
        if emissive is not None:
            material["emissiveFactor"] = emissive
        self.materials.append(material)
        return material_index

    def add_accessor(self, values, component_type, type_name, target=None, bounds=False):
        while len(self.binary) % 4:
            self.binary.append(0)
        offset = len(self.binary)
        if component_type == 5126:
            self.binary.extend(struct.pack("<" + "f" * len(values), *values))
        elif component_type == 5123:
            self.binary.extend(struct.pack("<" + "H" * len(values), *values))
        else:
            raise ValueError(f"Unsupported component type {component_type}")
        item_size = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}[type_name]
        count = len(values) // item_size
        view = {"buffer": 0, "byteOffset": offset, "byteLength": len(self.binary) - offset}
        if target:
            view["target"] = target
        view_index = len(self.buffer_views)
        self.buffer_views.append(view)
        accessor = {
            "bufferView": view_index,
            "byteOffset": 0,
            "componentType": component_type,
            "count": count,
            "type": type_name,
        }
        if bounds:
            columns = [values[i::item_size] for i in range(item_size)]
            accessor["min"] = [min(axis) for axis in columns]
            accessor["max"] = [max(axis) for axis in columns]
        accessor_index = len(self.accessors)
        self.accessors.append(accessor)
        return accessor_index

    def add_primitive(self, positions, normals, uvs, indices, material):
        position_accessor = self.add_accessor(positions, 5126, "VEC3", 34962, True)
        normal_accessor = self.add_accessor(normals, 5126, "VEC3", 34962)
        uv_accessor = self.add_accessor(uvs, 5126, "VEC2", 34962)
        index_accessor = self.add_accessor(indices, 5123, "SCALAR", 34963)
        self.primitives.append({
            "attributes": {
                "POSITION": position_accessor,
                "NORMAL": normal_accessor,
                "TEXCOORD_0": uv_accessor,
            },
            "indices": index_accessor,
            "material": material,
            "mode": 4,
        })

    def triangle_mesh(self, triangles, material, uv_scale=1.0):
        positions, normals, uvs, indices = [], [], [], []
        for a, b, c in triangles:
            edge1 = tuple(b[i] - a[i] for i in range(3))
            edge2 = tuple(c[i] - a[i] for i in range(3))
            cross = (
                edge1[1] * edge2[2] - edge1[2] * edge2[1],
                edge1[2] * edge2[0] - edge1[0] * edge2[2],
                edge1[0] * edge2[1] - edge1[1] * edge2[0],
            )
            length = math.sqrt(sum(v * v for v in cross)) or 1.0
            normal = tuple(v / length for v in cross)
            start = len(positions) // 3
            for vertex in (a, b, c):
                positions.extend(vertex)
                normals.extend(normal)
                uvs.extend((vertex[0] * uv_scale, vertex[1] * uv_scale))
            indices.extend((start, start + 1, start + 2))
        self.add_primitive(positions, normals, uvs, indices, material)

    def add_box(self, center, size, material, rotation=0.0):
        cx, cy, cz = center
        sx, sy, sz = (v / 2 for v in size)
        cosine, sine = math.cos(rotation), math.sin(rotation)
        faces = [
            ((1, 0, 0), [(sx, -sy, -sz), (sx, sy, -sz), (sx, sy, sz), (sx, -sy, sz)]),
            ((-1, 0, 0), [(-sx, sy, -sz), (-sx, -sy, -sz), (-sx, -sy, sz), (-sx, sy, sz)]),
            ((0, 1, 0), [(sx, sy, -sz), (-sx, sy, -sz), (-sx, sy, sz), (sx, sy, sz)]),
            ((0, -1, 0), [(-sx, -sy, -sz), (sx, -sy, -sz), (sx, -sy, sz), (-sx, -sy, sz)]),
            ((0, 0, 1), [(sx, -sy, sz), (sx, sy, sz), (-sx, sy, sz), (-sx, -sy, sz)]),
            ((0, 0, -1), [(sx, sy, -sz), (sx, -sy, -sz), (-sx, -sy, -sz), (-sx, sy, -sz)]),
        ]
        positions, normals, uvs, indices = [], [], [], []
        for normal, corners in faces:
            start = len(positions) // 3
            for corner, uv in zip(corners, ((0, 0), (1, 0), (1, 1), (0, 1))):
                positions.extend((
                    corner[0] * cosine - corner[1] * sine + cx,
                    corner[0] * sine + corner[1] * cosine + cy,
                    corner[2] + cz,
                ))
                normals.extend((
                    normal[0] * cosine - normal[1] * sine,
                    normal[0] * sine + normal[1] * cosine,
                    normal[2],
                ))
                uvs.extend(uv)
            indices.extend((start, start + 1, start + 2, start, start + 2, start + 3))
        self.add_primitive(positions, normals, uvs, indices, material)

    def add_cylinder(self, x, y, base_z, radius, height, material, segments=24):
        positions, normals, uvs, indices = [], [], [], []
        top_z = base_z + height
        for i in range(segments):
            a0 = math.tau * i / segments
            a1 = math.tau * (i + 1) / segments
            v0 = (math.cos(a0), math.sin(a0))
            v1 = (math.cos(a1), math.sin(a1))
            start = len(positions) // 3
            for vx, vy, vz, nx, ny, u, v in (
                (v0[0], v0[1], base_z, v0[0], v0[1], i / segments, 0),
                (v1[0], v1[1], base_z, v1[0], v1[1], (i + 1) / segments, 0),
                (v1[0], v1[1], top_z, v1[0], v1[1], (i + 1) / segments, 1),
                (v0[0], v0[1], top_z, v0[0], v0[1], i / segments, 1),
            ):
                positions.extend((x + vx * radius, y + vy * radius, vz))
                normals.extend((nx, ny, 0.0))
                uvs.extend((u, v))
            indices.extend((start, start + 1, start + 2, start, start + 2, start + 3))
        self.add_primitive(positions, normals, uvs, indices, material)
        for z, normal_z, reverse in ((base_z, -1.0, True), (top_z, 1.0, False)):
            cap_positions, cap_normals, cap_uvs, cap_indices = [], [], [], []
            cap_positions.extend((x, y, z))
            cap_normals.extend((0.0, 0.0, normal_z))
            cap_uvs.extend((0.5, 0.5))
            for i in range(segments):
                angle = math.tau * i / segments
                cap_positions.extend((x + radius * math.cos(angle), y + radius * math.sin(angle), z))
                cap_normals.extend((0.0, 0.0, normal_z))
                cap_uvs.extend((0.5 + 0.5 * math.cos(angle), 0.5 + 0.5 * math.sin(angle)))
            for i in range(segments):
                first, second = i + 1, (i + 1) % segments + 1
                cap_indices.extend((0, second, first) if reverse else (0, first, second))
            self.add_primitive(cap_positions, cap_normals, cap_uvs, cap_indices, material)

    def finish(self, nodes, extras=None, cameras=None):
        uri = "data:application/octet-stream;base64," + base64.b64encode(self.binary).decode("ascii")
        document = {
            "asset": {"version": "2.0", "generator": "Drone Simulator in-house asset generator"},
            "scene": 0,
            "scenes": [{"nodes": list(range(len(nodes)))}],
            "nodes": nodes,
            "meshes": [{"name": self.name, "primitives": self.primitives}],
            "materials": self.materials,
            "textures": self.textures,
            "images": self.images,
            "samplers": self.samplers,
            "buffers": [{"uri": uri, "byteLength": len(self.binary)}],
            "bufferViews": self.buffer_views,
            "accessors": self.accessors,
        }
        if extras:
            document["asset"]["extras"] = extras
        if cameras:
            document["cameras"] = cameras
        (ASSET_DIR / f"{self.name}.gltf").write_text(
            json.dumps(document, separators=(",", ":")) + "\n",
            encoding="utf-8",
        )
        self.write_glb(document)

    def write_glb(self, document):
        glb_document = {
            **document,
            "images": [dict(image) for image in document.get("images", [])],
            "bufferViews": list(document.get("bufferViews", [])),
        }
        binary = bytearray(self.binary)

        for image in glb_document["images"]:
            metadata, encoded = image.pop("uri").split(",", 1)
            mime_type = metadata[5:].split(";", 1)[0]
            image_data = base64.b64decode(encoded)
            while len(binary) % 4:
                binary.append(0)
            image["bufferView"] = len(glb_document["bufferViews"])
            image["mimeType"] = mime_type
            glb_document["bufferViews"].append({
                "buffer": 0,
                "byteOffset": len(binary),
                "byteLength": len(image_data),
            })
            binary.extend(image_data)

        glb_document["buffers"] = [{"byteLength": len(binary)}]
        json_chunk = json.dumps(glb_document, separators=(",", ":")).encode("utf-8")
        json_chunk += b" " * (-len(json_chunk) % 4)
        binary_chunk = bytes(binary)
        binary_chunk += b"\0" * (-len(binary_chunk) % 4)
        total_length = 12 + 8 + len(json_chunk) + 8 + len(binary_chunk)
        glb = (
            struct.pack("<4sII", b"glTF", 2, total_length)
            + struct.pack("<II", len(json_chunk), 0x4E4F534A)
            + json_chunk
            + struct.pack("<II", len(binary_chunk), 0x004E4942)
            + binary_chunk
        )
        (ASSET_DIR / f"{self.name}.glb").write_bytes(glb)


def hill(x, y):
    def bump(cx, cy, height, width):
        return height * math.exp(-((x - cx) ** 2 + (y - cy) ** 2) / width)
    return bump(1.8, 3.5, 1.5, 4.5) + bump(5.8, -2.8, 1.2, 5.0) + bump(10.0, 3.7, 1.7, 3.5)


def generate_level():
    builder = GltfBuilder("hill-course")
    ground_material = builder.add_material(
        "Textured grass and soil",
        [1, 1, 1, 1],
        png_data_uri(32, 32, terrain_pixel),
        roughness=1.0,
    )
    column_material = builder.add_material(
        "Textured concrete columns",
        [1, 1, 1, 1],
        png_data_uri(32, 32, concrete_pixel),
        metallic=0.08,
        roughness=0.84,
    )
    heat_beacon_material = builder.add_material(
        "Thermal test target beacon",
        [1.0, 0.24, 0.035, 1],
        png_data_uri(16, 16, lambda x, y: (245, 78 + (x + y) % 20, 18)),
        metallic=0.12,
        roughness=0.3,
        emissive=[0.9, 0.11, 0.01],
    )

    triangles = []
    for x in range(-6, 17):
        for y in range(-9, 10):
            p00 = (float(x), float(y), hill(x, y))
            p10 = (float(x + 1), float(y), hill(x + 1, y))
            p01 = (float(x), float(y + 1), hill(x, y + 1))
            p11 = (float(x + 1), float(y + 1), hill(x + 1, y + 1))
            triangles.extend(((p00, p10, p11), (p00, p11, p01)))
    builder.triangle_mesh(triangles, ground_material, uv_scale=0.35)

    columns = ((4.8, -1.6, 0.35, 2.8), (8.8, 1.6, 0.35, 3.1), (11.0, -2.5, 0.4, 2.2))
    for index, (x, y, radius, height) in enumerate(columns):
        base_z = hill(x, y)
        builder.add_cylinder(x, y, base_z, radius, height, column_material)
        if index == len(columns) - 1:
            builder.add_cylinder(
                x, y, base_z + height, radius * 0.48, 0.14, heat_beacon_material, segments=16,
            )
    builder.finish(
        [{"mesh": 0, "name": "Hilly waypoint course with concrete columns"}],
        extras={
            "coordinateSystem": "right-handed; X forward, Y right, Z up",
            "surfaceMaterials": ["grass-soil", "concrete"],
            "prototypeGeometry": True,
        },
    )


def generate_wind_tunnel():
    builder = GltfBuilder("wind-tunnel")
    frame_material = builder.add_material(
        "Wind tunnel structural frame",
        [0.72, 0.79, 0.84, 1],
        png_data_uri(32, 32, concrete_pixel),
        metallic=0.55,
        roughness=0.48,
    )
    accent_material = builder.add_material(
        "Airflow direction markings",
        [0.12, 0.72, 0.86, 1],
        png_data_uri(16, 16, lambda x, y: (35 + (x + y) % 4 * 4, 156 + (x + y) % 4 * 4, 184 + (x + y) % 4 * 4)),
        metallic=0.18,
        roughness=0.5,
    )
    floor_material = builder.add_material(
        "Wind tunnel floor",
        [0.72, 0.75, 0.76, 1],
        png_data_uri(32, 32, concrete_pixel),
        metallic=0.05,
        roughness=0.92,
    )
    builder.add_box((0, 0, -0.12), (10.4, 3.8, 0.24), floor_material)

    for y in (-1.62, 1.62):
        builder.add_box((0, y, 0.12), (9.6, 0.14, 0.18), frame_material)
        builder.add_box((0, y, 3.25), (9.6, 0.12, 0.12), frame_material)

    for x in (-4.65, -2.35, 0.0, 2.35, 4.65):
        for y in (-1.62, 1.62):
            builder.add_box((x, y, 1.68), (0.12, 0.12, 3.2), frame_material)
        for z in (0.12, 3.25):
            builder.add_box((x, 0, z), (0.12, 3.36, 0.12), frame_material)

    for x in (-4.45, 4.45):
        builder.add_box((x, 0, 0.02), (0.3, 2.9, 0.025), accent_material)
    for index in range(9):
        x = -3.9 + index * 0.975
        builder.add_box((x, 0, 0.012), (0.45, 0.09, 0.018), accent_material)

    builder.finish(
        [{"mesh": 0, "name": "Open-frame wind tunnel and test section"}],
        extras={
            "assetType": "test-level",
            "scenario": "wind-tunnel",
            "testSectionDimensionsMeters": [9.3, 3.24, 3.2],
            "flowAxis": "X",
            "prototypeGeometry": True,
        },
    )


def generate_drone():
    builder = GltfBuilder("quadcopter")
    frame_material = builder.add_material(
        "Carbon composite frame", [0.12, 0.18, 0.22, 1],
        png_data_uri(16, 16, lambda x, y: (34 + (x + y) % 4 * 4, 49 + (x + y) % 4 * 4, 58 + (x + y) % 4 * 4)),
        metallic=0.38, roughness=0.56,
    )
    motor_material = builder.add_material(
        "Electric motor housings", [0.68, 0.76, 0.81, 1],
        png_data_uri(16, 16, lambda x, y: (116 + (x * y) % 20, 133 + (x * y) % 20, 142 + (x * y) % 20)),
        metallic=0.72, roughness=0.36,
    )
    rotor_material = builder.add_material(
        "Polymer propellers", [0.09, 0.69, 0.82, 1],
        png_data_uri(16, 16, drone_pixel),
        metallic=0.12, roughness=0.42,
    )
    battery_material = builder.add_material(
        "Battery pack", [0.85, 0.47, 0.17, 1],
        png_data_uri(16, 16, lambda x, y: (157 + (x + y) % 18, 71 + (x + y) % 18, 27 + (x + y) % 10)),
        metallic=0.06, roughness=0.82,
    )
    spotlight_material = builder.add_material(
        "Forward spotlight emitter", [0.72, 0.86, 1, 1],
        png_data_uri(16, 16, lambda x, y: (198, 222, 255)),
        metallic=0.0, roughness=0.24, emissive=[0.72, 0.86, 1.0],
    )
    positions = ((0.18, 0.18), (0.18, -0.18), (-0.18, 0.18), (-0.18, -0.18))
    for x, y in positions:
        length = math.hypot(x, y)
        angle = math.atan2(y, x)
        builder.add_box(
            (x / 2, y / 2, 0),
            (length + 0.04, 0.045, 0.035),
            frame_material,
            rotation=angle,
        )
    builder.add_box((0, 0, 0.018), (0.17, 0.13, 0.055), frame_material)
    builder.add_box((-0.025, 0, 0.07), (0.16, 0.09, 0.085), battery_material)
    builder.add_box((0.14, 0, 0.085), (0.045, 0.04, 0.025), spotlight_material)
    for x, y in positions:
        builder.add_cylinder(x, y, 0.025, 0.055, 0.055, motor_material, segments=16)
        builder.add_box(
            (x, y, 0.09),
            (0.26, 0.024, 0.009),
            rotor_material,
            rotation=math.pi / 2 if x * y < 0 else 0.0,
        )
    builder.finish(
        [
            {"mesh": 0, "name": "Generic 5-inch quadcopter prototype"},
            {
                "camera": 0,
                "name": "Forward flight camera",
                "translation": [0.11, 0.0, 0.075],
                "rotation": [0.5, -0.5, -0.5, 0.5],
            },
        ],
        extras={
            "assetType": "drone",
            "productClass": "generic-simulated-prototype",
            "massKg": 1.2,
            "coordinateSystem": "right-handed; X forward, Y right, Z up",
            "dimensionsMeters": [0.62, 0.62, 0.13],
            "prototypeGeometry": True,
        },
        cameras=[{
            "name": "Forward flight camera",
            "type": "perspective",
            "perspective": {
                "aspectRatio": 1.777778,
                "yfov": 1.047198,
                "znear": 0.035,
                "zfar": 120.0,
            },
        }],
    )


def generate_tracked_vehicle():
    builder = GltfBuilder("tracked-vehicle")
    armor = builder.add_material(
        "Olive protective armor",
        [0.35, 0.43, 0.22, 1],
        png_data_uri(16, 16, lambda x, y: (82 + (x * 5 + y * 3) % 18, 101 + (x * 3 + y * 7) % 20, 49 + (x * 2 + y * 5) % 16)),
        metallic=0.42,
        roughness=0.76,
    )
    track = builder.add_material(
        "Continuous rubber tracks",
        [0.12, 0.15, 0.14, 1],
        png_data_uri(16, 16, lambda x, y: (35 + (x + y) % 8, 40 + (x + y) % 8, 37 + (x + y) % 8)),
        metallic=0.08,
        roughness=0.94,
    )
    sensor = builder.add_material(
        "Depth and thermal sensor glass",
        [0.16, 0.68, 0.77, 1],
        png_data_uri(16, 16, lambda x, y: (37, 178 + (x + y) % 20, 198 + (x + y) % 22)),
        metallic=0.24,
        roughness=0.28,
        emissive=[0.04, 0.2, 0.23],
    )
    detail = builder.add_material(
        "Chassis details",
        [0.62, 0.65, 0.52, 1],
        png_data_uri(16, 16, lambda x, y: (130 + (x + y) % 16, 136 + (x + y) % 16, 113 + (x + y) % 16)),
        metallic=0.48,
        roughness=0.62,
    )

    builder.add_box((0, 0, 0.02), (0.86, 0.52, 0.32), armor)
    builder.add_box((-0.02, 0, 0.205), (0.48, 0.42, 0.12), detail)
    builder.add_box((0.12, 0, 0.305), (0.42, 0.34, 0.12), armor)
    builder.add_box((0.405, 0, 0.28), (0.075, 0.13, 0.07), sensor)
    for side in (-1, 1):
        y = side * 0.31
        builder.add_box((0, y, -0.02), (0.94, 0.16, 0.32), track)
        for x in (-0.34, -0.11, 0.12, 0.35):
            builder.add_box((x, y + side * 0.083, -0.14), (0.14, 0.035, 0.14), detail)
        for x in (-0.38, -0.28, -0.18, -0.08, 0.02, 0.12, 0.22, 0.32, 0.42):
            builder.add_box((x, y + side * 0.083, 0.005), (0.055, 0.018, 0.22), detail)
    builder.finish(
        [
            {"mesh": 0, "name": "Generic tracked inspection vehicle"},
            {
                "camera": 0,
                "name": "Forward RGB and depth camera",
                "translation": [0.46, 0.0, 0.34],
                "rotation": [0.5, -0.5, -0.5, 0.5],
            },
        ],
        extras={
            "assetType": "tracked-ground-vehicle",
            "productClass": "generic-simulated-prototype",
            "massKg": 18.0,
            "coordinateSystem": "right-handed; X forward, Y right, Z up",
            "dimensionsMeters": [1.02, 0.78, 0.56],
            "sensors": ["gps", "lidar", "rgb-depth-camera", "thermal-imager"],
            "prototypeGeometry": True,
        },
        cameras=[{
            "name": "Forward RGB and depth camera",
            "type": "perspective",
            "perspective": {
                "aspectRatio": 1.777778,
                "yfov": 1.047198,
                "znear": 0.08,
                "zfar": 40.0,
            },
        }],
    )


if __name__ == "__main__":
    ASSET_DIR.mkdir(parents=True, exist_ok=True)
    generate_level()
    generate_wind_tunnel()
    generate_drone()
    generate_tracked_vehicle()
    print("Generated bundled hill-course, wind-tunnel, quadcopter, and tracked vehicle glTF assets")
