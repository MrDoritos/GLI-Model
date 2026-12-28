"""Headless Blender script to export the custom Mk5 VW Jetta GLI from GLI Model7.blend
(or real_data_test.blend) into a normalized, web-ready GLB and companion JSON manifest.

Usage:
    /usr/local/blender/blender --background "GLI Model7.blend" \
        --python simulation/tools/export_car.py -- \
        [--output simulation/public/models/gli_car.glb] \
        [--manifest simulation/public/models/car_manifest.json] \
        [--high-res]

Notes:
- Never modifies or saves any source .blend file.
- For GLI Model7.blend, exports curated Exterior, Interior (dash, seats, carpet, pedals,
  shifter, cluster, steering wheel), Exhaust, Engine/Intake/Shift-Linkage, and balanced
  Wheel/Rotor assemblies while excluding photogrammetry scans, camera rigs, and helpers.
- Closes the Hood around 'Hood Pivot Empty' and exports it inside a pivoted 'HoodPivot'
  node so the simulation can smoothly open/close the hood to inspect the engine bay.
- Groups steering wheel parts under a pivoted 'SteeringWheel' node aligned to
  'Steering Wheel Empty 2' so the wheel rotates live with steering input.
- Normalizes scale so the wheelbase matches real-world Mk5 VW Jetta GLI (2.578 m).
- Splits merged wheel meshes into Wheel_FL, Wheel_FR, Wheel_RL, Wheel_RR aligned to the
  exact local matrix of 'tireeempyty' / 'Rim 2 Empty' so wheels spin with <0.5 mm runout.
- Keys materials by (name, library) to avoid cross-library collisions and preserves image
  textures (instrument cluster dial face, intake filter) inside the GLB.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

import bmesh
import bpy
from mathutils import Matrix, Quaternion, Vector

TARGET_WHEELBASE_M = 2.578  # Mk5 VW Jetta GLI (A5/1K platform, 2.0T FSI BPY)
WHEEL_SOURCE_NAMES = ("Tire Basic", "Rim", "Rim 2", "Rim Center Cap", "Rim 2 Center Cap", "Bolts")
FRONT_ONLY_WHEEL_SOURCE_NAMES = ("Brake Rotor", "Rotor Alignment Circle")
REAR_WHEEL_SOURCE_NAMES = ("Rear Tire Basic", "Rear Rims", "Rear Rim Center Cap", "Rear Bolts", "Rear Brake Rotor")
ALL_WHEEL_SOURCE_NAMES = WHEEL_SOURCE_NAMES + FRONT_ONLY_WHEEL_SOURCE_NAMES + REAR_WHEEL_SOURCE_NAMES
EXPORT_COLLECTION_NAME = "__SimExport"
MAX_RAW_POLYS = 300_000

# Explicit helper/duplicate/broken objects to skip even if hide_render=False
HELPER_BLOCKLIST: Set[str] = {
    "For Cursor",
    "nov gli for cursor",
    "Rotating Assembly Alignment Cylinder",
    "Crank Stroke Circle",
    "Fender alignment",
    "Front Seat Top",       # already boolean-unioned into Front Seat Bottom
    "Front Seat Headrest",  # already boolean-unioned into Front Seat Bottom
    "RPM Ring",
    "Temp Ring",
    "BézierCurve.004",
    "BézierCurve.005",
    "BézierCurve.006",
    "Shift Cable 1 Bezier",
    "Shift Cable 2 Bezier",
}

STEERING_WHEEL_PARTS: Set[str] = {
    "Steering Wheel 2",
    "Steering Wheel Airbag",
    "Steering Wheel Airbag Emblem",
    "Steering Wheel Airbag Holder",
    "Steering Wheel Buttons",
    "Steering Wheel Emblem",
    "Steering Column Cover",
}

INTERIOR_DETAIL_OBJECTS: Set[str] = {
    "Pedal Face",
    "Clutch Pedal Arm",
    "Front Seat Adjustment",
    "Cube",
    "Cylinder.002",
    "Cylinder.004",
    "Cylinder.005",
    "Trunk Piston",
    "Trunk Piston Cylinder",
    "Trunk Hinge",
    "Cylinder.003",
}

CABIN_SHIFTER_OBJECTS: Set[str] = {
    "Shifter Shaft",
    "Shifter Ball",
    "Shift Boot",
    "Shifter Inner Shaft",
}

ANIMATED_ENGINE_SOURCE_NAMES: Set[str] = {
    "Pistons",
    "Crank Pulley",
    "Camshaft Gear",
    "Stroke Conrod",
}

GROUP_NODE_NAMES: Dict[str, str] = {
    "exterior": "Grp_Exterior",
    "interior": "Grp_Interior",
    "interiorDetail": "Grp_InteriorDetail",
    "exhaust": "Grp_Exhaust",
    "engine": "Grp_Engine",
    "underbody": "Grp_Underbody",
}

# Per-object triangle budgets for standard web LOD (skipped when --high-res is passed).
CHASSIS_TRI_CAPS: Dict[str, int] = {
    # Exterior
    "Body": 55_000,
    "Front Bumper": 26_000,
    "Front Doors": 22_000,
    "Rear Doors": 22_000,
    "Rear Facia": 18_000,
    "Rear Facia.001": 16_000,
    "Headlight 2": 16_000,
    "Headlight Lamps": 12_000,
    "Headlight 2 Interior": 10_000,
    "Mirror Body": 8_000,
    "Mirror To Door": 6_000,
    "Trunk": 18_000,
    "Trunk Piston": 5_000,
    "Trunk Piston Cylinder": 4_000,
    "Trunk Hinge": 4_000,
    "Emblem": 5_000,
    "Bulb": 5_000,
    "Cylinder.004": 4_000,
    # Interior (Priority 1)
    "Floorpan/carpet": 18_000,
    "Mirrorable Console": 14_000,
    "Dash": 20_000,
    "Front Seat Bottom": 24_000,
    "Back Seat Top": 16_000,
    "Back Seat Bottom": 14_000,
    "A pillar cover": 8_000,
    "Pedal Face": 12_000,
    "Clutch Pedal Arm": 4_000,
    "Steering Wheel 2": 12_000,
    "Steering Wheel Airbag": 8_000,
    "Shifter Ball": 5_000,
    # Exhaust (Priority 2)
    "Exhaust Curve": 10_000,
    "Exhaust Tips Y": 4_500,
    "Exhaust Tips Wye": 4_500,
    "Exhaust Tips": 3_600,
    "Muffer": 3_200,
    "Resonator": 500,
    # Engine / Intake / Shifter / Suspension (Priority 3)
    "Pistons": 12_000,
    "Cylinder Head Faces, Array": 14_000,
    "Intake Faces, Array": 8_000,
    "Valve Cover": 10_000,
    "Crank Pulley": 3_500,
    "Alternator Bracket": 4_000,
    "Steering tie rod": 4_000,
    "Plane.006": 4_000,
    "Circle": 2_000,
    "Circle.001": 2_000,
    "Shift Fork Inside rubber": 3_000,
    "Shift Fork Inside rubber.001": 3_000,
}
DEFAULT_CHASSIS_TRI_CAP = 15_000

WHEEL_PART_TRI_CAPS: Dict[str, Optional[int]] = {
    "Tire Basic": None,          # already ~1,920 tris per wheel
    "Rim": 12_000,
    "Rim 2": 12_000,
    "Rim Center Cap": 1_500,
    "Rim 2 Center Cap": 1_500,
    "Bolts": 1_200,
    "Brake Rotor": 3_500,
    "Rotor Alignment Circle": 3_500,
    "Rear Tire Basic": None,
    "Rear Rims": 12_000,
    "Rear Rim Center Cap": 1_500,
    "Rear Bolts": 1_200,
    "Rear Brake Rotor": 3_500,
}

# Disambiguate linked-library AND localized material names that collide with local materials
MATERIAL_NAME_MAP: Dict[Tuple[str, str], str] = {
    ("Material", "instruments.blend"): "Cluster Gauge Face",
    ("Material.008", "local"): "Cluster Gauge Face",
    ("Material.002", "local"): "Airbag Trim",
    ("Material.012", "gearbox test4.blend"): "Gearbox Dark Metal",
    ("Material.017", "gearbox test4.blend"): "Shifter Rubber",
    ("Material.017", "local"): "Shifter Rubber",
    ("Material.019", "gearbox test4.blend"): "Intake Pipe",
    ("Material.019", "local"): "Intake Pipe",
    ("Material.020", "gearbox test4.blend"): "Intake Filter",
    ("Material.020", "local"): "Intake Filter",
    ("Material.021", "gearbox test4.blend"): "Intake Filter Cap",
    ("Material.021", "local"): "Intake Filter Cap",
    ("Material.022", "gearbox test4.blend"): "Intake Filter Trim",
    ("Material.022", "local"): "Intake Filter Trim",
    ("Material.023", "gearbox test4.blend"): "Shift Bolt Bronze",
    ("Material.023", "local"): "Shift Bolt Bronze",
    ("Material.027", "gearbox test4.blend"): "Shift Boot Leather",
    ("Material.027", "local"): "Shift Boot Leather",
}

# Fallback material names for untextured meshes
OBJECT_DEFAULT_MATERIAL: Dict[str, str] = {
    "Bolts": "Lug Bolt",
    "Rear Bolts": "Lug Bolt",
    "Front Seat Adjustment": "Interior ABS Black",
    "Temp Back": "Matte Cluster Plastic",
    "Digital screen": "Cluster Screen",
    "Shift Cable 1 Steel Cable": "stamped steel",
    "Shift Cable 2 Steel Cable": "stamped steel",
}

# Clean glTF 2.0 Principled BSDF definitions (respecting dielectric metalness=0 vs true metals)
MATERIAL_SPECS: Dict[str, Dict] = {
    # Exterior paints & glass
    "New Paint": {
        "color": (0.27, 0.29, 0.33, 1.0),  # Platinum Gray Metallic (LD7X)
        "metallic": 0.82,
        "roughness": 0.20,
        "coat": 1.0,
    },
    "Paint": {
        "color": (0.27, 0.29, 0.33, 1.0),
        "metallic": 0.82,
        "roughness": 0.20,
        "coat": 1.0,
    },
    "Material.012": {
        "color": (0.27, 0.29, 0.33, 1.0),
        "metallic": 0.82,
        "roughness": 0.20,
        "coat": 1.0,
    },
    "Tinted Glass": {
        "color": (0.58, 0.64, 0.62, 1.0),
        "metallic": 0.0,
        "roughness": 0.03,
        "alpha": 0.22,
    },
    "New Tinted Glass": {
        "color": (0.60, 0.70, 0.62, 1.0),
        "metallic": 0.0,
        "roughness": 0.03,
        "alpha": 0.22,
    },
    "Clear Plastic": {
        "color": (0.90, 0.94, 1.0, 1.0),
        "metallic": 0.0,
        "roughness": 0.03,
        "alpha": 0.10,
    },
    "Xenon Lens": {
        "color": (0.88, 0.93, 1.0, 1.0),
        "metallic": 0.0,
        "roughness": 0.04,
        "alpha": 0.28,
    },
    "Xenon Bulb": {
        "color": (0.82, 0.90, 1.0, 1.0),
        "metallic": 0.0,
        "roughness": 0.1,
        "emission": (0.62, 0.78, 1.0, 1.0),
        "emission_strength": 4.5,
    },
    "Material.004": {
        "color": (0.47, 0.02, 0.03, 1.0),
        "metallic": 0.0,
        "roughness": 0.14,
        "coat": 1.0,
        "emission": (1.0, 0.07, 0.07, 1.0),
        "emission_strength": 1.0,
    },
    "Glossy Black (Mirror Body)": {
        "color": (0.03, 0.032, 0.04, 1.0),
        "metallic": 0.0,
        "roughness": 0.08,
        "coat": 1.0,
    },
    "Mirror": {
        "color": (0.94, 0.96, 0.98, 1.0),
        "metallic": 1.0,
        "roughness": 0.03,
    },
    "Mirror.001": {
        "color": (0.94, 0.96, 0.98, 1.0),
        "metallic": 1.0,
        "roughness": 0.03,
    },
    "Matte Plastic": {
        "color": (0.05, 0.052, 0.06, 1.0),
        "metallic": 0.0,
        "roughness": 0.74,
    },
    "Rear Facia": {
        "color": (0.04, 0.042, 0.048, 1.0),
        "metallic": 0.0,
        "roughness": 0.58,
    },
    "Indicator Orange/Frosted": {
        "color": (0.72, 0.74, 0.76, 1.0),
        "metallic": 0.0,
        "roughness": 0.48,
        "coat": 0.7,
    },
    "Wheelwell Carpet": {
        "color": (0.045, 0.045, 0.05, 1.0),
        "metallic": 0.0,
        "roughness": 0.95,
    },
    # Wheels, brakes, hitch
    "Rim": {
        "color": (0.66, 0.69, 0.72, 1.0),
        "metallic": 0.90,
        "roughness": 0.20,
        "coat": 0.75,
        "transmission": 0.0,
    },
    "Tire": {
        "color": (0.045, 0.046, 0.052, 1.0),
        "metallic": 0.0,
        "roughness": 0.84,
    },
    "Old Tire": {
        "color": (0.06, 0.06, 0.065, 1.0),
        "metallic": 0.0,
        "roughness": 0.84,
    },
    "Rotor Face": {
        "color": (0.54, 0.56, 0.60, 1.0),
        "metallic": 0.88,
        "roughness": 0.30,
    },
    "Lug Bolt": {
        "color": (0.68, 0.70, 0.74, 1.0),
        "metallic": 0.92,
        "roughness": 0.22,
    },
    "hitch holder": {
        "color": (0.05, 0.05, 0.055, 1.0),
        "metallic": 0.0,
        "roughness": 0.55,
    },
    "hitch ball": {
        "color": (0.66, 0.67, 0.70, 1.0),
        "metallic": 0.96,
        "roughness": 0.22,
    },
    "Material": {
        "color": (0.78, 0.80, 0.84, 1.0),
        "metallic": 0.96,
        "roughness": 0.16,
    },
    "Material.001": {
        "color": (0.24, 0.24, 0.26, 1.0),
        "metallic": 0.78,
        "roughness": 0.36,
    },
    # Exhaust
    "exhaust": {
        "color": (0.30, 0.26, 0.23, 1.0),
        "metallic": 0.76,
        "roughness": 0.44,
    },
    "exhaust tips": {
        "color": (0.78, 0.80, 0.84, 1.0),
        "metallic": 0.96,
        "roughness": 0.16,
    },
    # Interior dielectrics (strictly non-metallic)
    "Soft Touch Plastic Interior": {
        "color": (0.105, 0.112, 0.130, 1.0),
        "metallic": 0.0,
        "roughness": 0.62,
    },
    "Soft Touch 2": {
        "color": (0.085, 0.092, 0.110, 1.0),
        "metallic": 0.0,
        "roughness": 0.52,
    },
    "Seat Material": {
        "color": (0.12, 0.115, 0.11, 1.0),
        "metallic": 0.0,
        "roughness": 0.78,
    },
    "Floorpan Carpet": {
        "color": (0.07, 0.074, 0.085, 1.0),
        "metallic": 0.0,
        "roughness": 0.95,
    },
    "Lighter Carpet": {
        "color": (0.24, 0.26, 0.29, 1.0),
        "metallic": 0.0,
        "roughness": 0.90,
    },
    "Steering Wheel Flat": {
        "color": (0.068, 0.072, 0.085, 1.0),
        "metallic": 0.0,
        "roughness": 0.42,
    },
    "Steering Wheel Dots": {
        "color": (0.085, 0.092, 0.11, 1.0),
        "metallic": 0.0,
        "roughness": 0.58,
    },
    "Interior ABS Black": {
        "color": (0.075, 0.08, 0.095, 1.0),
        "metallic": 0.0,
        "roughness": 0.58,
    },
    "Airbag Trim": {
        "color": (0.075, 0.08, 0.095, 1.0),
        "metallic": 0.0,
        "roughness": 0.58,
    },
    "Pedal Rubber": {
        "color": (0.078, 0.082, 0.095, 1.0),
        "metallic": 0.0,
        "roughness": 0.82,
    },
    "Pedal Metal": {
        "color": (0.74, 0.77, 0.80, 1.0),
        "metallic": 0.92,
        "roughness": 0.26,
    },
    "Shift Boot Leather": {
        "color": (0.082, 0.086, 0.10, 1.0),
        "metallic": 0.0,
        "roughness": 0.56,
    },
    "Shiffter Gloss Top": {
        "color": (0.05, 0.055, 0.07, 1.0),
        "metallic": 0.0,
        "roughness": 0.10,
        "coat": 1.0,
    },
    "Shifter Rubber": {
        "color": (0.07, 0.07, 0.08, 1.0),
        "metallic": 0.0,
        "roughness": 0.85,
    },
    # Instrument cluster
    "Cluster Gauge Face": {
        "color": (0.95, 0.96, 0.98, 1.0),
        "metallic": 0.0,
        "roughness": 0.35,
    },
    "Cluster Glow": {
        "color": (1.0, 0.12, 0.14, 1.0),
        "metallic": 0.0,
        "roughness": 0.2,
        "emission": (1.0, 0.10, 0.12, 1.0),
        "emission_strength": 2.2,
    },
    "Cluster Screen": {
        "color": (0.10, 0.035, 0.045, 1.0),
        "metallic": 0.0,
        "roughness": 0.22,
        "emission": (0.72, 0.11, 0.11, 1.0),
        "emission_strength": 0.45,
    },
    "Matte Cluster Plastic": {
        "color": (0.075, 0.08, 0.095, 1.0),
        "metallic": 0.0,
        "roughness": 0.58,
    },
    "Matte Cluster Chrome": {
        "color": (0.78, 0.80, 0.84, 1.0),
        "metallic": 0.92,
        "roughness": 0.20,
    },
    # Engine, Intake, Shifter Linkage, Suspension
    "Engine Aluminum Alloy": {
        "color": (0.60, 0.63, 0.67, 1.0),
        "metallic": 0.84,
        "roughness": 0.38,
    },
    "cast allu": {
        "color": (0.49, 0.51, 0.55, 1.0),
        "metallic": 0.78,
        "roughness": 0.56,
    },
    "Oil Safe Engine Plastic": {
        "color": (0.08, 0.082, 0.09, 1.0),
        "metallic": 0.0,
        "roughness": 0.68,
    },
    "Intake Pipe": {
        "color": (0.36, 0.39, 0.43, 1.0),
        "metallic": 0.85,
        "roughness": 0.34,
    },
    "Intake Filter": {
        "color": (0.49, 0.11, 0.14, 1.0),
        "metallic": 0.0,
        "roughness": 0.85,
    },
    "Intake Filter Cap": {
        "color": (0.08, 0.082, 0.09, 1.0),
        "metallic": 0.0,
        "roughness": 0.40,
    },
    "Intake Filter Trim": {
        "color": (0.10, 0.105, 0.11, 1.0),
        "metallic": 0.0,
        "roughness": 0.62,
    },
    "Shift Metal": {
        "color": (0.60, 0.48, 0.31, 1.0),
        "metallic": 0.76,
        "roughness": 0.40,
    },
    "Shift Bolt Bronze": {
        "color": (0.55, 0.36, 0.22, 1.0),
        "metallic": 0.82,
        "roughness": 0.38,
    },
    "Shifter Metallic": {
        "color": (0.72, 0.74, 0.78, 1.0),
        "metallic": 0.90,
        "roughness": 0.28,
    },
    "shifter shiny allu": {
        "color": (0.78, 0.80, 0.84, 1.0),
        "metallic": 0.92,
        "roughness": 0.22,
    },
    "Shift Pin": {
        "color": (0.76, 0.78, 0.82, 1.0),
        "metallic": 0.90,
        "roughness": 0.26,
    },
    "Shift Spring": {
        "color": (0.78, 0.80, 0.84, 1.0),
        "metallic": 0.95,
        "roughness": 0.22,
    },
    "stamped steel": {
        "color": (0.34, 0.35, 0.38, 1.0),
        "metallic": 0.80,
        "roughness": 0.48,
    },
    "Gearbox Dark Metal": {
        "color": (0.24, 0.25, 0.28, 1.0),
        "metallic": 0.78,
        "roughness": 0.48,
    },
    "Gas Piston": {
        "color": (0.14, 0.14, 0.16, 1.0),
        "metallic": 0.76,
        "roughness": 0.44,
    },
    "Gas Piston Cyl": {
        "color": (0.74, 0.76, 0.80, 1.0),
        "metallic": 0.94,
        "roughness": 0.18,
    },
    "Shift Tube Rubber": {
        "color": (0.12, 0.12, 0.13, 1.0),
        "metallic": 0.0,
        "roughness": 0.78,
    },
    "Shifter Link Plastic": {
        "color": (0.10, 0.10, 0.11, 1.0),
        "metallic": 0.0,
        "roughness": 0.58,
    },
    "Plastic Bushing": {
        "color": (0.78, 0.75, 0.52, 1.0),
        "metallic": 0.0,
        "roughness": 0.57,
    },
    "shifter nylon white": {
        "color": (0.82, 0.82, 0.80, 1.0),
        "metallic": 0.0,
        "roughness": 0.32,
    },
    "Cable Guide": {
        "color": (0.09, 0.085, 0.08, 1.0),
        "metallic": 0.0,
        "roughness": 0.65,
    },
}


def parse_args() -> argparse.Namespace:
    blend_dir = Path(bpy.data.filepath).resolve().parent if bpy.data.filepath else Path.cwd()
    default_out = blend_dir / "simulation" / "public" / "models" / "gli_car.glb"
    default_manifest = blend_dir / "simulation" / "public" / "models" / "car_manifest.json"

    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []

    parser = argparse.ArgumentParser(description="Export GLI car from Blender to GLB + manifest")
    parser.add_argument("--output", type=Path, default=default_out, help="Output GLB path")
    parser.add_argument("--manifest", type=Path, default=default_manifest, help="Output JSON manifest path")
    parser.add_argument("--high-res", action="store_true", help="Skip decimation for full-detail export")
    return parser.parse_args(argv)


def blender_to_gltf_vec(v: Vector) -> List[float]:
    """Blender (x, y, z) with Z-up, -Y-forward -> glTF (x, z, -y) with Y-up, +Z-forward."""
    return [round(float(v.x), 5), round(float(v.z), 5), round(float(-v.y), 5)]


def blender_to_gltf_quat(q: Quaternion) -> List[float]:
    """Convert a Blender Z-up rotation quaternion to glTF Y-up space [x, y, z, w]."""
    c = Matrix(((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)))
    m_gltf = c @ q.to_matrix() @ c.transposed()
    qg = m_gltf.to_quaternion().normalized()
    return [round(float(qg.x), 6), round(float(qg.y), 6), round(float(qg.z), 6), round(float(qg.w), 6)]


def count_tris(mesh: bpy.types.Mesh) -> int:
    return sum(max(0, len(p.vertices) - 2) for p in mesh.polygons)


def set_bsdf_input(bsdf: bpy.types.Node, name: str, value) -> None:
    inp = bsdf.inputs.get(name)
    if inp is not None:
        inp.default_value = value


def find_source_image(src_mat: Optional[bpy.types.Material]) -> Optional[bpy.types.Image]:
    """Locate a valid image texture inside a Blender material (if packed or readable)."""
    if src_mat is None or not src_mat.use_nodes or not src_mat.node_tree:
        return None
    for node in src_mat.node_tree.nodes:
        if node.type == "TEX_IMAGE" and node.image is not None:
            img = node.image
            if img.packed_file is not None or (img.has_data and img.size[0] > 0):
                return img
            # Attempt safe path check for unpacked textures
            try:
                resolved = Path(bpy.path.abspath(img.filepath, library=img.library))
                if resolved.is_file():
                    return img
            except Exception:
                pass
    return None


def material_cache_key(src_mat: Optional[bpy.types.Material], fallback_name: str = "Matte Plastic") -> Tuple[str, str]:
    if src_mat is None:
        return (fallback_name, "default")
    lib_name = src_mat.library.name if src_mat.library else "local"
    return (src_mat.name, lib_name)


def resolve_clean_material_name(key: Tuple[str, str]) -> str:
    if key in MATERIAL_NAME_MAP:
        return MATERIAL_NAME_MAP[key]
    return key[0]


def get_or_create_gltf_material(
    src_mat: Optional[bpy.types.Material],
    cache: Dict[Tuple[str, str], Tuple[str, bpy.types.Material]],
    fallback_name: str = "Matte Plastic",
) -> bpy.types.Material:
    key = material_cache_key(src_mat, fallback_name)
    if key in cache:
        return cache[key][1]

    clean_name = resolve_clean_material_name(key)
    # Reuse any already-created export material with the exact same clean name
    # (prevents duplicates when untextured fallback meshes share a name with a real material)
    for existing_clean, existing_mat in cache.values():
        if existing_clean == clean_name:
            cache[key] = (existing_clean, existing_mat)
            return existing_mat
    spec = MATERIAL_SPECS.get(clean_name)
    if spec is None:
        color = (0.35, 0.36, 0.38, 1.0)
        metallic = 0.0
        roughness = 0.55
        if src_mat and src_mat.use_nodes and src_mat.node_tree:
            for node in src_mat.node_tree.nodes:
                if node.type == "BSDF_PRINCIPLED":
                    bc = node.inputs.get("Base Color")
                    if bc and not bc.is_linked:
                        color = tuple(bc.default_value)
                    met = node.inputs.get("Metallic")
                    if met and not met.is_linked:
                        metallic = float(met.default_value)
                    rgh = node.inputs.get("Roughness")
                    if rgh and not rgh.is_linked:
                        roughness = float(rgh.default_value)
                    break
        spec = {"color": color, "metallic": metallic, "roughness": roughness}

    export_mat = bpy.data.materials.new(name=f"__exp_{clean_name}_{len(cache)}")
    export_mat.use_nodes = True
    nt = export_mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    out.location = (350, 0)
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (0, 0)
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

    set_bsdf_input(bsdf, "Base Color", spec.get("color", (0.5, 0.5, 0.5, 1.0)))
    set_bsdf_input(bsdf, "Metallic", spec.get("metallic", 0.0))
    set_bsdf_input(bsdf, "Roughness", spec.get("roughness", 0.5))
    set_bsdf_input(bsdf, "Transmission Weight", spec.get("transmission", 0.0))

    # Preserve image textures for instrument cluster dial face and intake filter
    if clean_name in ("Cluster Gauge Face", "Intake Filter"):
        src_img = find_source_image(src_mat)
        if src_img is not None:
            tex_node = nt.nodes.new("ShaderNodeTexImage")
            tex_node.location = (-320, 0)
            tex_node.image = src_img
            nt.links.new(tex_node.outputs["Color"], bsdf.inputs["Base Color"])

    if "coat" in spec:
        set_bsdf_input(bsdf, "Coat Weight", spec["coat"])
        set_bsdf_input(bsdf, "Coat Roughness", 0.04)

    alpha = spec.get("alpha", 1.0)
    set_bsdf_input(bsdf, "Alpha", alpha)
    if alpha < 0.999 and hasattr(export_mat, "blend_method"):
        export_mat.blend_method = "BLEND"
    if alpha < 0.999 and hasattr(export_mat, "shadow_method"):
        export_mat.shadow_method = "NONE"

    if "emission" in spec:
        set_bsdf_input(bsdf, "Emission Color", spec["emission"])
        set_bsdf_input(bsdf, "Emission Strength", spec.get("emission_strength", 1.0))

    cache[key] = (clean_name, export_mat)
    return export_mat


def apply_decimate(obj: bpy.types.Object, target_tris: int) -> None:
    current = count_tris(obj.data)
    if current <= target_tris or target_tris <= 0:
        return
    ratio = max(0.02, min(1.0, target_tris / float(current)))
    mod = obj.modifiers.new(name="ExportDecimate", type="DECIMATE")
    mod.decimate_type = "COLLAPSE"
    mod.ratio = ratio
    mod.use_collapse_triangulate = True

    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.modifier_apply(modifier=mod.name)


GLASS_MATERIAL_NAMES = {"New Tinted Glass", "Tinted Glass", "Clear Plastic"}
TEXTURED_MATERIAL_NAMES = {"Cluster Gauge Face", "Intake Filter"}
ANIMATED_NODE_PREFIXES = ("Susp_", "Wheel_", "Cluster", "Hood")
ANIMATED_EXACT_NAMES = {
    "Hood",
    "HoodPivot",
    "SteeringWheel",
    "EngineCrankPulley",
    "EngineCamGear",
    "EnginePistons_14",
    "EnginePistons_23",
    "EngineConrod",
}
TIE_ROD_TRI_CAP = 4_000


def merge_static_group_children(
    group_nodes: Dict[str, bpy.types.Object],
    export_col: bpy.types.Collection,
) -> Tuple[int, int]:
    """
    Merge static direct mesh children inside each Grp_* node so shared materials
    collapse into far fewer glTF primitives (draw calls).
    - Keeps animated/pivoted nodes (Hood, SteeringWheel, Cluster needles, Engine
      internals, Susp_*, Wheel_*) untouched.
    - Keeps glass-bearing meshes separate from opaque meshes so CarModel can
      assign renderOrder=2 and castShadow=false strictly to glass.
    - Keeps textured meshes (Cluster Gauge Face, Intake Filter) untouched to
      preserve UV layers verbatim.
    """
    before_total = 0
    after_total = 0
    print("\n=== Merging Static Group Meshes ===")
    for g_key, g_node in group_nodes.items():
        candidates = [
            obj
            for obj in list(g_node.children)
            if obj.type == "MESH"
            and len(obj.children) == 0
            and obj.name not in ANIMATED_EXACT_NAMES
            and obj.name not in STEERING_WHEEL_PARTS
            and not obj.name.startswith(ANIMATED_NODE_PREFIXES)
        ]
        if not candidates:
            continue
        before_total += len(candidates)

        # Ensure mixed glass+opaque meshes are split by material first
        classified_opaque: List[bpy.types.Object] = []
        classified_glass: List[bpy.types.Object] = []
        untouched: List[bpy.types.Object] = []

        for obj in candidates:
            mat_names = {m.name for m in obj.data.materials if m is not None}
            if mat_names & TEXTURED_MATERIAL_NAMES:
                untouched.append(obj)
                continue
            has_glass = bool(mat_names & GLASS_MATERIAL_NAMES)
            has_opaque = bool(mat_names - GLASS_MATERIAL_NAMES) or len(mat_names) == 0
            if has_glass and has_opaque:
                bpy.ops.object.select_all(action="DESELECT")
                obj.select_set(True)
                bpy.context.view_layer.objects.active = obj
                bpy.ops.object.mode_set(mode="EDIT")
                bpy.ops.mesh.select_all(action="SELECT")
                bpy.ops.mesh.separate(type="MATERIAL")
                bpy.ops.object.mode_set(mode="OBJECT")
                parts = list(bpy.context.selected_objects)
                for p in parts:
                    p.parent = g_node
                    if p.name not in export_col.objects:
                        export_col.objects.link(p)
                    pmats = {m.name for m in p.data.materials if m is not None}
                    if pmats & TEXTURED_MATERIAL_NAMES:
                        untouched.append(p)
                    elif pmats and pmats.issubset(GLASS_MATERIAL_NAMES):
                        classified_glass.append(p)
                    else:
                        classified_opaque.append(p)
            elif has_glass:
                classified_glass.append(obj)
            else:
                classified_opaque.append(obj)

        def join_bucket(objs: List[bpy.types.Object], out_name: str) -> int:
            if not objs:
                return 0
            if len(objs) == 1:
                objs[0].name = out_name
                objs[0].data.name = f"__exp_{out_name}_mesh"
                return 1
            bpy.ops.object.select_all(action="DESELECT")
            for o in objs:
                o.select_set(True)
            bpy.context.view_layer.objects.active = objs[0]
            bpy.ops.object.join()
            joined = bpy.context.view_layer.objects.active
            joined.name = out_name
            joined.data.name = f"__exp_{out_name}_mesh"
            joined.parent = g_node
            joined.location = (0.0, 0.0, 0.0)
            joined.data.validate(verbose=False)
            return 1

        n_op = join_bucket(classified_opaque, f"{g_node.name}_Static")
        n_gl = join_bucket(classified_glass, f"{g_node.name}_Glass")
        g_after = n_op + n_gl + len(untouched)
        after_total += g_after
        op_mats = (
            len(bpy.data.objects[f"{g_node.name}_Static"].data.materials)
            if n_op and f"{g_node.name}_Static" in bpy.data.objects
            else 0
        )
        gl_mats = (
            len(bpy.data.objects[f"{g_node.name}_Glass"].data.materials)
            if n_gl and f"{g_node.name}_Glass" in bpy.data.objects
            else 0
        )
        print(
            f"  {g_node.name:18s}: {len(candidates):3d} meshes -> {g_after:2d} "
            f"(opaque mats={op_mats}, glass mats={gl_mats}, untouched={len(untouched)})"
        )
    print(f"  Static merge total: {before_total} meshes -> {after_total} merged nodes")
    return before_total, after_total


def build_sanitized_material_list(
    src_obj_name: str,
    src_mesh: bpy.types.Mesh,
    mat_cache: Dict[Tuple[str, str], Tuple[str, bpy.types.Material]],
) -> List[bpy.types.Material]:
    fallback_name = OBJECT_DEFAULT_MATERIAL.get(src_obj_name, "Matte Plastic")
    if len(src_mesh.materials) == 0:
        return [get_or_create_gltf_material(None, mat_cache, fallback_name=fallback_name)]
    return [get_or_create_gltf_material(m, mat_cache, fallback_name=fallback_name) for m in src_mesh.materials]


def is_exportable_object(obj: bpy.types.Object) -> bool:
    if obj.name in HELPER_BLOCKLIST:
        return False
    if obj.hide_viewport or obj.hide_render:
        return False
    if obj.type not in ("MESH", "CURVE") or obj.data is None:
        return False
    if obj.type == "MESH" and len(obj.data.polygons) > MAX_RAW_POLYS:
        return False
    return True


def gather_real_data_test_objects(car_orientation: bpy.types.Object) -> List[Tuple[bpy.types.Object, str]]:
    """Legacy gathering path for real_data_test.blend."""
    seen = set()
    result: List[Tuple[bpy.types.Object, str]] = []

    def walk(obj: bpy.types.Object) -> None:
        for child in obj.children:
            ptr = child.as_pointer()
            if ptr in seen:
                continue
            seen.add(ptr)
            if not child.hide_viewport and not child.hide_render:
                if child.type == "MESH" and child.data is not None:
                    col_names = {c.name for c in child.users_collection}
                    if col_names != {"Car Collection"}:
                        cat = "wheels" if child.name in ALL_WHEEL_SOURCE_NAMES else "exterior"
                        result.append((child, cat))
                elif child.name == "Exhaust Curve.001" and child.type == "CURVE":
                    result.append((child, "exhaust"))
            walk(child)

    walk(car_orientation)
    return result


def find_child_col(parent: bpy.types.Collection, name: str) -> Optional[bpy.types.Collection]:
    for c in parent.children:
        if c.name == name:
            return c
    return None


def gather_model7_objects() -> List[Tuple[bpy.types.Object, str]]:
    """Curated collection-based object gathering for GLI Model7.blend."""
    scene_col = bpy.context.scene.collection
    seen_ptrs: Set[int] = set()
    result: List[Tuple[bpy.types.Object, str]] = []

    def add_obj(obj: bpy.types.Object, category: str) -> None:
        ptr = obj.as_pointer()
        if ptr in seen_ptrs:
            return
        if not is_exportable_object(obj):
            return
        seen_ptrs.add(ptr)
        result.append((obj, category))

    def add_col(col: Optional[bpy.types.Collection], category: str, recurse: bool = True, skip_children: Set[str] = frozenset()) -> None:
        if col is None:
            return
        for obj in col.objects:
            add_obj(obj, category)
        if recurse:
            for child in col.children:
                if child.name in skip_children:
                    continue
                add_col(child, category, recurse=True, skip_children=skip_children)

    # 1. Exterior (trunk hardware routed to interiorDetail)
    ext_body = find_child_col(scene_col, "Exterior/Body")
    if ext_body is not None:
        def add_ext_col(col: bpy.types.Collection) -> None:
            for obj in col.objects:
                cat = "interiorDetail" if obj.name in INTERIOR_DETAIL_OBJECTS else "exterior"
                add_obj(obj, cat)
            for child in col.children:
                add_ext_col(child)
        add_ext_col(ext_body)
    add_col(find_child_col(scene_col, "Doors"), "exterior")
    add_col(find_child_col(scene_col, "Windows"), "exterior")
    add_col(find_child_col(scene_col, "Exterior Decor"), "exterior", skip_children={"Old Grille"})

    # 2. Priority 1 — Interior (fine pedals/hardware routed to interiorDetail)
    # In the latest GLI Model7.blend, Driver Seat & Instruments live inside Inside Car.
    inside_col = find_child_col(scene_col, "Inside Car")
    if inside_col is not None:
        def add_inside_col(col: bpy.types.Collection) -> None:
            for obj in col.objects:
                cat = "interiorDetail" if obj.name in INTERIOR_DETAIL_OBJECTS else "interior"
                add_obj(obj, cat)
            for child in col.children:
                if child.name in ("Empties", "Driver Seat Empties"):
                    continue
                add_inside_col(child)
        add_inside_col(inside_col)

    # Direct objects of Scene Collection (steering wheel assembly, Cube, Cylinder.002/004/005)
    for obj in scene_col.objects:
        cat = "interiorDetail" if obj.name in INTERIOR_DETAIL_OBJECTS else "interior"
        add_obj(obj, cat)

    linked_col = find_child_col(scene_col, "Linked Assets")
    if linked_col is not None:
        # Backward compatibility if Driver Seat / Instruments / Head Model Pair are under Linked Assets
        driver_seat_col = find_child_col(linked_col, "Driver Seat")
        if driver_seat_col is not None:
            for obj in driver_seat_col.objects:
                if obj.name == "Front Seat Adjustment":
                    add_obj(obj, "interiorDetail")

        inst_col = find_child_col(linked_col, "Instruments")
        if inst_col is not None:
            inst_objs = find_child_col(inst_col, "Objects")
            add_col(inst_objs, "interior", recurse=False)

        # Live valvetrain meshes from Head Model Pair (skip heavy 1M-poly scans in Head Model Items)
        head_col = find_child_col(linked_col, "Head Model Pair")
        if head_col is not None:
            add_col(head_col, "engine", recurse=True, skip_children={"Head Model Items", "Head Model Pair Empties", "Head Model Pair Scene"})

    # 3. Priority 2 — Exhaust
    underbody_col = find_child_col(scene_col, "Underbody")
    if underbody_col is not None:
        add_col(find_child_col(underbody_col, "Exhaust"), "exhaust", recurse=False)
        ub_items = find_child_col(underbody_col, "Underbody Items")
        if ub_items is not None:
            for obj in ub_items.objects:
                if obj.name in ("Exhaust Tips", "Exhaust Tips Y", "Exhaust Tips Wye", "Muffer", "Resonator", "Heat Shielding"):
                    add_obj(obj, "exhaust")
                elif obj.name in STEERING_WHEEL_PARTS:
                    add_obj(obj, "interior")

    # 4. Priority 3 — Engine, Intake, Shifter Linkage, Wheels & Suspension
    add_col(find_child_col(scene_col, "Engine"), "engine", skip_children={"Engine Empties", "Head Model Items", "Head Model Pair Empties", "Head Model Pair Scene"})
    if linked_col is not None:
        # Backward compatibility if Intake is still under Linked Assets
        intake_col = find_child_col(linked_col, "Intake") or find_child_col(linked_col, "Intake.001")
        if intake_col is not None:
            add_col(intake_col, "engine", recurse=False)

    # Shifter is now top-level in GLI Model7.blend (with fallback to Linked Assets)
    shifter_col = find_child_col(scene_col, "Shifter") or (
        find_child_col(linked_col, "Shifter") if linked_col is not None else None
    )
    if shifter_col is not None:
        def add_shifter_col(col: bpy.types.Collection) -> None:
            for obj in col.objects:
                cat = "interior" if obj.name in CABIN_SHIFTER_OBJECTS else "underbody"
                add_obj(obj, cat)
            for child in col.children:
                if child.name in ("Shifter Empties", "Shifter Armature", "Shifter Ball Bool", "Shifter Collisions"):
                    continue
                add_shifter_col(child)
        add_shifter_col(shifter_col)

    # Suspension -> Front Wheels / Rear Wheels (latest GLI Model7.blend layout)
    susp_top_col = find_child_col(scene_col, "Suspension")
    if susp_top_col is not None:
        for obj in susp_top_col.objects:
            cat = "wheels" if obj.name in ALL_WHEEL_SOURCE_NAMES else "underbody"
            add_obj(obj, cat)
        for sub_name in ("Front Wheels", "Rear Wheels"):
            sub_col = find_child_col(susp_top_col, sub_name)
            if sub_col is None:
                continue
            for obj in sub_col.objects:
                cat = "wheels" if obj.name in ALL_WHEEL_SOURCE_NAMES else "underbody"
                add_obj(obj, cat)
    else:
        # Fallback for older Wheels / Wheels 2 layout
        wheels2_col = find_child_col(scene_col, "Wheels") or find_child_col(scene_col, "Wheels 2")
        if wheels2_col is not None:
            add_col(find_child_col(wheels2_col, "Wheels only"), "wheels", recurse=False)
            related_col = find_child_col(wheels2_col, "Suspension") or find_child_col(wheels2_col, "Related")
            if related_col is not None:
                for obj in related_col.objects:
                    if obj.name in FRONT_ONLY_WHEEL_SOURCE_NAMES:
                        add_obj(obj, "wheels")
                    else:
                        add_obj(obj, "underbody")

    return result


def wheel_quadrant(pt: Vector) -> str:
    """In car local space: -Y forward, +Z up, +X driver-left, -X passenger-right."""
    fb = "F" if pt.y < 0.0 else "R"
    lr = "L" if pt.x > 0.0 else "R"
    return fb + lr


def find_local_object(*names: str) -> Optional[bpy.types.Object]:
    for name in names:
        obj = bpy.data.objects.get(name)
        if obj is not None and obj.library is None:
            return obj
    return None


def compute_tire_metrics(
    tire_obj: bpy.types.Object,
    depsgraph: bpy.types.Depsgraph,
    co_inv: Matrix,
    rear_tire_obj: Optional[bpy.types.Object] = None,
) -> Dict[str, Dict]:
    quad_pts: Dict[str, List[Vector]] = {"FL": [], "FR": [], "RL": [], "RR": []}

    def ingest(obj: bpy.types.Object, allowed_quads: Set[str]) -> None:
        eo = obj.evaluated_get(depsgraph)
        mesh = eo.to_mesh()
        m = co_inv @ eo.matrix_world
        for poly in mesh.polygons:
            verts_local = [m @ mesh.vertices[vi].co for vi in poly.vertices]
            if not verts_local:
                continue
            ctr = sum(verts_local, Vector((0.0, 0.0, 0.0))) / len(verts_local)
            q = wheel_quadrant(ctr)
            if q in allowed_quads:
                quad_pts[q].extend(verts_local)
        eo.to_mesh_clear()

    if rear_tire_obj is not None:
        ingest(tire_obj, {"FL", "FR"})
        ingest(rear_tire_obj, {"RL", "RR"})
    else:
        ingest(tire_obj, {"FL", "FR", "RL", "RR"})

    metrics: Dict[str, Dict] = {}
    for q in ("FL", "FR", "RL", "RR"):
        pts = quad_pts[q]
        if not pts:
            raise RuntimeError(f"Tire quadrant {q} is empty!")
        mn = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
        mx = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
        ctr = (mn + mx) * 0.5
        metrics[q] = {
            "min": mn,
            "max": mx,
            "center": ctr,
            "radius": 0.5 * (mx.z - mn.z),
            "width": mx.x - mn.x,
        }
    return metrics


def resolve_wheel_frames(
    co_inv: Matrix,
    tire_metrics: Dict[str, Dict],
) -> Dict[str, Tuple[Vector, Matrix]]:
    """Return exact (origin_in_car, M_car_to_wheel_3x3) using the Blender wheel empties.
    Uses independent Rear Tire Empty / Rear Rim Empty when present (global-axis aligned rear wheels)."""
    tire_empty = find_local_object("Tire Empty", "tireeempyty")
    rim_empty = find_local_object("Rim Empty", "Rim 2 Empty")
    mir_y = find_local_object("Wheel Empty Mirror Y.001", "Wheel Empty Mirror Y")

    rear_tire_empty = find_local_object("Rear Tire Empty")
    rear_rim_empty = find_local_object("Rear Rim Empty")
    use_front_empties = tire_empty is not None and rim_empty is not None
    use_rear_empties = rear_tire_empty is not None and rear_rim_empty is not None

    if use_front_empties:
        o_fr = (co_inv @ tire_empty.matrix_world).to_translation()
        ax_fr = (co_inv @ rim_empty.matrix_world).to_3x3().col[2].normalized()
        if ax_fr.x < 0.0:
            ax_fr = -ax_fr
        print("=== Front Wheel Frames (from Blender Empty local matrix) ===")
        print(
            f"  FR origin = {tuple(round(x, 5) for x in o_fr)}, "
            f"spin axis = {tuple(round(x, 6) for x in ax_fr)}"
        )
    else:
        print("=== Front Wheel Frames (fallback bounding-box center, world +X axis) ===")

    if use_rear_empties:
        o_rr = (co_inv @ rear_tire_empty.matrix_world).to_translation()
        ax_rr = (co_inv @ rear_rim_empty.matrix_world).to_3x3().col[2].normalized()
        if ax_rr.x < 0.0:
            ax_rr = -ax_rr
        print("=== Rear Wheel Frames (independent Rear empties) ===")
        print(
            f"  RR origin = {tuple(round(x, 5) for x in o_rr)}, "
            f"spin axis = {tuple(round(x, 6) for x in ax_rr)}"
        )
    elif use_front_empties and mir_y is not None:
        ym = (co_inv @ mir_y.matrix_world).to_translation().y
        o_rr = Vector((o_fr.x, ym + (o_fr.y - ym) * -1.0, o_fr.z))
        ax_rr = Vector((ax_fr.x, -ax_fr.y, ax_fr.z)).normalized()
        if ax_rr.x < 0.0:
            ax_rr = -ax_rr
        use_rear_empties = True
        print(f"=== Rear Wheel Frames (mirrored across {mir_y.name}, ym={ym:.5f}) ===")

    frames: Dict[str, Tuple[Vector, Matrix]] = {}
    for q, sx in (("FR", 1.0), ("FL", -1.0)):
        if use_front_empties:
            origin_q = Vector((o_fr.x * sx, o_fr.y, o_fr.z))
            ax_q = Vector((ax_fr.x * sx, ax_fr.y, ax_fr.z)).normalized()
            if ax_q.x < 0.0:
                ax_q = -ax_q
        else:
            origin_q = tire_metrics[q]["center"]
            ax_q = Vector((1.0, 0.0, 0.0))

        ex = ax_q.normalized()
        up_ref = Vector((0.0, 0.0, 1.0))
        ez = (up_ref - up_ref.dot(ex) * ex).normalized()
        ey = ez.cross(ex).normalized()
        m_car_to_wheel = Matrix((ex, ey, ez))
        if m_car_to_wheel.determinant() < 0.99:
            raise RuntimeError(f"Non-right-handed wheel basis for {q}: det={m_car_to_wheel.determinant():.4f}")
        frames[q] = (origin_q, m_car_to_wheel)

    for q, sx in (("RR", 1.0), ("RL", -1.0)):
        if use_rear_empties:
            origin_q = Vector((o_rr.x * sx, o_rr.y, o_rr.z))
            ax_q = Vector((ax_rr.x * sx, ax_rr.y, ax_rr.z)).normalized()
            if ax_q.x < 0.0:
                ax_q = -ax_q
        else:
            origin_q = tire_metrics[q]["center"]
            ax_q = Vector((1.0, 0.0, 0.0))

        ex = ax_q.normalized()
        up_ref = Vector((0.0, 0.0, 1.0))
        ez = (up_ref - up_ref.dot(ex) * ex).normalized()
        ey = ez.cross(ex).normalized()
        m_car_to_wheel = Matrix((ex, ey, ez))
        if m_car_to_wheel.determinant() < 0.99:
            raise RuntimeError(f"Non-right-handed wheel basis for {q}: det={m_car_to_wheel.determinant():.4f}")
        frames[q] = (origin_q, m_car_to_wheel)

    return frames


def measure_wheel_runout_mm(mesh: bpy.types.Mesh) -> Tuple[float, float, float]:
    """Measure 16-sector max-radius runout (in mm) around local +X axis, plus true radius & width."""
    if len(mesh.vertices) == 0:
        return 0.0, 0.0, 0.0
    xs = [v.co.x for v in mesh.vertices]
    sectors: List[List[float]] = [[] for _ in range(16)]
    max_r = 0.0
    for v in mesh.vertices:
        y, z = v.co.y, v.co.z
        r = math.hypot(y, z)
        if r > max_r:
            max_r = r
        ang = math.atan2(z, y)
        idx = int(((ang + math.pi) / (2.0 * math.pi)) * 16.0) % 16
        sectors[idx].append(r)
    sec_max = [max(s) for s in sectors if s]
    runout_mm = (max(sec_max) - min(sec_max)) * 1000.0 if sec_max else 0.0
    width_m = max(xs) - min(xs)
    return runout_mm, max_r, width_m


def create_mesh_object_from_eval(
    name: str,
    src_obj: bpy.types.Object,
    depsgraph: bpy.types.Depsgraph,
    co_inv: Matrix,
    transform_fn,
    mat_cache: Dict[Tuple[str, str], Tuple[str, bpy.types.Material]],
    export_col: bpy.types.Collection,
) -> Tuple[Optional[bpy.types.Object], int]:
    eo = src_obj.evaluated_get(depsgraph)
    src_mesh = eo.to_mesh()
    if len(src_mesh.polygons) == 0:
        eo.to_mesh_clear()
        return None, 0

    raw_tris = count_tris(src_mesh)
    m = co_inv @ eo.matrix_world

    # Save original per-polygon material indices BEFORE touching materials!
    poly_mat_indices = [p.material_index for p in src_mesh.polygons]

    new_mesh = src_mesh.copy()
    new_mesh.name = f"__exp_{name}"

    for v in new_mesh.vertices:
        v.co = transform_fn(m @ v.co)

    sanitized_mats = build_sanitized_material_list(src_obj.name, src_mesh, mat_cache)
    if len(new_mesh.materials) == len(sanitized_mats):
        for i, mat in enumerate(sanitized_mats):
            new_mesh.materials[i] = mat
    else:
        new_mesh.materials.clear()
        for mat in sanitized_mats:
            new_mesh.materials.append(mat)

    max_idx = max(0, len(sanitized_mats) - 1)
    for i, p in enumerate(new_mesh.polygons):
        p.material_index = min(max_idx, max(0, poly_mat_indices[i]))

    new_mesh.validate(verbose=False)
    new_mesh.update()

    eo.to_mesh_clear()

    new_obj = bpy.data.objects.new(name, new_mesh)
    export_col.objects.link(new_obj)
    return new_obj, raw_tris


def extract_wheel_part(
    part_name: str,
    src_obj: bpy.types.Object,
    quadrant: str,
    depsgraph: bpy.types.Depsgraph,
    co_inv: Matrix,
    origin_q: Vector,
    m_car_to_wheel: Matrix,
    scale: float,
    mat_cache: Dict[Tuple[str, str], Tuple[str, bpy.types.Material]],
    export_col: bpy.types.Collection,
    target_tris: Optional[int],
) -> Tuple[Optional[bpy.types.Object], int]:
    eo = src_obj.evaluated_get(depsgraph)
    src_mesh = eo.to_mesh()
    if len(src_mesh.polygons) == 0:
        eo.to_mesh_clear()
        return None, 0

    m = co_inv @ eo.matrix_world

    bm = bmesh.new()
    bm.from_mesh(src_mesh)
    bm.faces.ensure_lookup_table()

    to_delete = []
    kept = 0
    raw_tris = 0
    for f in bm.faces:
        ctr_local = m @ f.calc_center_median()
        if wheel_quadrant(ctr_local) != quadrant:
            to_delete.append(f)
        else:
            kept += 1
            raw_tris += max(0, len(f.verts) - 2)

    if kept == 0:
        bm.free()
        eo.to_mesh_clear()
        return None, 0

    if to_delete:
        bmesh.ops.delete(bm, geom=to_delete, context="FACES")

    loose_verts = [v for v in bm.verts if not v.link_faces]
    if loose_verts:
        bmesh.ops.delete(bm, geom=loose_verts, context="VERTS")

    for v in bm.verts:
        p_car = m @ v.co
        v.co = m_car_to_wheel @ ((p_car - origin_q) * scale)

    new_mesh = bpy.data.meshes.new(f"__exp_{part_name}_{quadrant}")
    bm.to_mesh(new_mesh)
    bm.free()

    sanitized_mats = build_sanitized_material_list(src_obj.name, src_mesh, mat_cache)
    for mat in sanitized_mats:
        new_mesh.materials.append(mat)
    for poly in new_mesh.polygons:
        poly.use_smooth = True
    new_mesh.validate(verbose=False)
    new_mesh.update()

    eo.to_mesh_clear()

    part_obj = bpy.data.objects.new(f"{part_name}_{quadrant}", new_mesh)
    export_col.objects.link(part_obj)

    if target_tris is not None:
        apply_decimate(part_obj, target_tris)

    return part_obj, raw_tris


def rename_source_materials_temporarily(
    mat_cache: Dict[Tuple[str, str], Tuple[str, bpy.types.Material]],
) -> Dict[bpy.types.Material, str]:
    orig_names: Dict[bpy.types.Material, str] = {}
    exp_mats = {exp_mat for _, exp_mat in mat_cache.values()}
    target_names = {clean_name for clean_name, _ in mat_cache.values()}

    # Rename any local non-export material whose name would collide with a clean export name
    for mat in bpy.data.materials:
        if mat not in exp_mats and mat.library is None and mat.name in target_names:
            try:
                orig_names[mat] = mat.name
                mat.name = f"__orig_{mat.name}"
            except AttributeError:
                pass

    for clean_name, exp_mat in mat_cache.values():
        exp_mat.name = clean_name
    return orig_names


def build_spin_basis(spin_axis_car: Vector) -> Matrix:
    """Right-handed orthonormal 3x3 basis with local +X along spin_axis_car."""
    ex = spin_axis_car.normalized()
    up_ref = Vector((0.0, 0.0, 1.0))
    if abs(ex.dot(up_ref)) > 0.99:
        up_ref = Vector((0.0, 1.0, 0.0))
    ez = (up_ref - up_ref.dot(ex) * ex).normalized()
    ey = ez.cross(ex).normalized()
    m = Matrix((ex, ey, ez))
    if m.determinant() < 0.99:
        raise RuntimeError(f"Non-right-handed spin basis: det={m.determinant():.4f}")
    return m


def build_animated_engine_rig(
    engine_srcs: Dict[str, bpy.types.Object],
    depsgraph: bpy.types.Depsgraph,
    co_inv: Matrix,
    scale: float,
    norm_pt,
    mat_cache: Dict[Tuple[str, str], Tuple[str, bpy.types.Material]],
    export_col: bpy.types.Collection,
    engine_group: bpy.types.Object,
    high_res: bool,
) -> Tuple[Optional[Dict], List[Tuple[str, str, int, int]]]:
    """Build live-animatable engine internals inside Grp_Engine:
    - EngineCrankPulley (spins 1x RPM around local +X)
    - EngineCamGear (spins 0.5x RPM around local +X)
    - EngineBoreFrame (local +Z = glTF +Y along tilted 15.3 deg bore axis)
        - EnginePistons_14 (Cyl 1 & 4 centered at mid-stroke)
        - EnginePistons_23 (Cyl 2 & 3 centered at mid-stroke, 180 deg phase)
        - EngineConrod (Cyl 1 connecting rod pivoted at wrist pin)
    """
    rows: List[Tuple[str, str, int, int]] = []
    crank_empty = find_local_object("Crankshaft Empty")
    c1_top = find_local_object("Cylinder 1 Bore Top Empty")

    crank_axis_car = (
        (co_inv @ crank_empty.matrix_world).to_3x3().col[1].normalized()
        if crank_empty is not None
        else Vector((1.0, 0.0, 0.0))
    )
    if crank_axis_car.x < 0.0:
        crank_axis_car = -crank_axis_car

    # 1. Crank Pulley
    cp_obj = engine_srcs.get("Crank Pulley")
    if cp_obj is not None:
        cp_origin = (co_inv @ cp_obj.matrix_world).to_translation()
        m_car_to_cp = build_spin_basis(crank_axis_car)
        cp_exp, cp_raw = create_mesh_object_from_eval(
            "EngineCrankPulley",
            cp_obj,
            depsgraph,
            co_inv,
            lambda p, o=cp_origin, mb=m_car_to_cp: mb @ ((p - o) * scale),
            mat_cache,
            export_col,
        )
        if cp_exp is not None:
            if not high_res:
                apply_decimate(cp_exp, 3_500)
                cp_exp.data.validate(verbose=False)
            cp_exp.parent = engine_group
            cp_exp.location = norm_pt(cp_origin)
            cp_exp.rotation_mode = "XYZ"
            cp_exp.rotation_euler = m_car_to_cp.transposed().to_euler("XYZ")
            rows.append(("EngineCrankPulley", "engine", cp_raw, count_tris(cp_exp.data)))
            print(f"  EngineCrankPulley: tris={count_tris(cp_exp.data)} pivot={blender_to_gltf_vec(norm_pt(cp_origin))}")

    # 2. Camshaft Gear (0.5x crank speed)
    cam_obj = engine_srcs.get("Camshaft Gear")
    if cam_obj is not None:
        cam_origin = (co_inv @ cam_obj.matrix_world).to_translation()
        cam_axis_car = -(co_inv @ cam_obj.matrix_world).to_3x3().col[2].normalized()
        if cam_axis_car.x < 0.0:
            cam_axis_car = -cam_axis_car
        m_car_to_cam = build_spin_basis(cam_axis_car)
        cam_exp, cam_raw = create_mesh_object_from_eval(
            "EngineCamGear",
            cam_obj,
            depsgraph,
            co_inv,
            lambda p, o=cam_origin, mb=m_car_to_cam: mb @ ((p - o) * scale),
            mat_cache,
            export_col,
        )
        if cam_exp is not None:
            if not high_res:
                apply_decimate(cam_exp, 2_500)
                cam_exp.data.validate(verbose=False)
            cam_exp.parent = engine_group
            cam_exp.location = norm_pt(cam_origin)
            cam_exp.rotation_mode = "XYZ"
            cam_exp.rotation_euler = m_car_to_cam.transposed().to_euler("XYZ")
            rows.append(("EngineCamGear", "engine", cam_raw, count_tris(cam_exp.data)))
            print(f"  EngineCamGear    : tris={count_tris(cam_exp.data)} pivot={blender_to_gltf_vec(norm_pt(cam_origin))}")

    # 3. Pistons (1&4 vs 2&3 split) + Cyl 1 Conrod inside EngineBoreFrame
    pistons_obj = engine_srcs.get("Pistons")
    if pistons_obj is None or c1_top is None:
        return None, rows

    bore_origin = (co_inv @ c1_top.matrix_world).to_translation()
    bore_axis = (co_inv @ c1_top.matrix_world).to_3x3().col[2].normalized()
    if bore_axis.z < 0.0:
        bore_axis = -bore_axis

    bz = bore_axis
    bx = (crank_axis_car - crank_axis_car.dot(bz) * bz).normalized()
    if bx.x < 0.0:
        bx = -bx
    by = bz.cross(bx).normalized()
    m_car_to_bore = Matrix((bx, by, bz))
    if m_car_to_bore.determinant() < 0.99:
        raise RuntimeError(f"Non-right-handed EngineBoreFrame basis: det={m_car_to_bore.determinant():.4f}")

    bore_frame = bpy.data.objects.new("EngineBoreFrame", None)
    bore_frame.location = norm_pt(bore_origin)
    bore_frame.rotation_mode = "XYZ"
    bore_frame.rotation_euler = m_car_to_bore.transposed().to_euler("XYZ")
    bore_frame.parent = engine_group
    export_col.objects.link(bore_frame)

    # Evaluate Pistons once and measure 4 cylinder clusters along bx
    eo = pistons_obj.evaluated_get(depsgraph)
    src_mesh = eo.to_mesh()
    m_p = co_inv @ eo.matrix_world
    v_bore = [m_car_to_bore @ ((m_p @ v.co) - bore_origin) for v in src_mesh.vertices]
    xs = [p.x for p in v_bore]
    xmin, xmax = min(xs), max(xs)
    xspan = max(1e-6, xmax - xmin)

    def bucket_of(x_val: float) -> int:
        return min(3, max(0, int(((x_val - xmin) / xspan) * 4.0)))

    pts_14 = [p for p in v_bore if bucket_of(p.x) in (0, 3)]
    pts_23 = [p for p in v_bore if bucket_of(p.x) in (1, 2)]
    if not pts_14 or not pts_23:
        eo.to_mesh_clear()
        raise RuntimeError("Failed to split Pistons into 1&4 and 2&3 clusters!")

    top_14 = max(p.z for p in pts_14)
    top_23 = max(p.z for p in pts_23)
    mid_s = 0.5 * (top_14 + top_23)
    crank_radius_raw = 0.5 * abs(top_23 - top_14)
    stroke_m = crank_radius_raw * 2.0 * scale
    crank_r_m = crank_radius_raw * scale
    print(f"  EngineBoreFrame  : top_14={top_14:.4f}, top_23={top_23:.4f}, stroke={stroke_m*1000:.2f} mm")

    def build_piston_pair(name: str, keep_buckets: Set[int], z_shift_raw: float) -> Tuple[Optional[bpy.types.Object], int]:
        bm = bmesh.new()
        bm.from_mesh(src_mesh)
        bm.faces.ensure_lookup_table()
        to_del = []
        raw_t = 0
        for f in bm.faces:
            ctr_car = m_p @ f.calc_center_median()
            ctr_bore = m_car_to_bore @ (ctr_car - bore_origin)
            if bucket_of(ctr_bore.x) not in keep_buckets:
                to_del.append(f)
            else:
                raw_t += max(0, len(f.verts) - 2)
        if to_del:
            bmesh.ops.delete(bm, geom=to_del, context="FACES")
        loose = [v for v in bm.verts if not v.link_faces]
        if loose:
            bmesh.ops.delete(bm, geom=loose, context="VERTS")
        for v in bm.verts:
            pb = m_car_to_bore @ ((m_p @ v.co) - bore_origin)
            v.co = Vector((pb.x * scale, pb.y * scale, (pb.z + z_shift_raw) * scale))

        new_me = bpy.data.meshes.new(f"__exp_{name}")
        bm.to_mesh(new_me)
        bm.free()

        sanitized_mats = build_sanitized_material_list(pistons_obj.name, src_mesh, mat_cache)
        for mat in sanitized_mats:
            new_me.materials.append(mat)
        for poly in new_me.polygons:
            poly.use_smooth = True
        new_me.validate(verbose=False)
        new_me.update()

        obj_out = bpy.data.objects.new(name, new_me)
        export_col.objects.link(obj_out)
        if not high_res:
            apply_decimate(obj_out, 6_000)
            obj_out.data.validate(verbose=False)
        obj_out.parent = bore_frame
        obj_out.location = (0.0, 0.0, 0.0)
        return obj_out, raw_t

    p14_obj, p14_raw = build_piston_pair("EnginePistons_14", {0, 3}, mid_s - top_14)
    if p14_obj is not None:
        rows.append(("EnginePistons_14", "engine", p14_raw, count_tris(p14_obj.data)))
    p23_obj, p23_raw = build_piston_pair("EnginePistons_23", {1, 2}, mid_s - top_23)
    if p23_obj is not None:
        rows.append(("EnginePistons_23", "engine", p23_raw, count_tris(p23_obj.data)))
    eo.to_mesh_clear()

    # 4. Cyl 1 Connecting Rod pivoted at wrist pin (tracks EnginePistons_14)
    conrod_obj = engine_srcs.get("Stroke Conrod")
    if conrod_obj is not None:
        ceo = conrod_obj.evaluated_get(depsgraph)
        cme = ceo.to_mesh()
        m_c = co_inv @ ceo.matrix_world
        c_pts = [m_car_to_bore @ ((m_c @ v.co) - bore_origin) for v in cme.vertices]
        ceo.to_mesh_clear()
        if c_pts:
            z_pin_raw = max(p.z for p in c_pts)
            top_pts = [p for p in c_pts if p.z > z_pin_raw - 0.025]
            cx_pin = sum(p.x for p in top_pts) / len(top_pts)
            cy_pin = sum(p.y for p in top_pts) / len(top_pts)
            z_pin_mid_raw = z_pin_raw + (mid_s - top_14)
            pin_ref_raw = Vector((cx_pin, cy_pin, z_pin_raw))

            cr_exp, cr_raw = create_mesh_object_from_eval(
                "EngineConrod",
                conrod_obj,
                depsgraph,
                co_inv,
                lambda p, bo=bore_origin, mb=m_car_to_bore, pr=pin_ref_raw: (mb @ (p - bo) - pr) * scale,
                mat_cache,
                export_col,
            )
            if cr_exp is not None:
                cr_exp.parent = bore_frame
                cr_exp.location = (cx_pin * scale, cy_pin * scale, z_pin_mid_raw * scale)
                rows.append(("EngineConrod", "engine", cr_raw, count_tris(cr_exp.data)))
                print(
                    f"  EngineConrod     : tris={count_tris(cr_exp.data)} "
                    f"wristPin={(round(cx_pin*scale,4), round(cy_pin*scale,4), round(z_pin_mid_raw*scale,4))}"
                )

    engine_anim_manifest = {
        "strokeMeters": round(float(stroke_m), 5),
        "crankRadiusMeters": round(float(crank_r_m), 5),
        "conrodLengthMeters": 0.144,
        "camGearRatio": 0.5,
    }
    return engine_anim_manifest, rows


def main() -> None:
    args = parse_args()
    args.output = args.output.resolve()
    args.manifest = args.manifest.resolve()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.manifest.parent.mkdir(parents=True, exist_ok=True)

    if bpy.context.active_object and bpy.context.active_object.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")

    car_orientation = bpy.data.objects.get("Car Orientation")
    is_legacy = car_orientation is not None
    co_inv = car_orientation.matrix_world.inverted() if is_legacy else Matrix.Identity(4)

    # Save & zero Hood Pivot Empty location AND rotation so 4-bar hinge Hood is evaluated CLOSED
    hood_pivot_empty = find_local_object("Hood Pivot Empty")
    hood_orig_loc = None
    hood_orig_rot = None
    hood_open_angle_deg = -53.13
    if hood_pivot_empty is not None:
        hood_orig_loc = hood_pivot_empty.location.copy()
        hood_orig_rot = hood_pivot_empty.rotation_euler.copy()
        hood_open_angle_deg = math.degrees(float(hood_orig_rot.x))
        hood_pivot_empty.location = (0.0, 0.0, 0.0)
        hood_pivot_empty.rotation_euler = (0.0, 0.0, 0.0)
        bpy.context.view_layer.update()

    try:
        depsgraph = bpy.context.evaluated_depsgraph_get()

        # 1. Compute normalization transform & exact empty-based wheel frames
        tire_obj = find_local_object("Tire Basic") or bpy.data.objects.get("Tire Basic")
        if tire_obj is None:
            raise RuntimeError("Could not find 'Tire Basic' object for wheel normalization.")
        rear_tire_obj = find_local_object("Rear Tire Basic")

        tire_metrics = compute_tire_metrics(tire_obj, depsgraph, co_inv, rear_tire_obj=rear_tire_obj)
        wheel_frames = resolve_wheel_frames(co_inv, tire_metrics)

        front_y = 0.5 * (wheel_frames["FL"][0].y + wheel_frames["FR"][0].y)
        rear_y = 0.5 * (wheel_frames["RL"][0].y + wheel_frames["RR"][0].y)
        wheelbase_raw = rear_y - front_y
        if wheelbase_raw <= 0.1:
            raise RuntimeError(f"Invalid computed wheelbase_raw={wheelbase_raw:.4f}")

        scale = TARGET_WHEELBASE_M / wheelbase_raw
        mid_x = 0.25 * sum(wheel_frames[q][0].x for q in ("FL", "FR", "RL", "RR"))
        mid_y = 0.25 * sum(wheel_frames[q][0].y for q in ("FL", "FR", "RL", "RR"))
        ground_z = min(tire_metrics[q]["min"].z for q in ("FL", "FR", "RL", "RR"))

        def norm_pt(p: Vector) -> Vector:
            return Vector(((p.x - mid_x) * scale, (p.y - mid_y) * scale, (p.z - ground_z) * scale))

        print("=== Normalization ===")
        print(f"  source        = {'legacy (Car Orientation)' if is_legacy else 'GLI Model7.blend'}")
        print(f"  wheelbase_raw = {wheelbase_raw:.4f}, scale = {scale:.6f}")
        print(f"  origin_offset = ({mid_x:.4f}, {mid_y:.4f}, {ground_z:.4f})")

        # 2. Prepare temporary export collection
        if EXPORT_COLLECTION_NAME in bpy.data.collections:
            old_col = bpy.data.collections[EXPORT_COLLECTION_NAME]
            for obj in list(old_col.objects):
                bpy.data.objects.remove(obj, do_unlink=True)
            bpy.data.collections.remove(old_col)

        export_col = bpy.data.collections.new(EXPORT_COLLECTION_NAME)
        bpy.context.scene.collection.children.link(export_col)

        car_root = bpy.data.objects.new("CarRoot", None)
        car_root.location = (0.0, 0.0, 0.0)
        export_col.objects.link(car_root)

        chassis_root = bpy.data.objects.new("Chassis", None)
        chassis_root.location = (0.0, 0.0, 0.0)
        chassis_root.parent = car_root
        export_col.objects.link(chassis_root)

        # Named render groups under Chassis for Graphics Quality toggling
        group_nodes: Dict[str, bpy.types.Object] = {}
        for g_key, g_name in GROUP_NODE_NAMES.items():
            g_node = bpy.data.objects.new(g_name, None)
            g_node.location = (0.0, 0.0, 0.0)
            g_node.parent = chassis_root
            export_col.objects.link(g_node)
            group_nodes[g_key] = g_node

        # Optional HoodPivot node (for animated 4-bar open/close hood in sim)
        hood_pivot_node = None
        hood_pivot_norm = None
        hood_manifest = None
        if hood_pivot_empty is not None and hood_orig_loc is not None:
            hood_pivot_car = (co_inv @ hood_pivot_empty.matrix_world).to_translation()
            hood_pivot_norm = norm_pt(hood_pivot_car)
            hood_open_offset_norm = Vector((
                hood_orig_loc.x * scale,
                hood_orig_loc.y * scale,
                hood_orig_loc.z * scale,
            ))
            hood_pivot_node = bpy.data.objects.new("HoodPivot", None)
            hood_pivot_node.location = hood_pivot_norm
            hood_pivot_node.parent = group_nodes["exterior"]
            export_col.objects.link(hood_pivot_node)
            hood_manifest = {
                "pivot": blender_to_gltf_vec(hood_pivot_norm),
                "openOffset": blender_to_gltf_vec(hood_open_offset_norm),
                "openAngleDeg": round(hood_open_angle_deg, 2),
            }
            print(
                f"  HoodPivot     = {hood_manifest['pivot']} "
                f"openOffset={hood_manifest['openOffset']} open={hood_manifest['openAngleDeg']} deg"
            )

        # Optional SteeringWheel node (aligned to steering column axis)
        swe = find_local_object("Steering Wheel Empty 2 Rotation", "Steering Wheel Empty 2")
        sw_node = None
        sw_origin_car = None
        sw_m_car_to_sw = None
        sw_manifest = None
        if swe is not None:
            sw_mw = co_inv @ swe.matrix_world
            sw_origin_car = sw_mw.to_translation()
            sw_origin_norm = norm_pt(sw_origin_car)
            ex = sw_mw.to_3x3().col[2].normalized()
            if ex.y < 0.0:
                ex = -ex  # ensure +X points toward driver (+Y in Blender, -Z in glTF)
            sw_m_car_to_sw = build_spin_basis(ex)
            sw_m_to_car = sw_m_car_to_sw.transposed()
            sw_node = bpy.data.objects.new("SteeringWheel", None)
            sw_node.location = sw_origin_norm
            sw_node.rotation_mode = "XYZ"
            sw_node.rotation_euler = sw_m_to_car.to_euler("XYZ")
            sw_node.parent = group_nodes["interior"]
            export_col.objects.link(sw_node)
            sw_manifest = {
                "position": blender_to_gltf_vec(sw_origin_norm),
                "mountQuaternion": blender_to_gltf_quat(sw_m_to_car.to_quaternion().normalized()),
            }
            print(f"  SteeringWheel = {sw_manifest['position']} axis={tuple(round(x, 4) for x in ex)}")

        mat_cache: Dict[Tuple[str, str], Tuple[str, bpy.types.Material]] = {}
        gathered = gather_real_data_test_objects(car_orientation) if is_legacy else gather_model7_objects()
        print(f"  Gathered {len(gathered)} candidate objects")

        total_raw_tris = 0
        total_exp_tris = 0
        export_rows: List[Tuple[str, str, int, int]] = []
        cat_stats: Dict[str, Dict[str, int]] = {
            "exterior": {"meshCount": 0, "rawTriangles": 0, "exportedTriangles": 0},
            "interior": {"meshCount": 0, "rawTriangles": 0, "exportedTriangles": 0},
            "interiorDetail": {"meshCount": 0, "rawTriangles": 0, "exportedTriangles": 0},
            "exhaust": {"meshCount": 0, "rawTriangles": 0, "exportedTriangles": 0},
            "engine": {"meshCount": 0, "rawTriangles": 0, "exportedTriangles": 0},
            "underbody": {"meshCount": 0, "rawTriangles": 0, "exportedTriangles": 0},
            "wheels": {"meshCount": 0, "rawTriangles": 0, "exportedTriangles": 0},
        }

        chassis_min = Vector((1e9, 1e9, 1e9))
        chassis_max = Vector((-1e9, -1e9, -1e9))

        wheel_src_objs: Dict[str, bpy.types.Object] = {}
        engine_anim_srcs: Dict[str, bpy.types.Object] = {}
        susp_src_objs: Dict[str, bpy.types.Object] = {}
        SUSP_ANIM_NAMES = {
            "Knuckle",
            "Wheel Hub Bearing",
            "Rotor bearing",
            "Control arm simple",
            "CV axle",
            "Steering tie rod",
            "Shock absorber simple.001",
        }
        rpm_needle_src: Optional[bpy.types.Object] = None
        driver_seat_top_z = None
        needle_manifest: Optional[Dict] = None

        # 3. Export chassis / interior / exhaust / engine / underbody meshes
        for src_obj, category in gathered:
            if src_obj.name in ALL_WHEEL_SOURCE_NAMES:
                wheel_src_objs[src_obj.name] = src_obj
                continue
            if not is_legacy and src_obj.name in ANIMATED_ENGINE_SOURCE_NAMES:
                engine_anim_srcs[src_obj.name] = src_obj
                continue
            if not is_legacy and src_obj.name in SUSP_ANIM_NAMES:
                susp_src_objs[src_obj.name] = src_obj
                continue
            if not is_legacy and src_obj.name == "RPMNeedle":
                rpm_needle_src = src_obj
                continue

            if src_obj.name == "Hood" and hood_pivot_node is not None and hood_pivot_norm is not None:
                def tf_hood(p: Vector) -> Vector:
                    return norm_pt(p) - hood_pivot_norm

                new_obj, raw_tris = create_mesh_object_from_eval(
                    src_obj.name, src_obj, depsgraph, co_inv, tf_hood, mat_cache, export_col
                )
                parent_target = hood_pivot_node
            elif src_obj.name in STEERING_WHEEL_PARTS and sw_node is not None and sw_origin_car is not None and sw_m_car_to_sw is not None:
                def tf_sw(p: Vector) -> Vector:
                    return sw_m_car_to_sw @ ((p - sw_origin_car) * scale)

                new_obj, raw_tris = create_mesh_object_from_eval(
                    src_obj.name, src_obj, depsgraph, co_inv, tf_sw, mat_cache, export_col
                )
                parent_target = sw_node
            else:
                new_obj, raw_tris = create_mesh_object_from_eval(
                    src_obj.name, src_obj, depsgraph, co_inv, norm_pt, mat_cache, export_col
                )
                parent_target = group_nodes.get(category, chassis_root)

            if new_obj is None:
                continue

            total_raw_tris += raw_tris

            if not args.high_res:
                cap = CHASSIS_TRI_CAPS.get(src_obj.name, DEFAULT_CHASSIS_TRI_CAP)
                apply_decimate(new_obj, cap)
                new_obj.data.validate(verbose=False)

            exp_tris = count_tris(new_obj.data)
            total_exp_tris += exp_tris
            export_rows.append((src_obj.name, category, raw_tris, exp_tris))
            cat_stats[category]["meshCount"] += 1
            cat_stats[category]["rawTriangles"] += raw_tris
            cat_stats[category]["exportedTriangles"] += exp_tris

            new_obj.parent = parent_target
            new_obj.location = (0.0, 0.0, 0.0)

            # Bounds check in normalized car space
            if parent_target is hood_pivot_node and hood_pivot_norm is not None:
                pts_norm = [Vector(c) + hood_pivot_norm for c in new_obj.bound_box]
            elif parent_target is sw_node and sw_origin_car is not None and sw_m_car_to_sw is not None:
                sw_m_inv = sw_m_car_to_sw.transposed()
                sw_orig_norm = norm_pt(sw_origin_car)
                pts_norm = [sw_m_inv @ Vector(c) + sw_orig_norm for c in new_obj.bound_box]
            else:
                pts_norm = [Vector(c) for c in new_obj.bound_box]

            for cv in pts_norm:
                for i in range(3):
                    chassis_min[i] = min(chassis_min[i], cv[i])
                    chassis_max[i] = max(chassis_max[i], cv[i])

            if src_obj.name == "Front Seat Bottom":
                # Capture driver headrest top Z for eye height sanity check
                drv_zs = [v.co.z for v in new_obj.data.vertices if v.co.x > 0.05]
                if drv_zs:
                    driver_seat_top_z = max(drv_zs)

        # 3b. Build animated engine internals (Crank Pulley, Cam Gear, Pistons 1&4 / 2&3, Conrod)
        engine_anim_manifest = None
        if not is_legacy and engine_anim_srcs:
            print("\n=== Building Animated Engine Internals ===")
            engine_anim_manifest, eng_rows = build_animated_engine_rig(
                engine_anim_srcs,
                depsgraph,
                co_inv,
                scale,
                norm_pt,
                mat_cache,
                export_col,
                group_nodes["engine"],
                args.high_res,
            )
            for name, cat, rt, et in eng_rows:
                total_raw_tris += rt
                total_exp_tris += et
                export_rows.append((name, cat, rt, et))
                cat_stats[cat]["meshCount"] += 1
                cat_stats[cat]["rawTriangles"] += rt
                cat_stats[cat]["exportedTriangles"] += et

        # Compute driver eye position from the 'Driver view' camera when present
        interior_manifest = None
        driver_cam = find_local_object("Driver view", "Driver View", "Driver view.001")
        if driver_cam is not None and driver_cam.type == "CAMERA":
            cam_mw = co_inv @ driver_cam.matrix_world
            eye_blender = norm_pt(cam_mw.to_translation())
            cam_fwd = -cam_mw.to_3x3().col[2].normalized()
            horiz_len = math.hypot(cam_fwd.x, cam_fwd.y)
            eye_pitch_rad = math.atan2(cam_fwd.z, horiz_len) if horiz_len > 1e-5 else -0.1
            interior_manifest = {
                "driverEyePosition": blender_to_gltf_vec(eye_blender),
                "driverEyePitchRad": round(float(eye_pitch_rad), 4),
            }
            print(
                f"  Driver Eye ({driver_cam.name}) = {interior_manifest['driverEyePosition']} "
                f"pitch={math.degrees(eye_pitch_rad):.2f} deg"
            )
        elif sw_origin_car is not None:
            sw_norm = norm_pt(sw_origin_car)
            eye_x = sw_norm.x
            eye_y = sw_norm.y + 0.50  # behind steering wheel toward seat backrest (Blender +Y = rear)
            eye_z = min(chassis_max.z - 0.25, sw_norm.z + 0.27)
            if driver_seat_top_z is not None:
                eye_z = min(eye_z, driver_seat_top_z - 0.14)
            eye_blender = Vector((eye_x, eye_y, eye_z))
            interior_manifest = {
                "driverEyePosition": blender_to_gltf_vec(eye_blender),
            }
            print(f"  Driver Eye    = {interior_manifest['driverEyePosition']}")

        # 3c. Split mirrored RPMNeedle into live pivoted ClusterRpmNeedle (left) & ClusterSpeedNeedle (right)
        if rpm_needle_src is not None:
            cluster_empty = bpy.data.objects.get("Cluster Empty")
            rpm_empty = bpy.data.objects.get("RPM Needle Empty")
            if cluster_empty is not None and rpm_empty is not None:
                ce_mw = co_inv @ cluster_empty.matrix_world
                re_mw = co_inv @ rpm_empty.matrix_world
                ce_center = ce_mw.to_translation()
                ce_x = ce_mw.to_3x3().col[0].normalized()
                dial_n = ce_mw.to_3x3().col[2].normalized()  # points toward driver
                if dial_n.y < 0.0:
                    dial_n = -dial_n
                m_car_to_dial = build_spin_basis(dial_n)
                m_dial_to_car = m_car_to_dial.transposed()

                rpm_origin_car = re_mw.to_translation()
                dx_mir = (rpm_origin_car - ce_center).dot(ce_x)
                spd_origin_car = rpm_origin_car - 2.0 * dx_mir * ce_x

                eo_n = rpm_needle_src.evaluated_get(depsgraph)
                src_nmesh = eo_n.to_mesh()
                n_mw = co_inv @ eo_n.matrix_world
                mats_n = build_sanitized_material_list(rpm_needle_src.name, src_nmesh, mat_cache)
                rpm_bm = bmesh.new()
                spd_bm = bmesh.new()
                try:
                    for poly in src_nmesh.polygons:
                        wverts = [n_mw @ src_nmesh.vertices[vi].co for vi in poly.vertices]
                        if not wverts:
                            continue
                        ctr = sum(wverts, Vector((0.0, 0.0, 0.0))) / len(wverts)
                        # Match each needle vertex cluster to its CLOSEST spindle (guarantees 0 mm eccentricity!)
                        d_rpm = (ctr - rpm_origin_car).length
                        d_spd = (ctr - spd_origin_car).length
                        is_rpm = d_rpm <= d_spd
                        target_bm = rpm_bm if is_rpm else spd_bm
                        origin_c = rpm_origin_car if is_rpm else spd_origin_car
                        local_pts = [m_car_to_dial @ ((p - origin_c) * scale) for p in wverts]
                        if not is_rpm:
                            # Mirror speedometer needle about itself (flip dial left/right axis) so 0 mph
                            # starts at bottom-left matching the tach needle, and reverse winding for normals.
                            local_pts = [Vector((lv.x, -lv.y, lv.z)) for lv in local_pts]
                            local_pts.reverse()
                        bverts = [target_bm.verts.new(lv) for lv in local_pts]
                        try:
                            f = target_bm.faces.new(bverts)
                            f.material_index = poly.material_index
                        except ValueError:
                            pass

                    needle_manifest = {}
                    for key, node_name, bm, origin_c in (
                        ("rpm", "ClusterRpmNeedle", rpm_bm, rpm_origin_car),
                        ("speed", "ClusterSpeedNeedle", spd_bm, spd_origin_car),
                    ):
                        if len(bm.faces) == 0:
                            continue
                        n_mesh = bpy.data.meshes.new(f"__exp_{node_name}_mesh")
                        bm.to_mesh(n_mesh)
                        for exp_mat in mats_n:
                            n_mesh.materials.append(exp_mat)
                        n_mesh.validate(verbose=False)
                        pivot_norm = norm_pt(origin_c)
                        n_obj = bpy.data.objects.new(node_name, n_mesh)
                        n_obj.location = pivot_norm
                        n_obj.rotation_mode = "XYZ"
                        n_obj.rotation_euler = m_dial_to_car.to_euler("XYZ")
                        n_obj.parent = group_nodes["interior"]
                        export_col.objects.link(n_obj)
                        tris_n = count_tris(n_mesh)
                        total_raw_tris += tris_n
                        total_exp_tris += tris_n
                        export_rows.append((node_name, "interior", tris_n, tris_n))
                        needle_manifest[key] = {
                            "nodeName": node_name,
                            "position": blender_to_gltf_vec(pivot_norm),
                            "mountQuaternion": blender_to_gltf_quat(m_dial_to_car.to_quaternion().normalized()),
                        }
                        print(f"  {node_name:18s}: pivot={needle_manifest[key]['position']} ({tris_n} tris)")
                finally:
                    rpm_bm.free()
                    spd_bm.free()
                    eo_n.to_mesh_clear()

        # 3d. Split mirrored front suspension meshes into live FL/FR articulated nodes
        if susp_src_objs:
            fl_hub_car = wheel_frames["FL"][0]
            fr_hub_car = wheel_frames["FR"][0]
            ca_empty = find_local_object("Control Arm Empty")
            cv_empty = find_local_object("CV axle empty")
            tr_empty = find_local_object("Tie rod movement axis")

            def mirror_x(v: Vector) -> Vector:
                return Vector((-v.x, v.y, v.z))

            # Determine exact inner pivots in car-local space (FR original, FL mirrored across X=0)
            ca_inner_fr = (co_inv @ ca_empty.matrix_world).to_translation() if ca_empty else Vector((-0.36, fr_hub_car.y, fr_hub_car.z - 0.16))
            cv_inner_fr = (co_inv @ cv_empty.matrix_world).to_translation() if cv_empty else Vector((-0.30, fr_hub_car.y, fr_hub_car.z - 0.02))
            tr_inner_fr = (co_inv @ tr_empty.matrix_world).to_translation() if tr_empty else Vector((-0.30, fr_hub_car.y + 0.16, fr_hub_car.z - 0.02))

            susp_pivot_map = {
                "Knuckle": ("Knuckle", fr_hub_car, fl_hub_car),
                "Wheel Hub Bearing": ("RotorBearing", fr_hub_car, fl_hub_car),
                "Rotor bearing": ("RotorBearing", fr_hub_car, fl_hub_car),
                "Control arm simple": ("ControlArm", ca_inner_fr, mirror_x(ca_inner_fr)),
                "CV axle": ("CVAxle", cv_inner_fr, mirror_x(cv_inner_fr)),
                "Steering tie rod": ("TieRod", tr_inner_fr, mirror_x(tr_inner_fr)),
                "Shock absorber simple.001": ("ShockLower", fr_hub_car, fl_hub_car),
            }

            susp_count = 0
            for src_name, src_obj in susp_src_objs.items():
                tag, piv_fr, piv_fl = susp_pivot_map[src_name]
                eo_s = src_obj.evaluated_get(depsgraph)
                smesh = eo_s.to_mesh()
                smw = co_inv @ eo_s.matrix_world
                mats_s = build_sanitized_material_list(src_name, smesh, mat_cache)
                bm_l = bmesh.new()
                bm_r = bmesh.new()
                try:
                    for poly in smesh.polygons:
                        wverts = [smw @ smesh.vertices[vi].co for vi in poly.vertices]
                        if not wverts:
                            continue
                        ctr = sum(wverts, Vector((0.0, 0.0, 0.0))) / len(wverts)
                        is_left = ctr.x >= 0.0
                        tbm = bm_l if is_left else bm_r
                        piv = piv_fl if is_left else piv_fr
                        bverts = [tbm.verts.new((p - piv) * scale) for p in wverts]
                        try:
                            f = tbm.faces.new(bverts)
                            f.material_index = poly.material_index
                        except ValueError:
                            pass
                    for side_lbl, bm, piv in (("FL", bm_l, piv_fl), ("FR", bm_r, piv_fr)):
                        if len(bm.faces) == 0:
                            continue
                        out_name = f"Susp_{side_lbl}_{tag}"
                        nm = bpy.data.meshes.new(f"__exp_{out_name}_mesh")
                        bm.to_mesh(nm)
                        for exp_mat in mats_s:
                            nm.materials.append(exp_mat)
                        nm.validate(verbose=False)
                        no = bpy.data.objects.new(out_name, nm)
                        no.location = norm_pt(piv)
                        no.parent = group_nodes["underbody"]
                        export_col.objects.link(no)
                        raw_tris_s = count_tris(nm)
                        # Always decimate tie rods on all platforms (59k tris each is excessive)
                        if tag == "TieRod" and raw_tris_s > TIE_ROD_TRI_CAP:
                            apply_decimate(no, TIE_ROD_TRI_CAP)
                            no.data.validate(verbose=False)
                        tris_s = count_tris(no.data)
                        total_raw_tris += raw_tris_s
                        total_exp_tris += tris_s
                        cat_stats["underbody"]["meshCount"] += 1
                        cat_stats["underbody"]["rawTriangles"] += raw_tris_s
                        cat_stats["underbody"]["exportedTriangles"] += tris_s
                        export_rows.append((out_name, "underbody", raw_tris_s, tris_s))
                        if tag == "TieRod":
                            print(f"  Decimated {out_name}: {raw_tris_s:,} -> {tris_s:,} tris")
                        susp_count += 1
                finally:
                    bm_l.free()
                    bm_r.free()
                    eo_s.to_mesh_clear()
            print(f"  Live suspension nodes exported: {susp_count}")

        # 4. Build 4 perfectly balanced wheel assemblies preserving static camber/toe
        manifest_wheels: Dict[str, Dict] = {}
        print("\n=== Wheel Balance Check (around local +X spin axis) ===")
        for q in ("FL", "FR", "RL", "RR"):
            wheel_name = f"Wheel_{q}"
            origin_q, m_car_to_wheel = wheel_frames[q]
            pivot_norm = norm_pt(origin_q)
            m_wheel_to_car = m_car_to_wheel.transposed()

            part_objs: List[bpy.types.Object] = []
            wheel_raw_tris = 0
            has_independent_rear = any(n in wheel_src_objs for n in REAR_WHEEL_SOURCE_NAMES)
            sources_for_q = (
                WHEEL_SOURCE_NAMES + FRONT_ONLY_WHEEL_SOURCE_NAMES
                if q.startswith("F")
                else (REAR_WHEEL_SOURCE_NAMES if has_independent_rear else WHEEL_SOURCE_NAMES)
            )

            for src_name in sources_for_q:
                src_obj = wheel_src_objs.get(src_name)
                if src_obj is None:
                    continue
                target_tris = None if args.high_res else WHEEL_PART_TRI_CAPS.get(src_name)
                part_obj, p_raw = extract_wheel_part(
                    src_name,
                    src_obj,
                    q,
                    depsgraph,
                    co_inv,
                    origin_q,
                    m_car_to_wheel,
                    scale,
                    mat_cache,
                    export_col,
                    target_tris,
                )
                if part_obj is not None:
                    part_objs.append(part_obj)
                    wheel_raw_tris += p_raw

            if not part_objs:
                raise RuntimeError(f"Failed to build wheel mesh for {wheel_name}")

            # Measure runout from Tire + Rim (first object is Tire Basic) before join too
            bpy.ops.object.select_all(action="DESELECT")
            for po in part_objs:
                po.select_set(True)
            bpy.context.view_layer.objects.active = part_objs[0]
            if len(part_objs) > 1:
                bpy.ops.object.join()

            joined = bpy.context.view_layer.objects.active
            joined.name = wheel_name
            joined.data.name = f"__exp_{wheel_name}_mesh"
            joined.data.validate(verbose=False)
            joined.parent = car_root
            joined.location = pivot_norm
            joined.rotation_mode = "XYZ"
            joined.rotation_euler = m_wheel_to_car.to_euler("XYZ")

            runout_mm, radius_m, width_m = measure_wheel_runout_mm(joined.data)
            print(f"  {wheel_name}: runout={runout_mm:.3f} mm, r={radius_m:.4f} m, w={width_m:.4f} m")

            w_exp_tris = count_tris(joined.data)
            total_raw_tris += wheel_raw_tris
            total_exp_tris += w_exp_tris
            export_rows.append((wheel_name, "wheels", wheel_raw_tris, w_exp_tris))
            cat_stats["wheels"]["meshCount"] += 1
            cat_stats["wheels"]["rawTriangles"] += wheel_raw_tris
            cat_stats["wheels"]["exportedTriangles"] += w_exp_tris

            q_blender = m_wheel_to_car.to_quaternion().normalized()
            manifest_wheels[wheel_name] = {
                "position": blender_to_gltf_vec(pivot_norm),
                "mountQuaternion": blender_to_gltf_quat(q_blender),
                "radius": round(float(radius_m), 5),
                "width": round(float(width_m), 5),
                "runoutMm": round(float(runout_mm), 3),
                "isFront": q.startswith("F"),
                "isLeft": q.endswith("L"),
            }

        # 5. Temporarily rename originals so glTF materials keep clean exact names
        orig_mat_names = rename_source_materials_temporarily(mat_cache)

        # 5b. Merge static meshes inside each Grp_* node to slash draw calls
        merged_before, merged_after = merge_static_group_children(group_nodes, export_col)

        # 6. Export ONLY __SimExport collection objects to GLB (do NOT apply pivot rotations)
        bpy.ops.object.select_all(action="DESELECT")
        for obj in export_col.objects:
            obj.select_set(True)
        bpy.context.view_layer.objects.active = car_root

        bpy.ops.export_scene.gltf(
            filepath=str(args.output),
            export_format="GLB",
            use_selection=True,
            export_yup=True,
            export_materials="EXPORT",
            export_apply=True,
            export_draco_mesh_compression_enable=True,
            export_draco_mesh_compression_level=6,
            export_draco_position_quantization=14,
            export_draco_normal_quantization=10,
            export_draco_texcoord_quantization=12,
        )

        for clean_name, exp_mat in mat_cache.values():
            exp_mat.name = f"__exp_{clean_name}"
        for orig_mat, orig_name in orig_mat_names.items():
            orig_mat.name = orig_name

        # 7. Compute final metric dimensions for manifest
        fl = manifest_wheels["Wheel_FL"]["position"]
        fr = manifest_wheels["Wheel_FR"]["position"]
        rl = manifest_wheels["Wheel_RL"]["position"]
        rr = manifest_wheels["Wheel_RR"]["position"]

        wheelbase_m = 0.5 * (fl[2] + fr[2]) - 0.5 * (rl[2] + rr[2])
        front_track_m = abs(fl[0] - fr[0])
        rear_track_m = abs(rl[0] - rr[0])
        avg_radius_m = 0.25 * sum(manifest_wheels[k]["radius"] for k in manifest_wheels)
        avg_width_m = 0.25 * sum(manifest_wheels[k]["width"] for k in manifest_wheels)

        overall_min_z = min(chassis_min.z, 0.0)
        overall_max_z = max(chassis_max.z, avg_radius_m * 2.0)

        manifest: Dict = {
            "sourceBlend": Path(bpy.data.filepath).name if bpy.data.filepath else "GLI Model7.blend",
            "modelFile": args.output.name,
            "exportedAt": int(time.time()),
            "scaleFactor": round(float(scale), 6),
            "coordinateSystem": {
                "forward": "+Z",
                "up": "+Y",
                "left": "+X",
            },
            "dimensionsMeters": {
                "width": round(float(chassis_max.x - chassis_min.x), 4),
                "length": round(float(chassis_max.y - chassis_min.y), 4),
                "height": round(float(overall_max_z - overall_min_z), 4),
                "wheelbase": round(float(wheelbase_m), 4),
                "frontTrack": round(float(front_track_m), 4),
                "rearTrack": round(float(rear_track_m), 4),
                "wheelRadius": round(float(avg_radius_m), 4),
                "tireWidth": round(float(avg_width_m), 4),
                "groundClearance": round(float(max(0.0, chassis_min.z)), 4),
            },
            "wheels": manifest_wheels,
            "stats": {
                "rawTriangles": int(total_raw_tris),
                "exportedTriangles": int(total_exp_tris),
                "meshCount": int(len(export_rows)),
                "highRes": bool(args.high_res),
                "categories": cat_stats,
            },
        }
        if hood_manifest is not None:
            manifest["hood"] = hood_manifest
        if sw_manifest is not None:
            manifest["steeringWheel"] = sw_manifest
        if interior_manifest is not None:
            manifest["interior"] = interior_manifest
        if engine_anim_manifest is not None:
            manifest["engineAnimation"] = engine_anim_manifest
        if needle_manifest:
            manifest["clusterNeedles"] = needle_manifest

        with open(args.manifest, "w", encoding="utf-8") as f:
            json.dump(manifest, f, indent=2)
            f.write("\n")

        print("\n=== Export Summary by Category ===")
        for cat_name, cs in cat_stats.items():
            print(
                f"  {cat_name:14s}: {cs['meshCount']:3d} meshes, "
                f"{cs['rawTriangles']:10,d} raw -> {cs['exportedTriangles']:9,d} tris"
            )
        print("\n=== Top 30 Exported Objects ===")
        print(f"{'Object':34s} {'Cat':14s} {'Raw Tris':>10s} {'Export Tris':>12s}")
        print("-" * 74)
        for name, cat, rt, et in sorted(export_rows, key=lambda r: -r[3])[:30]:
            print(f"{name:34s} {cat:14s} {rt:10,d} {et:12,d}")
        print("-" * 74)
        print(f"{'TOTAL':34s} {'':14s} {total_raw_tris:10,d} {total_exp_tris:12,d}")
        size_mb = args.output.stat().st_size / (1024 * 1024)
        print(f"\nWrote GLB:      {args.output} ({size_mb:.2f} MB)")
        print(f"Wrote Manifest: {args.manifest}")
        print(
            f"Dimensions (m): L={manifest['dimensionsMeters']['length']:.3f}, "
            f"W={manifest['dimensionsMeters']['width']:.3f}, "
            f"H={manifest['dimensionsMeters']['height']:.3f}, "
            f"WB={manifest['dimensionsMeters']['wheelbase']:.3f}"
        )
    finally:
        if hood_pivot_empty is not None:
            if hood_orig_loc is not None:
                hood_pivot_empty.location = hood_orig_loc
            if hood_orig_rot is not None:
                hood_pivot_empty.rotation_euler = hood_orig_rot


if __name__ == "__main__":
    main()
