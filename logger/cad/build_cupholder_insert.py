#!/usr/bin/env python3
"""Generate watertight, vase-mode-ready Mk5 GLI twin-cupholder insert STLs
directly from Exports/cupholder_reference.obj, enforcing undercut-free draft,
taper-only seating (no bottoming out), and automated 3D clearance checks.

Usage (from repo root):
    python3 logger/cad/build_cupholder_insert.py
    python3 logger/cad/build_cupholder_insert.py --offset-mm 1.15 --min-bridge-clearance-mm 5.0
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import shapely.geometry as sg
import trimesh
from scipy.spatial import cKDTree


def load_reference_mm(obj_path: Path) -> trimesh.Trimesh:
    """Load cupholder OBJ (meters, car-origin +Y up) scaled to millimeters."""
    mesh = trimesh.load(obj_path, force="mesh", process=False)
    v_mm = mesh.vertices * 1000.0
    return trimesh.Trimesh(vertices=v_mm, faces=mesh.faces, process=True)


def fit_rim_plane(mesh: trimesh.Trimesh) -> Tuple[np.ndarray, np.ndarray, float]:
    """Fit plane to open top rim boundary vertices. Returns (centroid, +Y-ward normal, rms_mm)."""
    edges = mesh.edges_sorted
    vals, counts = np.unique(edges, axis=0, return_counts=True)
    b_edges = vals[counts == 1]
    b_verts = np.unique(b_edges.ravel())
    bv = mesh.vertices[b_verts]
    centroid = bv.mean(axis=0)
    _, _, vt = np.linalg.svd(bv - centroid)
    normal = vt[2]
    if normal[1] < 0:
        normal = -normal
    normal = normal / np.linalg.norm(normal)
    rms = float(np.sqrt(np.mean(((bv - centroid) @ normal) ** 2)))
    return centroid, normal, rms


def make_basis_from_up(up: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build right-handed (e_x, e_y, e_z=up) orthonormal basis close to car (+X, -Z, +Y)."""
    ez = up / np.linalg.norm(up)
    ref_x = np.array([1.0, 0.0, 0.0])
    ex = ref_x - np.dot(ref_x, ez) * ez
    ex = ex / np.linalg.norm(ex)
    ey = np.cross(ez, ex)
    ey = ey / np.linalg.norm(ey)
    return ex, ey, ez


def world_to_frame(pts: np.ndarray, origin: np.ndarray, basis: Tuple[np.ndarray, np.ndarray, np.ndarray]) -> np.ndarray:
    ex, ey, ez = basis
    R = np.stack([ex, ey, ez], axis=1)
    return (pts - origin) @ R


def frame_to_world(pts: np.ndarray, origin: np.ndarray, basis: Tuple[np.ndarray, np.ndarray, np.ndarray]) -> np.ndarray:
    ex, ey, ez = basis
    R = np.stack([ex, ey, ez], axis=1)
    return pts @ R.T + origin


def largest_closed_polygon(mesh_f: trimesh.Trimesh, z_val: float) -> sg.Polygon | None:
    """Slice mesh_f (in frame coords, +Z up) at z_val and return largest closed 2D polygon."""
    sec = mesh_f.section(plane_origin=[0.0, 0.0, z_val], plane_normal=[0.0, 0.0, 1.0])
    if sec is None:
        return None
    polys: List[sg.Polygon] = []
    for path in sec.discrete:
        if len(path) < 4:
            continue
        if np.linalg.norm(path[0, :2] - path[-1, :2]) > 0.5:
            continue
        p = sg.Polygon(path[:, :2]).buffer(0)
        if isinstance(p, sg.MultiPolygon):
            p = max(p.geoms, key=lambda g: g.area)
        if isinstance(p, sg.Polygon) and p.area > 50.0:
            polys.append(p)
    if not polys:
        return None
    return max(polys, key=lambda g: g.area)


def resample_ring_ccw(poly: sg.Polygon, n_pts: int, prev_ring: np.ndarray | None = None) -> np.ndarray:
    """Resample polygon exterior to n_pts evenly spaced CCW points, phase-aligned to prev_ring."""
    p = sg.polygon.orient(poly, sign=1.0)
    ring = sg.LineString(p.exterior.coords)
    dists = np.linspace(0.0, ring.length, n_pts, endpoint=False)
    pts = np.array([ring.interpolate(d).coords[0] for d in dists], dtype=np.float64)
    if prev_ring is not None:
        d2 = np.sum((pts - prev_ring[0]) ** 2, axis=1)
        shift = int(np.argmin(d2))
        pts = np.roll(pts, -shift, axis=0)
    return pts


def build_loft_mesh(z_levels: np.ndarray, rings_xy: List[np.ndarray]) -> trimesh.Trimesh:
    """Build watertight outward-normal triangulated loft from stacked CCW 2D rings."""
    n_levels = len(z_levels)
    n_pts = rings_xy[0].shape[0]
    verts = []
    for z, r in zip(z_levels, rings_xy):
        col = np.full((n_pts, 1), z, dtype=np.float64)
        verts.append(np.hstack([r, col]))
    bot_center_idx = n_levels * n_pts
    top_center_idx = bot_center_idx + 1
    bot_c = np.array([[rings_xy[0][:, 0].mean(), rings_xy[0][:, 1].mean(), z_levels[0]]])
    top_c = np.array([[rings_xy[-1][:, 0].mean(), rings_xy[-1][:, 1].mean(), z_levels[-1]]])
    verts_arr = np.vstack(verts + [bot_c, top_c])

    faces = []
    for k in range(n_levels - 1):
        b0 = k * n_pts
        b1 = (k + 1) * n_pts
        for i in range(n_pts):
            j = (i + 1) % n_pts
            faces.append([b0 + i, b0 + j, b1 + j])
            faces.append([b0 + i, b1 + j, b1 + i])

    for i in range(n_pts):
        j = (i + 1) % n_pts
        faces.append([bot_center_idx, j, i])

    bt = (n_levels - 1) * n_pts
    for i in range(n_pts):
        j = (i + 1) % n_pts
        faces.append([top_center_idx, bt + i, bt + j])

    mesh = trimesh.Trimesh(vertices=verts_arr, faces=np.array(faces, dtype=np.int64), process=True)
    trimesh.repair.fix_normals(mesh, multibody=False)
    if mesh.volume < 0:
        mesh.invert()
    return mesh


def generate_insert(
    ref_world: trimesh.Trimesh,
    frame_origin: np.ndarray,
    basis: Tuple[np.ndarray, np.ndarray, np.ndarray],
    z_bot: float,
    z_top: float,
    step_mm: float,
    offset_mm: float,
    n_ring_pts: int = 240,
    monotonic_draft: bool = True,
) -> Tuple[trimesh.Trimesh, np.ndarray, List[sg.Polygon], List[sg.Polygon]]:
    """Slice ref mesh along frame +Z, inset inward, enforce monotonic draft, and loft."""
    ref_f = trimesh.Trimesh(
        vertices=world_to_frame(ref_world.vertices, frame_origin, basis),
        faces=ref_world.faces,
        process=False,
    )
    z_levels = np.arange(z_bot, z_top + 1e-6, step_mm)
    raw_polys: List[sg.Polygon] = []
    inset_polys: List[sg.Polygon] = []

    for z in z_levels:
        p = largest_closed_polygon(ref_f, float(z))
        if p is None:
            raise RuntimeError(f"Failed to extract closed contour at frame z={z:.2f} mm")
        pi = p.buffer(-offset_mm, join_style=1, resolution=32)
        if isinstance(pi, sg.MultiPolygon):
            pi = max(pi.geoms, key=lambda g: g.area)
        if not isinstance(pi, sg.Polygon) or pi.area < 50.0:
            raise RuntimeError(f"Inset collapsed at frame z={z:.2f} mm")
        raw_polys.append(p)
        inset_polys.append(pi)

    if monotonic_draft:
        safe_polys: List[sg.Polygon] = [inset_polys[-1]]
        for idx in range(len(inset_polys) - 2, -1, -1):
            inter = inset_polys[idx].intersection(safe_polys[-1]).buffer(0)
            if isinstance(inter, sg.MultiPolygon):
                inter = max(inter.geoms, key=lambda g: g.area)
            safe_polys.append(inter)
        safe_polys.reverse()
    else:
        safe_polys = inset_polys

    rings: List[np.ndarray] = []
    prev_r = None
    for p in reversed(safe_polys):
        r = resample_ring_ccw(p, n_ring_pts, prev_r)
        rings.append(r)
        prev_r = r
    rings.reverse()

    insert_f = build_loft_mesh(z_levels, rings)
    return insert_f, z_levels, raw_polys, safe_polys


def signed_clearance_points(
    ref_in_frame: trimesh.Trimesh,
    query_pts_f: np.ndarray,
    tree: cKDTree | None = None,
) -> np.ndarray:
    """Exact signed distance from insert outer points to reference cavity triangles.
    Uses scipy cKDTree + exact point-to-triangle distance (no rtree needed).
    Positive = inside cavity (safe gap), negative = collision / penetration."""
    if tree is None:
        tree = cKDTree(ref_in_frame.triangles_center)
    _, cand_ids = tree.query(query_pts_f, k=16)
    tris = ref_in_frame.triangles[cand_ids]  # (N, K, 3, 3)
    N, K = cand_ids.shape
    pts_rep = np.repeat(query_pts_f[:, None, :], K, axis=1).reshape(-1, 3)
    closest = trimesh.triangles.closest_point(tris.reshape(-1, 3, 3), pts_rep).reshape(N, K, 3)
    diff = query_pts_f[:, None, :] - closest
    d2 = np.sum(diff ** 2, axis=2)
    best_k = np.argmin(d2, axis=1)
    idx_n = np.arange(N)
    best_tri = cand_ids[idx_n, best_k]
    best_vec = diff[idx_n, best_k]
    best_dist = np.sqrt(d2[idx_n, best_k])
    normals = ref_in_frame.face_normals[best_tri]
    signs = np.where(np.sum(best_vec * normals, axis=1) >= 0.0, 1.0, -1.0)
    return best_dist * signs


def run_checks(
    name: str,
    ref_world: trimesh.Trimesh,
    frame_origin: np.ndarray,
    basis: Tuple[np.ndarray, np.ndarray, np.ndarray],
    insert_f: trimesh.Trimesh,
    z_bot: float,
    z_top: float,
    offset_mm: float,
) -> dict:
    ref_f = trimesh.Trimesh(
        vertices=world_to_frame(ref_world.vertices, frame_origin, basis),
        faces=ref_world.faces,
        process=False,
    )
    # Build reusable KD-tree over cavity triangles
    ref_tree = cKDTree(ref_f.triangles_center)
    # Exclude the 2 cap center vertices
    pts_side = insert_f.vertices[:-2]
    stride = max(1, len(pts_side) // 1800)
    sample_pts = pts_side[::stride]
    gaps = signed_clearance_points(ref_f, sample_pts, ref_tree)

    # Insertion-path sweep (+24 mm -> 0 mm along frame +Z)
    sweep_dz = np.arange(0.0, 24.5, 2.0)
    sweep_min_gaps = []
    sweep_pts = pts_side[::max(1, len(pts_side) // 600)]
    for dz in sweep_dz:
        moved = sweep_pts.copy()
        moved[:, 2] += dz
        inside_z = moved[:, 2] <= (z_top + 0.1)
        if not np.any(inside_z):
            sweep_min_gaps.append(float("nan"))
            continue
        sgaps = signed_clearance_points(ref_f, moved[inside_z], ref_tree)
        sweep_min_gaps.append(float(sgaps.min()))

    # Floor / bridge / ledge vertical clearance along car-vertical +Y
    ins_world_v = frame_to_world(insert_f.vertices, frame_origin, basis)
    bot_mask = insert_f.vertices[:, 2] <= z_bot + 0.05
    bot_world = ins_world_v[bot_mask]

    ref_fn = ref_world.face_normals
    ref_fc = ref_world.triangles_center
    floor_mask = np.abs(ref_fn[:, 1]) > 0.75

    def min_vert_clear(z0: float, z1: float) -> float:
        rm = floor_mask & (ref_fc[:, 2] >= z0) & (ref_fc[:, 2] < z1)
        bm = (bot_world[:, 2] >= z0) & (bot_world[:, 2] < z1)
        if not rm.any() or not bm.any():
            return float("nan")
        return float(bot_world[bm, 1].min() - ref_fc[rm, 1].max())

    clr_bridge = min_vert_clear(175, 215)
    clr_shallow = min_vert_clear(215, 290)
    clr_deep = min_vert_clear(100, 175)

    # Printability: side wall overhang vs vertical +Z (0 = vertical, >45 = needs support)
    fn_ins = insert_f.face_normals
    side_face_mask = np.abs(fn_ins[:, 2]) < 0.9
    overhang_deg = float(np.degrees(np.arcsin(np.clip(-fn_ins[side_face_mask, 2], 0.0, 1.0))).max())
    flare_deg = float(np.degrees(np.arcsin(np.clip(fn_ins[side_face_mask, 2], 0.0, 1.0))).max())

    stats = {
        "name": name,
        "watertight": bool(insert_f.is_watertight),
        "winding_consistent": bool(insert_f.is_winding_consistent),
        "volume_cm3": float(insert_f.volume / 1000.0),
        "bounds_mm": np.round(insert_f.bounds[1] - insert_f.bounds[0], 2).tolist(),
        "gap_min": float(gaps.min()),
        "gap_p5": float(np.percentile(gaps, 5)),
        "gap_med": float(np.median(gaps)),
        "gap_p95": float(np.percentile(gaps, 95)),
        "gap_max": float(gaps.max()),
        "collisions": int((gaps < 0.0).sum()),
        "sweep_dz": sweep_dz.tolist(),
        "sweep_min_gaps": sweep_min_gaps,
        "clr_bridge_mm": clr_bridge,
        "clr_shallow_mm": clr_shallow,
        "clr_deep_ledge_mm": clr_deep,
        "max_downward_overhang_deg": overhang_deg,
        "max_upward_flare_deg": flare_deg,
        "sample_pts_f": sample_pts,
        "sample_gaps": gaps,
        "offset_mm": offset_mm,
    }

    print(f"\n=== Verification Report: {name} ===")
    print(f"  Watertight / Winding : {stats['watertight']} / {stats['winding_consistent']}")
    print(f"  Volume (solid)       : {stats['volume_cm3']:.1f} cm^3")
    print(f"  Size (X x Y x Z)     : {stats['bounds_mm'][0]:.2f} x {stats['bounds_mm'][1]:.2f} x {stats['bounds_mm'][2]:.2f} mm")
    print(f"  Sidewall Gap (mm)    : min={stats['gap_min']:.2f}, p5={stats['gap_p5']:.2f}, med={stats['gap_med']:.2f}, p95={stats['gap_p95']:.2f}, max={stats['gap_max']:.2f}")
    print(f"  Collisions (<0 mm)   : {stats['collisions']} / {len(sample_pts)}")
    valid_sweep = [g for g in sweep_min_gaps if not np.isnan(g)]
    print(f"  Insertion Sweep min  : {min(valid_sweep):.2f} mm (across +0..+24 mm drop-in)")
    print(f"  Bottom Clearances    : bridge={clr_bridge:.2f} mm | shallow={clr_shallow:.2f} mm | deep ledge={clr_deep:.2f} mm")
    print(f"  Max overhang / flare : {overhang_deg:.2f} deg / {flare_deg:.2f} deg (support-free if <=45 deg)")
    return stats


def make_print_stl(insert_f: trimesh.Trimesh, out_path: Path) -> trimesh.Trimesh:
    """Center X/Y at 0 and place bottom flat on build plate Z=0."""
    m = insert_f.copy()
    cx = 0.5 * (m.bounds[0, 0] + m.bounds[1, 0])
    cy = 0.5 * (m.bounds[0, 1] + m.bounds[1, 1])
    z0 = m.bounds[0, 2]
    m.apply_translation([-cx, -cy, -z0])
    m.export(out_path)
    print(f"  Exported STL: {out_path} ({out_path.stat().st_size / 1024:.1f} KB)")
    return m


def plot_report(
    out_png: Path,
    ref_world: trimesh.Trimesh,
    level_stats: dict,
    level_origin: np.ndarray,
    level_basis: Tuple[np.ndarray, np.ndarray, np.ndarray],
    level_z_levels: np.ndarray,
    level_raw: List[sg.Polygon],
    level_safe: List[sg.Polygon],
    level_insert_f: trimesh.Trimesh,
) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(12, 9.5))

    ax = axes[0, 0]
    pick = [0, len(level_z_levels) // 2, len(level_z_levels) - 1]
    cols = ["#1d4ed8", "#059669", "#b91c1c"]
    for idx, c in zip(pick, cols):
        rx, ry = level_raw[idx].exterior.xy
        sx, sy = level_safe[idx].exterior.xy
        z_mm = level_z_levels[idx] - level_z_levels[0]
        ax.plot(rx, ry, "--", color=c, lw=1.0, alpha=0.7, label=f"Cavity z={z_mm:.0f}mm")
        ax.plot(sx, sy, "-", color=c, lw=1.7, label=f"Insert z={z_mm:.0f}mm")
    ax.set_title("Cross-sections: Cavity (--) vs Monotonic Insert (-)")
    ax.set_xlabel("X (mm)"); ax.set_ylabel("Car -Z (mm)")
    ax.set_aspect("equal"); ax.legend(fontsize=7, ncol=2)

    ax = axes[0, 1]
    pts = level_stats["sample_pts_f"]
    gaps = level_stats["sample_gaps"]
    sc = ax.scatter(
        pts[:, 0], pts[:, 1], c=gaps, s=7, cmap="viridis",
        vmin=max(0.0, level_stats["offset_mm"] - 0.3),
        vmax=level_stats["offset_mm"] + 1.0,
    )
    plt.colorbar(sc, ax=ax, label="Normal gap to wall (mm)")
    ax.set_title(f"Sidewall Gap Heatmap (min={level_stats['gap_min']:.2f}, med={level_stats['gap_med']:.2f} mm)")
    ax.set_xlabel("X (mm)"); ax.set_ylabel("Car -Z (mm)")
    ax.set_aspect("equal")

    ax = axes[1, 0]
    rv = ref_world.vertices
    iv = frame_to_world(level_insert_f.vertices, level_origin, level_basis)
    ax.scatter(rv[:, 2], rv[:, 1], s=0.35, c="#94a3b8", alpha=0.5, label="Cupholder cavity")
    ax.scatter(iv[:, 2], iv[:, 1], s=1.0, c="#2563eb", alpha=0.65, label="ABS insert (car-level)")
    ax.axhline(
        level_z_levels[0], color="#dc2626", ls="--", lw=0.9,
        label=f"Bottom Y={level_z_levels[0]:.1f} mm (+{level_stats['clr_bridge_mm']:.1f} mm over bridge)",
    )
    ax.set_title("Side Profile (Car Z vs Car Y) — Taper Seating & No Bottom-Out")
    ax.set_xlabel("Car Z (mm)"); ax.set_ylabel("Car Y / Up (mm)")
    ax.set_aspect("equal"); ax.legend(fontsize=7.5, loc="lower right")

    ax = axes[1, 1]
    dz = np.array(level_stats["sweep_dz"])
    sg_arr = np.array(level_stats["sweep_min_gaps"], dtype=float)
    valid = ~np.isnan(sg_arr)
    ax.plot(dz[valid], sg_arr[valid], "o-", color="#0f766e", lw=2, markersize=4, label="Min wall clearance")
    ax.axhline(0.0, color="#dc2626", ls="--", lw=1.0, label="Collision threshold (0 mm)")
    ax.axhline(level_stats["offset_mm"], color="#f59e0b", ls=":", lw=1.2, label=f"Nominal target ({level_stats['offset_mm']:.2f} mm)")
    ax.set_title("Top-Down Insertion Sweep Clearance (+Y Axis)")
    ax.set_xlabel("Height above seated position (mm)"); ax.set_ylabel("Min clearance to cavity (mm)")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    print(f"  Saved verification plot: {out_png}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--obj", type=Path, default=Path("Exports/cupholder_reference.obj"))
    parser.add_argument("--out-dir", type=Path, default=Path("logger/cad"))
    parser.add_argument("--offset-mm", type=float, default=1.15, help="Perpendicular wall offset (mm): e.g. 1.0mm silicone + 0.15mm tol")
    parser.add_argument("--min-bridge-clearance-mm", type=float, default=5.0, help="Vertical clearance above raised center bridge (mm)")
    parser.add_argument("--step-mm", type=float, default=1.0)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    ref_world = load_reference_mm(args.obj)
    rim_c, rim_n, rim_rms = fit_rim_plane(ref_world)
    tilt_deg = float(np.degrees(np.arccos(np.clip(rim_n[1], -1.0, 1.0))))

    edges = ref_world.edges_sorted
    vals, counts = np.unique(edges, axis=0, return_counts=True)
    bv = ref_world.vertices[np.unique(vals[counts == 1].ravel())]
    rim_y_min = float(bv[:, 1].min())
    rim_y_max = float(bv[:, 1].max())

    ref_fn = ref_world.face_normals
    ref_fc = ref_world.triangles_center
    bridge_top_y = float(ref_fc[(np.abs(ref_fn[:, 1]) > 0.75) & (ref_fc[:, 2] >= 175) & (ref_fc[:, 2] < 215), 1].max())

    print(f"Loaded {args.obj}: {len(ref_world.vertices)} verts, {len(ref_world.faces)} tris")
    print(f"Rim plane: tilt={tilt_deg:.2f} deg (RMS={rim_rms:.2f} mm), Y=[{rim_y_min:.2f}, {rim_y_max:.2f}] mm")
    print(f"Center bridge max Y: {bridge_top_y:.2f} mm")

    # 1) CAR-LEVEL insert (pure vase-mode ready: flat bottom + flat car-level top)
    level_origin = np.array([0.0, 0.0, 0.0])
    level_basis = make_basis_from_up(np.array([0.0, 1.0, 0.0]))
    z_bot_lvl = bridge_top_y + args.min_bridge_clearance_mm
    z_top_lvl = rim_y_min - 0.3

    lvl_ins, lvl_z, lvl_raw, lvl_safe = generate_insert(
        ref_world, level_origin, level_basis, z_bot_lvl, z_top_lvl, args.step_mm, args.offset_mm
    )
    lvl_stats = run_checks(
        "Car-Level Vase-Mode Insert (IMU-level top)",
        ref_world, level_origin, level_basis, lvl_ins, z_bot_lvl, z_top_lvl, args.offset_mm,
    )
    make_print_stl(lvl_ins, args.out_dir / "cupholder_insert_vasemode_level.stl")

    # 2) RIM-PARALLEL full-height insert (follows exact 5.5 deg rim tilt)
    rim_basis = make_basis_from_up(rim_n)
    ref_rim = trimesh.Trimesh(
        vertices=world_to_frame(ref_world.vertices, rim_c, rim_basis),
        faces=ref_world.faces,
        process=False,
    )
    rim_b_z = world_to_frame(bv, rim_c, rim_basis)[:, 2]
    z_top_rim = float(rim_b_z.min()) - 0.5
    z_bot_rim = -40.0
    for cand in np.arange(-42.0, -25.0, 0.5):
        p = largest_closed_polygon(ref_rim, float(cand))
        if p is None:
            continue
        ring_xy = np.array(p.exterior.coords)
        ring_f = np.hstack([ring_xy, np.full((len(ring_xy), 1), cand)])
        ring_w = frame_to_world(ring_f, rim_c, rim_basis)
        if ring_w[:, 1].min() >= bridge_top_y + args.min_bridge_clearance_mm:
            z_bot_rim = float(cand)
            break

    rim_ins, _, _, _ = generate_insert(
        ref_world, rim_c, rim_basis, z_bot_rim, z_top_rim, args.step_mm, args.offset_mm
    )
    run_checks(
        "Rim-Parallel Full-Height Vase-Mode Insert (5.5 deg rim)",
        ref_world, rim_c, rim_basis, rim_ins, z_bot_rim, z_top_rim, args.offset_mm,
    )
    make_print_stl(rim_ins, args.out_dir / "cupholder_insert_vasemode_fullrim.stl")

    plot_report(
        args.out_dir / "cupholder_clearance_report.png",
        ref_world, lvl_stats, level_origin, level_basis, lvl_z, lvl_raw, lvl_safe, lvl_ins,
    )


if __name__ == "__main__":
    main()
