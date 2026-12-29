"""Process a Viofo A329S (Novatek) dashcam trio (Front 4K / Interior 2K / Rear 2K)
into an open, tool-friendly, human-readable sidecar bundle:

  <out_dir>/
    manifest.json       # Provenance, ffprobe metadata, column schema, summary stats
    telemetry.csv       # Canonical 1 Hz time series keyed by clip-relative t_s
    events.json         # Auto-detected markers (GPS lock, movement, voltage, audio peak)
    contact_sheet.jpg   # 3-row synchronized visual QA strip (F / I / R)

Usage:
    python3 tools/process_dashcam.py --trio-dir tmp/dashcam/dashcam_session_a
    python3 tools/process_dashcam.py --trio-dir tmp/dashcam/dashcam_session_a --no-ocr
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import shutil
import struct
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

SCHEMA_VERSION = "1.0"
KNOTS_TO_MPH = 1.15077945
KNOTS_TO_MS = 0.51444444
EARTH_RADIUS_M = 6371000.0

VOLTAGE_RE = re.compile(r"(\d{1,2}\.\d{2})\s*V")
SPEED_RE = re.compile(r"(\d{1,3})\s*MPH")
STAMP_TIME_RE = re.compile(r"(\d{4}-\d{2}-\d{2})\s*(\d{2}:\d{2}:\d{2})")

COLUMN_SCHEMA: Dict[str, Dict[str, str]] = {
    "t_s": {"unit": "s", "source": "video_clock", "desc": "Clip-relative timestamp"},
    "utc_iso": {"unit": "ISO-8601", "source": "embedded_gps", "desc": "UTC timestamp from Novatek freeGPS atom"},
    "gps_active": {"unit": "bool(0/1)", "source": "embedded_gps", "desc": "GPS status flag ('A'=1, 'V'=0)"},
    "gps_stale": {"unit": "bool(0/1)", "source": "derived", "desc": "1 when GPS timestamp is stuck/cached before fresh fix"},
    "lat_deg": {"unit": "deg", "source": "embedded_gps", "desc": "Latitude (WGS84 decimal degrees)"},
    "lon_deg": {"unit": "deg", "source": "embedded_gps", "desc": "Longitude (WGS84 decimal degrees)"},
    "east_m": {"unit": "m", "source": "derived", "desc": "Local east offset from first fresh GPS fix"},
    "north_m": {"unit": "m", "source": "derived", "desc": "Local north offset from first fresh GPS fix"},
    "speed_mph": {"unit": "mph", "source": "embedded_gps", "desc": "GPS ground speed"},
    "speed_ms": {"unit": "m/s", "source": "embedded_gps", "desc": "GPS ground speed"},
    "bearing_deg": {"unit": "deg", "source": "embedded_gps", "desc": "GPS course over ground (0=N, 90=E)"},
    "gps_accel_ms2": {"unit": "m/s^2", "source": "derived", "desc": "Central-difference longitudinal accel from 1 Hz GPS speed"},
    "voltage_v": {"unit": "V", "source": "ocr_stamp", "desc": "Vehicle voltage read from Front 4K bottom stamp"},
    "stamp_speed_mph": {"unit": "mph", "source": "ocr_stamp", "desc": "Burned-in speed stamp cross-check"},
    "audio_front_rms_db": {"unit": "dBFS", "source": "audio_front", "desc": "1 s RMS audio level (front mic)"},
    "audio_front_peak_db": {"unit": "dBFS", "source": "audio_front", "desc": "1 s peak audio level (front mic)"},
    "audio_interior_rms_db": {"unit": "dBFS", "source": "audio_interior", "desc": "1 s RMS audio level (interior mic)"},
    "audio_interior_peak_db": {"unit": "dBFS", "source": "audio_interior", "desc": "1 s peak audio level (interior mic)"},
}


@dataclass
class TrioPaths:
    trio_id: str
    front: Optional[Path]
    interior: Optional[Path]
    rear: Optional[Path]


def discover_trio(trio_dir: Path) -> TrioPaths:
    front = interior = rear = None
    for p in sorted(trio_dir.iterdir()):
        if not p.is_file() or p.suffix.lower() != ".mp4":
            continue
        stem = p.stem.upper()
        if stem.endswith("F"):
            front = p
        elif stem.endswith("I"):
            interior = p
        elif stem.endswith("R"):
            rear = p
    if not any((front, interior, rear)):
        raise FileNotFoundError(f"No *F/*I/*R.MP4 clips found in {trio_dir}")
    trio_id = trio_dir.name
    return TrioPaths(trio_id=trio_id, front=front, interior=interior, rear=rear)


def probe_media(path: Path) -> Dict[str, Any]:
    raw = subprocess.check_output(
        [
            "ffprobe",
            "-v",
            "quiet",
            "-print_format",
            "json",
            "-show_format",
            "-show_streams",
            str(path),
        ]
    )
    info = json.loads(raw)
    v = next((s for s in info.get("streams", []) if s.get("codec_type") == "video"), {})
    a = next((s for s in info.get("streams", []) if s.get("codec_type") == "audio"), {})
    num, den = (v.get("avg_frame_rate") or "0/1").split("/")
    fps = float(num) / float(den) if float(den) else 0.0
    return {
        "file": path.name,
        "size_bytes": int(info.get("format", {}).get("size", 0)),
        "duration_s": round(float(v.get("duration") or info.get("format", {}).get("duration") or 0.0), 3),
        "video": {
            "codec": v.get("codec_name"),
            "width": int(v.get("width", 0)),
            "height": int(v.get("height", 0)),
            "fps": round(fps, 3),
            "nb_frames": int(v.get("nb_frames", 0)),
            "bitrate_bps": int(v.get("bit_rate", 0)),
        },
        "audio": {
            "codec": a.get("codec_name"),
            "sample_rate": int(a.get("sample_rate", 0)) if a else 0,
            "channels": int(a.get("channels", 0)) if a else 0,
            "duration_s": round(float(a.get("duration", 0.0)), 3) if a else 0.0,
        },
    }


def dm_to_dd(dm: float, hemi: str) -> float:
    deg = int(dm // 100)
    mins = dm - deg * 100.0
    dd = deg + mins / 60.0
    return -dd if hemi in ("S", "W") else dd


def parse_novatek_gps(mp4_path: Path) -> List[Dict[str, Any]]:
    """Parse Viofo/Novatek moov.'gps ' index and mdat 'freeGPS ' binary records."""
    rows: List[Dict[str, Any]] = []
    with open(mp4_path, "rb") as f:
        f.seek(0, 2)
        end = f.tell()
        f.seek(0)
        moov: Optional[bytes] = None
        while f.tell() < end:
            pos = f.tell()
            hdr = f.read(8)
            if len(hdr) < 8:
                break
            sz, typ = struct.unpack(">I4s", hdr)
            if sz == 1:
                sz = struct.unpack(">Q", f.read(8))[0]
                hdr_len = 16
            elif sz == 0:
                sz = end - pos
                hdr_len = 8
            else:
                hdr_len = 8
            if typ == b"moov":
                moov = f.read(sz - hdr_len)
                break
            f.seek(pos + sz)

        if not moov:
            return rows
        idx = moov.find(b"gps ")
        if idx < 4:
            return rows
        atom_sz = struct.unpack(">I", moov[idx - 4 : idx])[0]
        gps_atom = moov[idx - 4 : idx - 4 + atom_sz]
        if len(gps_atom) < 16:
            return rows
        count = struct.unpack(">I", gps_atom[12:16])[0]
        max_entries = (len(gps_atom) - 16) // 8
        count = min(count, max_entries)

        for i in range(count):
            off, csz = struct.unpack(">II", gps_atom[16 + i * 8 : 24 + i * 8])
            if off <= 0 or csz < 92 or off + 92 > end:
                continue
            f.seek(off)
            ch = f.read(min(csz, 128))
            if ch[4:12] != b"freeGPS ":
                continue
            h, m, s, yr, mo, dy = struct.unpack("<6I", ch[48:72])
            if not (1 <= mo <= 12 and 1 <= dy <= 31 and 0 <= h <= 23 and 0 <= m <= 59 and 0 <= s <= 59):
                continue
            act, n_s, e_w = ch[72:75].decode("ascii", "replace")
            lat_dm, lon_dm, spd_kt, brg = struct.unpack("<4f", ch[76:92])
            lat = dm_to_dd(lat_dm, n_s)
            lon = dm_to_dd(lon_dm, e_w)
            rows.append(
                {
                    "t_s": float(i),
                    "utc_iso": f"{2000 + yr:04d}-{mo:02d}-{dy:02d}T{h:02d}:{m:02d}:{s:02d}Z",
                    "gps_active": 1 if act == "A" else 0,
                    "lat_deg": round(lat, 6),
                    "lon_deg": round(lon, 6),
                    "speed_mph": round(max(0.0, spd_kt) * KNOTS_TO_MPH, 2),
                    "speed_ms": round(max(0.0, spd_kt) * KNOTS_TO_MS, 3),
                    "bearing_deg": round(brg % 360.0, 1),
                }
            )
    return rows


def mark_stale_and_project(rows: List[Dict[str, Any]]) -> Tuple[Optional[int], Optional[Tuple[float, float]]]:
    """Detect repeated pre-fix cached timestamps and compute local east/north meters."""
    if not rows:
        return None, None

    # A row is considered stale while UTC matches the very first sample's UTC (cached fix).
    # Once UTC advances cleanly, mark lock_idx.
    lock_idx: Optional[int] = None
    first_utc = rows[0]["utc_iso"]
    for i in range(1, len(rows)):
        if rows[i]["gps_active"] == 1 and rows[i]["utc_iso"] != first_utc:
            # Step back to previous index if it already jumped from stale day/hour
            lock_idx = i
            break
    if lock_idx is None:
        lock_idx = 0

    for i, r in enumerate(rows):
        # Also catch any subsequent frozen timestamp with identical coords
        r["gps_stale"] = 1 if (r["gps_active"] == 0 or i < lock_idx) else 0

    ref_row = rows[lock_idx]
    lat0 = math.radians(ref_row["lat_deg"])
    lon0 = math.radians(ref_row["lon_deg"])
    cos_lat0 = math.cos(lat0)

    for i, r in enumerate(rows):
        if r["gps_stale"]:
            r["east_m"] = ""
            r["north_m"] = ""
        else:
            dlat = math.radians(r["lat_deg"]) - lat0
            dlon = math.radians(r["lon_deg"]) - lon0
            r["east_m"] = round(EARTH_RADIUS_M * dlon * cos_lat0, 2)
            r["north_m"] = round(EARTH_RADIUS_M * dlat, 2)

        # Central-difference longitudinal accel from 1 Hz GPS speed
        if 0 < i < len(rows) - 1:
            dt = rows[i + 1]["t_s"] - rows[i - 1]["t_s"]
            accel = (rows[i + 1]["speed_ms"] - rows[i - 1]["speed_ms"]) / dt if dt > 0 else 0.0
        elif i == 0 and len(rows) > 1:
            accel = rows[1]["speed_ms"] - rows[0]["speed_ms"]
        elif i == len(rows) - 1 and len(rows) > 1:
            accel = rows[-1]["speed_ms"] - rows[-2]["speed_ms"]
        else:
            accel = 0.0
        r["gps_accel_ms2"] = round(accel, 3)

    return lock_idx, (ref_row["lat_deg"], ref_row["lon_deg"])


def compute_audio_levels_1hz(mp4_path: Path, n_seconds: int) -> Tuple[List[float], List[float]]:
    """Decode audio track to 16 kHz mono float32 PCM and return 1 s RMS & peak dBFS."""
    raw = subprocess.check_output(
        [
            "ffmpeg",
            "-v",
            "quiet",
            "-i",
            str(mp4_path),
            "-ac",
            "1",
            "-ar",
            "16000",
            "-f",
            "f32le",
            "-",
        ]
    )
    y = np.frombuffer(raw, dtype=np.float32)
    rms_list: List[float] = []
    peak_list: List[float] = []
    sr = 16000
    for s in range(n_seconds):
        seg = y[s * sr : (s + 1) * sr]
        if seg.size == 0:
            rms_list.append(float("nan"))
            peak_list.append(float("nan"))
            continue
        rms = float(np.sqrt(np.mean(seg * seg)))
        pk = float(np.max(np.abs(seg)))
        rms_list.append(round(20.0 * math.log10(max(rms, 1e-6)), 2))
        peak_list.append(round(20.0 * math.log10(max(pk, 1e-6)), 2))
    return rms_list, peak_list


def _ocr_single_stamp(args: Tuple[int, str, str]) -> Tuple[int, Optional[float], Optional[float], Optional[str]]:
    sec, volt_img, full_img = args
    volt: Optional[float] = None
    spd: Optional[float] = None
    ts_txt: Optional[str] = None
    try:
        v_raw = subprocess.check_output(
            [
                "tesseract",
                volt_img,
                "stdout",
                "--psm",
                "7",
                "-c",
                "tessedit_char_whitelist=0123456789.V ",
            ],
            stderr=subprocess.DEVNULL,
        ).decode("utf-8", "ignore")
        mv = VOLTAGE_RE.search(v_raw.replace(" ", ""))
        if mv:
            val = float(mv.group(1))
            if 8.0 <= val <= 16.5:
                volt = round(val, 2)
        elif re.fullmatch(r"\d{2}\.\d{2}", v_raw.strip().replace(" ", "")):
            val = float(v_raw.strip().replace(" ", ""))
            if 8.0 <= val <= 16.5:
                volt = round(val, 2)
    except Exception:
        pass

    try:
        s_raw = subprocess.check_output(
            [
                "tesseract",
                full_img,
                "stdout",
                "--psm",
                "7",
                "-c",
                "tessedit_char_whitelist=0123456789MPH ",
            ],
            stderr=subprocess.DEVNULL,
        ).decode("utf-8", "ignore")
        ms = SPEED_RE.search(s_raw.replace(" ", ""))
        if ms:
            val = float(ms.group(1))
            if 0.0 <= val <= 180.0:
                spd = val
    except Exception:
        pass

    return sec, volt, spd, ts_txt


def _white_stamp_binarize(crop_bgr: np.ndarray) -> np.ndarray:
    # Keep only near-white neutral stamp pixels (filters out colored hood/glare)
    c_min = np.min(crop_bgr, axis=2)
    c_max = np.max(crop_bgr, axis=2)
    sat = c_max.astype(np.int16) - c_min.astype(np.int16)
    mask = (c_min >= 205) & (sat <= 28)
    bw = np.where(mask, 0, 255).astype(np.uint8)
    return cv2.copyMakeBorder(bw, 10, 10, 10, 10, cv2.BORDER_CONSTANT, value=255)


def extract_front_stamp_ocr(
    front_path: Path, n_seconds: int, workers: int = 6
) -> Dict[int, Tuple[Optional[float], Optional[float]]]:
    """Use ffmpeg at 1 fps + tesseract to read burned-in voltage and speed stamps."""
    if shutil.which("tesseract") is None:
        print("WARN: tesseract not found; skipping stamp OCR.")
        return {}

    results: Dict[int, Tuple[Optional[float], Optional[float]]] = {}
    with tempfile.TemporaryDirectory(prefix="viofo_ocr_") as tmp:
        tmp_dir = Path(tmp)
        # Single fast ffmpeg pass extracts only the bottom-left stamp bar (1 fps)
        subprocess.check_call(
            [
                "ffmpeg",
                "-v",
                "error",
                "-i",
                str(front_path),
                "-vf",
                "fps=1,crop=iw*0.29:ih*0.038:iw*0.004:ih*0.954",
                "-start_number",
                "0",
                str(tmp_dir / "bar_%04d.png"),
            ]
        )

        tasks: List[Tuple[int, str, str]] = []
        for sec in range(n_seconds):
            bar_p = tmp_dir / f"bar_{sec:04d}.png"
            if not bar_p.exists():
                continue
            img = cv2.imread(str(bar_p))
            if img is None:
                continue
            bh, bw = img.shape[:2]
            # Voltage box sits on right portion of bar (x ~ 0.72..0.96)
            v_bin = _white_stamp_binarize(img[:, int(bw * 0.70) : int(bw * 0.96)])
            # Speed box sits on far left of bar (x ~ 0.00..0.24)
            s_bin = _white_stamp_binarize(img[:, 0 : int(bw * 0.24)])
            v_p = str(tmp_dir / f"v_{sec:04d}.png")
            s_p = str(tmp_dir / f"s_{sec:04d}.png")
            cv2.imwrite(v_p, v_bin)
            cv2.imwrite(s_p, s_bin)
            tasks.append((sec, v_p, s_p))

        with ThreadPoolExecutor(max_workers=workers) as pool:
            for sec, volt, spd, _ in pool.map(_ocr_single_stamp, tasks):
                results[sec] = (volt, spd)
    return results


def build_contact_sheet(
    trio: TrioPaths,
    timestamps_s: List[Tuple[str, float]],
    out_path: Path,
    tile_w: int = 480,
    tile_h: int = 270,
) -> None:
    """Create a 3-row (Front / Interior / Rear) synchronized visual QA contact sheet."""
    cams: List[Tuple[str, Optional[Path]]] = [
        ("FRONT", trio.front),
        ("INTERIOR", trio.interior),
        ("REAR", trio.rear),
    ]
    active_cams = [(label, path) for label, path in cams if path is not None]
    if not active_cams or not timestamps_s:
        return

    cols = len(timestamps_s)
    rows = len(active_cams)
    header_h = 34
    canvas = np.full((rows * tile_h + header_h, cols * tile_w, 3), 18, dtype=np.uint8)

    for ci, (ev_label, sec) in enumerate(timestamps_s):
        txt = f"{sec:05.1f}s  {ev_label}"
        cv2.putText(
            canvas,
            txt,
            (ci * tile_w + 10, 23),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (235, 242, 250),
            1,
            cv2.LINE_AA,
        )

    for ri, (cam_label, cam_path) in enumerate(active_cams):
        assert cam_path is not None
        cap = cv2.VideoCapture(str(cam_path))
        for ci, (_, sec) in enumerate(timestamps_s):
            cap.set(cv2.CAP_PROP_POS_MSEC, sec * 1000.0)
            ok, frm = cap.read()
            x0, y0 = ci * tile_w, header_h + ri * tile_h
            if ok:
                tile = cv2.resize(frm, (tile_w, tile_h), interpolation=cv2.INTER_AREA)
            else:
                tile = np.zeros((tile_h, tile_w, 3), dtype=np.uint8)
            cv2.putText(
                tile,
                cam_label,
                (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.60,
                (255, 214, 102),
                2,
                cv2.LINE_AA,
            )
            canvas[y0 : y0 + tile_h, x0 : x0 + tile_w] = tile
        cap.release()

    cv2.imwrite(str(out_path), canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 88])


def detect_events(rows: List[Dict[str, Any]], lock_idx: Optional[int]) -> Dict[str, Any]:
    events: Dict[str, Any] = {}
    if lock_idx is not None and 0 <= lock_idx < len(rows):
        events["gps_lock"] = {
            "t_s": rows[lock_idx]["t_s"],
            "utc_iso": rows[lock_idx]["utc_iso"],
            "lat_deg": rows[lock_idx]["lat_deg"],
            "lon_deg": rows[lock_idx]["lon_deg"],
        }

    first_move = next((r for r in rows if r["speed_mph"] >= 1.0), None)
    if first_move:
        events["first_movement"] = {
            "t_s": first_move["t_s"],
            "utc_iso": first_move["utc_iso"],
            "speed_mph": first_move["speed_mph"],
        }

    peak_spd = max(rows, key=lambda r: r["speed_mph"], default=None)
    if peak_spd:
        events["peak_speed"] = {
            "t_s": peak_spd["t_s"],
            "utc_iso": peak_spd["utc_iso"],
            "speed_mph": peak_spd["speed_mph"],
        }

    volt_rows = [r for r in rows if isinstance(r.get("voltage_v"), (int, float))]
    if volt_rows:
        vmin = min(volt_rows, key=lambda r: r["voltage_v"])
        vmax = max(volt_rows, key=lambda r: r["voltage_v"])
        events["voltage_min"] = {"t_s": vmin["t_s"], "voltage_v": vmin["voltage_v"]}
        events["voltage_max"] = {"t_s": vmax["t_s"], "voltage_v": vmax["voltage_v"]}

    # Candidate audio spike while stationary (possible cold-start bark / door slam)
    parked = [
        r
        for r in rows
        if r["speed_mph"] < 0.5 and isinstance(r.get("audio_interior_rms_db"), (int, float))
    ]
    if parked:
        loud = max(parked, key=lambda r: r["audio_interior_rms_db"])
        events["parked_audio_peak"] = {
            "t_s": loud["t_s"],
            "rms_db": loud["audio_interior_rms_db"],
            "peak_db": loud.get("audio_interior_peak_db"),
        }
    return events


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Process Viofo A329S dashcam trio into manifest.json + telemetry.csv")
    p.add_argument("--trio-dir", type=Path, required=True, help="Directory holding *F/*I/*R.MP4 files")
    p.add_argument("--out", type=Path, default=None, help="Output directory (default: <trio-dir>/processed)")
    p.add_argument("--no-ocr", action="store_true", help="Skip tesseract stamp OCR for voltage/speed")
    p.add_argument("--no-contact-sheet", action="store_true", help="Skip generating contact_sheet.jpg")
    p.add_argument("--ocr-workers", type=int, default=6, help="Parallel tesseract workers")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    trio_dir: Path = args.trio_dir.resolve()
    out_dir: Path = (args.out or (trio_dir / "processed")).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    trio = discover_trio(trio_dir)
    primary = trio.front or trio.interior or trio.rear
    assert primary is not None

    print(f"=== Processing dashcam trio: {trio.trio_id} ===")
    streams_meta: Dict[str, Any] = {}
    for key, path in (("front", trio.front), ("interior", trio.interior), ("rear", trio.rear)):
        if path is not None:
            streams_meta[key] = probe_media(path)
            v = streams_meta[key]["video"]
            print(f"  {key:8s}: {path.name}  ({v['width']}x{v['height']} @ {v['fps']}fps, {streams_meta[key]['duration_s']:.1f}s)")

    # 1. Embedded 1 Hz Novatek GPS
    gps_rows = parse_novatek_gps(primary)
    duration_s = streams_meta[next(iter(streams_meta))]["duration_s"]
    n_seconds = len(gps_rows) if gps_rows else int(round(duration_s))
    print(f"  embedded GPS rows: {len(gps_rows)}")

    if not gps_rows:
        gps_rows = [
            {
                "t_s": float(i),
                "utc_iso": "",
                "gps_active": 0,
                "lat_deg": "",
                "lon_deg": "",
                "speed_mph": 0.0,
                "speed_ms": 0.0,
                "bearing_deg": "",
            }
            for i in range(n_seconds)
        ]
        lock_idx, ref_ll = None, None
    else:
        lock_idx, ref_ll = mark_stale_and_project(gps_rows)
        stale_count = sum(1 for r in gps_rows if r["gps_stale"])
        print(f"  GPS lock at t={lock_idx}s (stale pre-fix samples: {stale_count})")

    # 2. Audio levels (1 Hz RMS & peak dBFS)
    front_rms, front_pk = compute_audio_levels_1hz(trio.front, n_seconds) if trio.front else ([], [])
    int_rms, int_pk = compute_audio_levels_1hz(trio.interior, n_seconds) if trio.interior else ([], [])
    print(f"  audio envelopes computed: front={len(front_rms)}s, interior={len(int_rms)}s")

    # 3. Burned-in stamp OCR (voltage + speed cross-check)
    ocr_map: Dict[int, Tuple[Optional[float], Optional[float]]] = {}
    if not args.no_ocr and trio.front is not None:
        print("  running Front 4K stamp OCR (voltage_v, stamp_speed_mph)...")
        ocr_map = extract_front_stamp_ocr(trio.front, n_seconds, workers=args.ocr_workers)
        v_hits = sum(1 for v, _ in ocr_map.values() if v is not None)
        s_hits = sum(1 for _, s in ocr_map.values() if s is not None)
        print(f"  OCR hits: voltage={v_hits}/{n_seconds}, speed={s_hits}/{n_seconds}")

    # 4. Merge into canonical telemetry rows
    for i, r in enumerate(gps_rows):
        v_ocr, s_ocr = ocr_map.get(i, (None, None))
        r["voltage_v"] = v_ocr if v_ocr is not None else ""
        r["stamp_speed_mph"] = s_ocr if s_ocr is not None else ""
        r["audio_front_rms_db"] = (
            front_rms[i] if i < len(front_rms) and math.isfinite(front_rms[i]) else ""
        )
        r["audio_front_peak_db"] = (
            front_pk[i] if i < len(front_pk) and math.isfinite(front_pk[i]) else ""
        )
        r["audio_interior_rms_db"] = (
            int_rms[i] if i < len(int_rms) and math.isfinite(int_rms[i]) else ""
        )
        r["audio_interior_peak_db"] = (
            int_pk[i] if i < len(int_pk) and math.isfinite(int_pk[i]) else ""
        )

    csv_cols = list(COLUMN_SCHEMA.keys())
    csv_path = out_dir / "telemetry.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=csv_cols, lineterminator="\n")
        writer.writeheader()
        for r in gps_rows:
            writer.writerow({k: r.get(k, "") for k in csv_cols})

    events = detect_events(gps_rows, lock_idx)
    events_path = out_dir / "events.json"
    events_path.write_text(json.dumps(events, indent=2) + "\n", encoding="utf-8")

    # 5. Synchronized 3-row contact sheet
    sheet_path = out_dir / "contact_sheet.jpg"
    if not args.no_contact_sheet:
        picks: List[Tuple[str, float]] = [("START", 0.5)]
        if "parked_audio_peak" in events:
            t_pk = float(events["parked_audio_peak"]["t_s"])
            if 2.0 <= t_pk <= duration_s - 2.0:
                picks.append(("AUDIO PK", t_pk))
        if "gps_lock" in events:
            picks.append(("GPS LOCK", float(events["gps_lock"]["t_s"])))
        if "first_movement" in events:
            picks.append(("MOVE", float(events["first_movement"]["t_s"])))
        if "peak_speed" in events:
            picks.append(("PEAK SPD", float(events["peak_speed"]["t_s"])))
        picks.append(("END", max(0.0, duration_s - 2.0)))
        # Sort and drop near-duplicates (< 3 s apart)
        dedup: List[Tuple[str, float]] = []
        for lbl, sec in sorted(picks, key=lambda x: x[1]):
            if not dedup or sec - dedup[-1][1] >= 3.0:
                dedup.append((lbl, sec))
        build_contact_sheet(trio, dedup, sheet_path)
        print(f"  wrote contact sheet: {sheet_path} ({len(dedup)} columns)")

    # 6. Provenance manifest
    manifest = {
        "schema_version": SCHEMA_VERSION,
        "format": "sidecar_manifest_plus_csv",
        "trio_id": trio.trio_id,
        "camera_model": "VIOFO A329S (Novatek)",
        "camera_config_notes": {
            "dewarp_front": False,
            "interior_fisheye_mode": False,
            "interior_mirror": False,
            "rear_rotate": True,
        },
        "files": {
            "telemetry_csv": csv_path.name,
            "events_json": events_path.name,
            "contact_sheet": sheet_path.name if sheet_path.exists() else None,
        },
        "streams": streams_meta,
        "gps_origin": (
            {"lat_deg": ref_ll[0], "lon_deg": ref_ll[1], "lock_t_s": gps_rows[lock_idx]["t_s"]}
            if ref_ll is not None and lock_idx is not None
            else None
        ),
        "sample_count": len(gps_rows),
        "sample_rate_hz": 1.0,
        "columns": COLUMN_SCHEMA,
        "future_extension_columns": [
            "horizon_pitch_deg",
            "horizon_roll_deg",
            "steer_angle_deg",
            "shift_event",
            "obd_rpm",
            "obd_boost_psi",
            "obd_maf_gs",
            "obd_pedal_pct",
            "imu_ax_ms2",
            "imu_ay_ms2",
            "imu_az_ms2",
            "imu_gz_rads",
        ],
        "events_summary": events,
    }
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    print(f"  wrote manifest:  {manifest_path}")
    print(f"  wrote telemetry: {csv_path} ({len(gps_rows)} rows, {len(csv_cols)} cols)")
    print(f"  wrote events:    {events_path}")


if __name__ == "__main__":
    main()
