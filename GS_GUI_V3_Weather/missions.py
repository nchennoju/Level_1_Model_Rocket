"""Portable, immutable V3 snapshots. The local directory is the library."""

from datetime import datetime, timezone
import hashlib
import math
import json
import os
from pathlib import Path
import tempfile
from uuid import uuid4
from zipfile import ZIP_DEFLATED, ZipFile
from project import read_design, LIMIT
from streaming import read_session, validate
import weather

SCHEMA = "v3-mission-1"
MAX_DATA = 128 * 1024 * 1024
LIMITS = {
    "manifest.json": 65536,
    "rocket.ork": LIMIT,
    "weather.json": 2000000,
    "results.json": MAX_DATA,
    "session.json": MAX_DATA,
}


def directory():
    base = Path(os.environ.get("LOCALAPPDATA") or Path.home() / ".local/share")
    return base / "Mission Control V3" / "Flights"


def encoded(value):
    return json.dumps(
        value, ensure_ascii=False, allow_nan=False, separators=(",", ":")
    ).encode()


def read_member(z, name):
    if z.getinfo(name).file_size > LIMITS[name]:
        raise ValueError(f"{name} exceeds the size limit")
    return z.read(name)


def header(z):
    m = json.loads(read_member(z, "manifest.json"))
    if m.get("schema") != SCHEMA:
        raise ValueError("Unsupported mission version")
    for key in ("name", "saved", "source", "model", "motor", "notes", "id"):
        if not isinstance(m[key], str):
            raise ValueError("Invalid mission metadata")
    datetime.fromisoformat(m["saved"])
    if not m["name"].strip() or not isinstance(m["count"], int):
        raise ValueError("Invalid library entry")
    for key in ("duration", "peak"):
        if m[key] is not None and not math.isfinite(m[key]):
            raise ValueError("Invalid statistics")
    if not isinstance(m["hashes"], dict):
        raise ValueError("Missing hashes")
    for t, h in m.get("preview", []):
        if not math.isfinite(t) or not math.isfinite(h):
            raise ValueError("Invalid flight preview")
    return m


def catalog(folder):
    entries = []
    skipped = 0
    for path in folder.glob("*.mission"):
        try:
            with ZipFile(path) as z:
                entries.append((path, header(z)))
        except Exception:
            skipped += 1
    return sorted(entries, key=lambda item: item[1]["saved"], reverse=True), skipped


def check_view(v):
    from instruments_sim import profile

    profile(v.get('sensors'))
    for key in ("altitude_mode", "attitude_mode", "sim_attitude_mode"):
        mode = v.get(key, 0)
        if type(mode) is not int or mode not in (0, 1, 2):
            raise ValueError("Invalid display mode")
    for key, hi in {
        "map": 1,
        "liveMap": 1,
        "channel": 3,
        "speed": 3,
        "simSpeed": 3,
        "angle": 180,
        "liveAngle": 180,
        "history": 60,
        "ahead": 300,
        "wind": 30,
        "gust": 30,
        "tolerance": 50,
    }.items():
        lo = (
            -180
            if key in ("angle", "liveAngle")
            else 1
            if key in ("history", "ahead")
            else 0
        )
        if not lo <= v[key] <= hi:
            raise ValueError("Unsupported display settings")
    for key in ("plan", "correct", "landing", "mc"):
        if type(v[key]) is not bool:
            raise ValueError("Invalid view flags")


def unpack(path):
    with ZipFile(path) as z:
        names = z.namelist()
        if len(names) != len(set(names)) or not set(names) <= LIMITS.keys():
            raise ValueError("Unexpected mission contents")
        meta = header(z)
        files = {k: read_member(z, k) for k in names if k != "manifest.json"}
    if {k: hashlib.sha256(v).hexdigest() for k, v in files.items()} != meta["hashes"]:
        raise ValueError("Mission contents have changed")
    check_view(meta["view"])
    plan = meta["plan"]
    snapshot = result = session = None
    if "weather.json" in files:
        snapshot = weather.parse(files["weather.json"])
    if plan:
        if (
            not isinstance(plan["file"], str)
            or not plan["file"]
            or not isinstance(plan.get("rod"), (dict, type(None)))
            or "rod" not in plan
        ):
            raise ValueError("Invalid plan fields")
        design = read_design(path)
        index = plan["index"]
        if (
            design.fingerprint != plan["fingerprint"]
            or plan["config"] not in design.configs
        ):
            raise ValueError("Model or motor mismatch")
        if index is not None and (
            type(index) != int or not 0 <= index < len(design.runs)
        ):
            raise ValueError("Invalid run settings")
        if type(plan["compare"]) is not bool or plan["compare"] and snapshot is None:
            raise ValueError("Missing weather settings")
        if snapshot:
            i = plan["hour"]
            if (
                not isinstance(i, int)
                or i < -1
                or i >= len(snapshot["data"]["hourly"]["time"])
                or (i == -1 and not snapshot["data"].get("current"))
            ):
                raise ValueError("Unknown forecast time")
            weather.selection(snapshot, i)
        rod = plan.get("rod")
        if rod is not None and not (
            30 <= rod["elevation"] <= 90 and 0 <= rod["heading"] < 360
        ):
            raise ValueError("Invalid orientation")
        if len(plan["site"]) != 2 or not all(
            isinstance(s, str) and len(s) < 80 for s in plan["site"]
        ):
            raise ValueError("Invalid site fields")
        if "results.json" in files:
            result = json.loads(files["results.json"])
            if (
                result["config"] != plan["config"]
                or bool(result["forecast"]) != plan["compare"]
            ):
                raise ValueError("Results do not match plan")
            if not result["reference"] or not isinstance(
                result.get("loadWarnings"), list
            ):
                raise ValueError("Incomplete result")
            for curve in [result["reference"], result["forecast"]]:
                if curve:
                    validate(curve)
                    if not isinstance(curve.get("warnings"), list) or not all(
                        isinstance(v, str)
                        for v in result["loadWarnings"] + curve["warnings"]
                    ):
                        raise ValueError("Invalid result warnings")
                    if curve.get("rod"):
                        r = curve["rod"]
                        if not (
                            0 <= r["elevation"] <= 90
                            and 0 <= r["heading"] <= 360
                            and type(r["into_wind"]) is bool
                        ):
                            raise ValueError("Invalid result orientation")
                    if (
                        not all(
                            0 <= curve[k] < 1e8 for k in ("peak", "duration", "apogee")
                        )
                        or curve["t"][-1] > 2_000_000
                    ):
                        raise ValueError("Invalid result summary")
    if "session.json" in files:
        session = read_session(json.loads(files["session.json"]))
        ref, rows = session
        if (
            len(rows) != meta["count"]
            or plan
            and ref.get("model_hash") not in (None, plan["fingerprint"])
        ):
            raise ValueError("Recording does not match mission")
    elif not plan or meta["count"]:
        raise ValueError("Missing recording or design")
    return meta, snapshot, result, session


def save(folder, name, notes, view, context=None, session=None):
    if not name.strip():
        raise ValueError("Enter a mission name.")
    folder.mkdir(parents=True, exist_ok=True)
    uid = uuid4().hex
    meta = dict(
        schema=SCHEMA,
        id=uid,
        saved=datetime.now(timezone.utc).isoformat(),
        name=name.strip(),
        notes=notes,
        view=view,
        plan=None,
        source="Plan",
        model="—",
        motor="—",
        count=0,
        duration=None,
        peak=None,
    )

    def preview(n, point):
        return [
            point(round(i * (n - 1) / max(1, min(n, 200) - 1)))
            for i in range(min(n, 200))
        ]

    files = {}
    if context:
        plan, design, snapshot, result = context
        meta.update(plan=plan, model=plan["file"], motor=design.configs[plan["config"]])
        files["rocket.ork"] = design.xml
        if snapshot:
            files["weather.json"] = encoded(snapshot)
        if result:
            files["results.json"] = encoded(result)
            curve = result["forecast"] or result["reference"]
            meta["preview"] = preview(
                len(curve["t"]), lambda i: [curve["t"][i], curve["h"][i]]
            )
            meta.update(peak=curve["peak"], duration=curve["duration"])
    if session:
        rows = session["samples"]
        if not rows:
            raise ValueError("No telemetry to archive.")
        meta.update(
            source=session["source"],
            count=len(rows),
            duration=rows[-1]["ts"] - rows[0]["ts"],
            peak=max(r["alt_m"] for r in rows),
        )
        meta["preview"] = preview(
            len(rows), lambda i: [rows[i]["ts"] - rows[0]["ts"], rows[i]["alt_m"]]
        )
        files["session.json"] = encoded(session)
    meta["hashes"] = {k: hashlib.sha256(v).hexdigest() for k, v in files.items()}
    files["manifest.json"] = encoded(meta)
    for k, v in files.items():
        if len(v) > LIMITS[k]:
            raise ValueError(f"{k} exceeds the mission size limit")
    path = folder / (uid + ".mission")
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        draft = Path(tmp) / "snapshot.mission"
        with ZipFile(draft, "w", ZIP_DEFLATED, compresslevel=3) as z:
            for k, v in files.items():
                z.writestr(k, v)
        unpack(draft)
        os.replace(draft, path)
    return path


def transfer(source, target):
    """Validate the copy before publishing it. Never extract archive paths."""
    import shutil

    if source.stat().st_size > sum(LIMITS.values()) + 1024 * 1024:
        raise ValueError("Mission file too large")
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        draft = Path(tmp) / "snapshot.mission"
        shutil.copyfile(source, draft)
        unpack(draft)
        os.replace(draft, target)
