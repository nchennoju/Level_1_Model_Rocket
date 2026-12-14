"""Read-only OpenRocket project inventory. Never extract archives or run extensions."""

from dataclasses import dataclass
import hashlib
import gzip
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile

LIMIT = 16 * 1024 * 1024


def number(value):
    try:
        n = float(value)
        return n if math.isfinite(n) else None
    except (TypeError, ValueError, OverflowError):
        return None


@dataclass(frozen=True)
class Run:
    name: str
    motors: str
    status: str
    altitude: float | None
    apogee_time: float | None
    duration: float | None
    points: int
    site: tuple | None
    config: str | None = None


@dataclass(frozen=True)
class Design:
    name: str
    creator: str
    configs: dict[str, str]
    runs: list[Run]
    fingerprint: str
    xml: bytes


def read_design(path):
    path = Path(path)
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            files = [
                i for i in archive.infolist() if i.filename.lower() == "rocket.ork"
            ]
            if len(files) != 1 or files[0].file_size > LIMIT:
                raise ValueError("Expected one rocket.ork file up to 16 MiB.")
            with archive.open(files[0]) as stream:
                data = stream.read(LIMIT + 1)
    else:
        with path.open("rb") as f:
            opener = gzip.open if f.read(2) == b"\x1f\x8b" else open
        with opener(path, "rb") as stream:
            data = stream.read(LIMIT + 1)
    if (
        len(data) > LIMIT
        or b"\0" in data
        or b"<!DOCTYPE" in data.upper()
        or b"<!ENTITY" in data.upper()
    ):
        raise ValueError("Unsupported XML or project exceeds 16 MiB.")
    root = ET.fromstring(data.decode("utf-8-sig"))
    if root.tag != "openrocket" or root.find("rocket") is None:
        raise ValueError("Expected an OpenRocket project.")
    configs = {}
    for m in root.findall("rocket//motor"):
        key = m.get("configid")
        if key:
            configs.setdefault(key, []).append(
                m.findtext("designation") or "Unspecified"
            )
    labels = {}
    for entry in root.findall("rocket/motorconfiguration"):
        key = entry.get("configid")
        if key:
            labels[key] = entry.findtext("name") or ""
    choices = {}
    for key, names in configs.items():
        title = " + ".join(names)
        if labels.get(key) and labels[key] != title:
            title += " · " + labels[key]
        choices[key] = title
    runs = []
    for i, sim in enumerate(root.findall("simulations/simulation"), 1):
        config = sim.findtext("conditions/configid")
        result = sim.find("flightdata")
        fields = result.attrib if result is not None else {}
        lat, lon = (
            number(sim.findtext("conditions/launch" + key))
            for key in ("latitude", "longitude")
        )
        site = None
        if lat is not None and lon is not None and abs(lat) <= 90 and abs(lon) <= 180:
            site = lat, lon
        runs.append(
            Run(
                sim.findtext("name") or f"Simulation {i}",
                " + ".join(configs.get(config, [])) or "Unassigned",
                sim.get("status", "Unknown"),
                number(fields.get("maxaltitude")),
                number(fields.get("timetoapogee")),
                number(fields.get("flighttime")),
                len(sim.findall("flightdata//datapoint")),
                site,
                config,
            )
        )
    return Design(
        root.findtext("rocket/name") or path.stem,
        root.get("creator", "OpenRocket"),
        choices,
        runs,
        hashlib.sha256(data).hexdigest(),
        data,
    )


def read_project(path):
    design = read_design(path)
    return design.creator, design.runs
