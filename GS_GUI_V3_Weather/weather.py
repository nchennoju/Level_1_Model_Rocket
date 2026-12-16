"""Validated current and hourly model weather, including legacy offline snapshots."""

from datetime import datetime, timezone
import json
import math
from urllib.parse import urlencode

LEVELS = (1000, 975, 950, 925, 900, 850, 800, 700)
SURFACE = (
    "temperature_2m",
    "relative_humidity_2m",
    "surface_pressure",
    "wind_speed_10m",
    "wind_direction_10m",
)
LIVE = SURFACE + ("dew_point_2m",)
PROFILE = ("geopotential_height", "wind_speed", "wind_direction")
FIELDS = SURFACE + tuple(f"{key}_{h}hPa" for h in LEVELS for key in PROFILE)


HEIGHTS = (80, 120, 180)
EXTRA = {
    **{f"{key}_{height}m": unit for height in HEIGHTS
       for key, unit in (("wind_speed", "m/s"), ("wind_direction", "°"))},
    **{f"{key}_{p}hPa": unit for p in LEVELS
       for key, unit in (("temperature", "°C"), ("relative_humidity", "%"))},
}


def url(lat, lon):
    return "https://api.open-meteo.com/v1/forecast?" + urlencode(
        {
            "latitude": lat,
            "longitude": lon,
            "timezone": "GMT",
            "forecast_hours": 24,
            "current": ",".join(LIVE),
            "hourly": ",".join(FIELDS + ("dew_point_2m",) + tuple(EXTRA)),
            "wind_speed_unit": "ms",
            "temperature_unit": "celsius",
        }
    )


def validate(snapshot):
    if not isinstance(snapshot, dict) or snapshot.get("schema") != 1:
        raise ValueError("Expected a V3 weather snapshot.")
    lat, lon = snapshot["site"]
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("Invalid weather coordinates.")
    stamp = datetime.fromisoformat(snapshot["retrieved"])
    if stamp.utcoffset() != timezone.utc.utcoffset(None):
        raise ValueError("Expected UTC retrieval time.")
    d = snapshot["data"]
    if d.get("error"):
        raise ValueError(d.get("reason", "Forecast unavailable."))
    hours = d["hourly"]
    times = hours["time"]
    if (
        not isinstance(times, list)
        or not 1 <= len(times) <= 24
        or d.get("utc_offset_seconds") != 0
    ):
        raise ValueError("Expected 1–24 hourly UTC forecasts.")
    for t in times:
        datetime.strptime(t, "%Y-%m-%dT%H:%M")
    if times != sorted(set(times)):
        raise ValueError("Forecast times must be strictly increasing.")
    units = d["hourly_units"]
    elevation = d.get("elevation")
    if elevation is not None and (
        type(elevation) not in (int, float) or not math.isfinite(elevation)
    ):
        raise ValueError("Invalid grid elevation")
    for key in FIELDS + tuple(k for k in EXTRA if k in hours):
        series = hours[key]
        unit = (
            "m/s"
            if key.startswith("wind_speed")
            else "°"
            if key.startswith("wind_direction")
            else "m"
            if key.startswith("geopotential_height")
            else "°C"
            if key == SURFACE[0]
            else "%"
            if key == SURFACE[1]
            else "hPa"
        )
        if (
            units.get(key) != EXTRA.get(key, unit)
            or not isinstance(series, list)
            or len(series) != len(times)
        ):
            raise ValueError("Unexpected unit or missing data for " + key)
        if not all(
            x is None or type(x) in (float, int) and math.isfinite(x) for x in series
        ):
            raise ValueError("Invalid weather value for " + key)
    extra = "dew_point_2m"
    if extra in hours and (
        units.get(extra) != "°C"
        or not isinstance(hours[extra], list)
        or len(hours[extra]) != len(times)
        or not all(
            v is None or type(v) in (int, float) and math.isfinite(v)
            for v in hours[extra]
        )
    ):
        raise ValueError("Bad hourly dew point")
    if "current" in d:
        now = d["current"]
        datetime.strptime(now["time"], "%Y-%m-%dT%H:%M")
        for k, u in zip(LIVE, ("°C", "%", "hPa", "m/s", "°", "°C")):
            value = now[k]
            if (
                d["current_units"].get(k) != u
                or value is not None
                and (type(value) not in (float, int) or not math.isfinite(value))
            ):
                raise ValueError("Bad current " + k)
    return snapshot


def parse(raw, site=None):
    if len(raw) > 2_000_000:
        raise ValueError("Weather file too large.")
    data = json.loads(raw)
    if site is not None:
        data = dict(
            schema=1,
            site=site,
            retrieved=datetime.now(timezone.utc).isoformat(timespec="seconds"),
            data=data,
        )
    return validate(data)


def profile(snapshot, i):
    d = snapshot["data"]
    hourly = d["hourly"]
    elevation = d.get("elevation")
    rows = []
    for h in LEVELS:
        z, speed, direction = (hourly[f"{key}_{h}hPa"][i] for key in PROFILE)
        if z is not None and isinstance(elevation, (int, float)) and z < elevation:
            continue
        rows.append((h, z, speed, direction))
    return rows


def layers(snapshot, index):
    """Return display rows and ascending wind knots in metres above the grid."""
    d = snapshot["data"]
    hourly = d["hourly"]
    i = max(0, index)
    ground = d.get("elevation")
    rows = []
    winds = {}

    def field(key):
        return hourly[key][i] if key in hourly else None

    def add(source, agl, msl, speed, bearing, temp=None, rh=None):
        if speed == 0 and bearing is None:
            bearing = 0
        valid = (agl is not None and agl >= 10 and speed is not None
                 and 0 <= speed <= 150 and bearing is not None and 0 <= bearing <= 360)
        if valid:
            # Prefer fixed-height forecasts where the two grids coincide.
            winds[agl] = (speed, bearing % 360)
        rows.append((source, agl, msl, temp, rh, speed, bearing))

    for p, msl, speed, bearing in profile(snapshot, i):
        agl = msl - ground if ground is not None and msl is not None else None
        add(f"{p} hPa", agl, msl, speed, bearing, field(f"temperature_{p}hPa"),
            field(f"relative_humidity_{p}hPa"))
    for height in HEIGHTS:
        if f"wind_speed_{height}m" in hourly:
            add(f"{height} m", height, ground + height if ground is not None else None,
                field(f"wind_speed_{height}m"), field(f"wind_direction_{height}m"))
    surface = selection(snapshot, index)
    add("10 m", 10, ground + 10 if ground is not None else None,
        surface["wind_speed_10m"], surface["wind_direction_10m"])
    rows.sort(key=lambda r: r[1] if r[1] is not None else -1, reverse=True)
    return rows, [[z, *winds[z]] for z in sorted(winds)]


def selection(snapshot, index):
    """Index -1 is the provider's current estimate. Keep forecasts separate."""
    d = snapshot["data"]
    values = (
        d["current"]
        if index == -1
        else {k: v[index] for k, v in d["hourly"].items() if k in LIVE + ("time",)}
    )
    return {k: values.get(k) for k in LIVE + ("time",)}


def environment(values):
    t, rh, p, speed, direction, dew = (values.get(k) for k in LIVE)
    for name, value, lo, hi in [
        ("temperature", t, -90, 65),
        ("surface pressure", p, 300, 1100),
        ("wind", speed, 0, 150),
    ]:
        if value is None or not lo <= value <= hi:
            raise ValueError("Missing or invalid " + name)
    if not speed and direction is None:
        direction = 0
    if direction is None or not 0 <= direction <= 360:
        raise ValueError("Missing or invalid wind direction")
    if rh is not None and not 0 <= rh <= 100:
        raise ValueError("Invalid relative humidity")
    if dew is not None and not -120 <= dew <= t + 1:
        raise ValueError("Invalid dew point")
    if rh is None and dew is None:
        raise ValueError("Missing both dew point and relative humidity")

    def saturation(c):
        return 6.112 * math.exp(17.67 * c / (c + 243.5))

    # Dew point and RH describe the same vapor. Never apply two corrections.
    vapor = saturation(min(t, dew)) if dew is not None else saturation(t) * rh / 100
    virtual = (273.15 + t) / (1 - (1 - 287.05 / 461.5) * vapor / p)
    return dict(
        pressure=p * 100,
        kelvin=virtual,
        density=p * 100 / (287.05 * virtual),
        moisture="dew point" if dew is not None else "RH",
        speed=speed,
        direction=direction,
    )
