"""Telemetry data for the independent V2 viewer."""
import csv
import math
import random
from dataclasses import dataclass, replace
from typing import Optional

import numpy as np

DEFAULT_SIM_HZ = 20

@dataclass
class TelemetryPacket:
    ts: float
    roll: float
    pitch: float
    yaw: float
    alt_m: float
    spd_mps: float
    lat: float
    lon: float
    rssi_dbm: float
    rate_hz: float = 0.0
    server_rx_ts: float = 0.0
    # Only the built-in demo supplies a timeline. Never inferred from input data.
    demo_time: Optional[float] = None


class DisplayFilter:
    """Time-based display easing. Never modify incoming measurements."""
    levels = {'Off': 0., 'Light': .06, 'Balanced': .15, 'Strong': .32}

    def __init__(self):
        self.previous = None

    def apply(self, packet, level):
        prev = self.previous
        tau = self.levels[level]
        dt = packet.ts - prev.ts if prev else 0
        if not tau or not 0 < dt <= 1.5:
            self.previous = packet
            return packet
        weight = -math.expm1(-dt / tau)
        values = {}
        for name in ('alt_m', 'spd_mps', 'lat', 'lon', 'roll', 'pitch', 'yaw', 'rssi_dbm', 'rate_hz'):
            old, new = getattr(prev, name), getattr(packet, name)
            if not math.isfinite(old) or not math.isfinite(new):
                continue
            delta = new - old
            if name in ('roll', 'yaw', 'lon'):
                delta = (delta + 180) % 360 - 180
            value = old + weight * delta
            if name == 'yaw':
                value %= 360
            elif name in ('roll', 'lon'):
                value = (value + 180) % 360 - 180
            values[name] = value
        self.previous = replace(packet, **values)
        return self.previous


class SimulatorSource:
    duration = 24.0

    @classmethod
    def frame(cls, t):
        """Fixed animation timeline: elapsed seconds, longitude, latitude, height, speed."""
        t = min(cls.duration, max(0.0, t))
        height = 4.905 * t * (cls.duration - t)
        speed = math.hypot(25.0, 9.81 * (cls.duration / 2 - t)) if t < cls.duration else 0.0
        return t, -80.544 + 0.00613 * t / cls.duration, 28.485, height, speed

    @classmethod
    def remaining(cls, t):
        if t is None or t >= cls.duration:
            return []
        end = min(t + 20.0, cls.duration)
        return [cls.frame(u) for u in np.linspace(t, end, math.ceil((end-t)*4)+1)]

    def __init__(self, noise=1.0, *, gusts=True,
                 max_mph=20, drag=True, seed=None, staged=False):
        self.staged = staged
        self.drag = drag
        self.bursts = []
        # Random animation cues, independent of the sensor noise stream.
        cues = random.Random(seed)
        if gusts and max_mph > 0:
            for start in (1, 6, 11, 16, 20):
                self.bursts.append((start + cues.uniform(0, .8), cues.uniform(2, 3.2),
                                    cues.uniform(0, max_mph), cues.choice((-1, 1))))
        self.noise = noise
        self.rng = random.Random(1407)

    def gust(self, t):
        for start, duration, strength, side in self.bursts:
            phase = (t - start) / duration
            if 0 < phase < 1:
                return side * strength * math.sin(math.pi * phase)**2
        return 0.0

    # Illustration keyframes for the fixed demo, independent of projects and sensors.
    # Columns: animation time, east offset, reference height, alternate height,
    # speed display, pitch display. No physical model or live phase detection.
    storyboard = np.array([
        [0,  0,   0,   0,  0, 86],
        [1,  3,  12,   9, 20, 85],
        [2, 12,  48,  43, 51, 84],
        [3, 27, 117, 108, 85, 82],
        [4, 48, 215, 197,110, 78],
        [5, 72, 311, 280, 88, 74],
        [6, 96, 384, 339, 63, 68],
        [7,120, 431, 374, 41, 57],
        [8,144, 454, 392, 23, 31],
        [9,168, 461, 398, 18,  0],
        [10,190,450, 384, 26,-30],
        [11,211,410, 348, 50,-56],
        [12,230,350, 293, 68,-68],
        [12.5,235,330,276, 30,-32],
        [13,239,316,266, 25,  6],
        [16,267,230,194, 24,  8],
        [20,301,115, 97, 24, -6],
        [23.9,338,3,   2, 24,  4],
        [24,339,  0,   0,  0,  4],
    ])

    @staticmethod
    def phase_label(t):
        if t <= 0:
            return 'PRELAUNCH'
        return 'BOOST' if t < 4 else 'COAST' if t < 12 else 'PARACHUTE' if t < 24 else 'LANDED'

    def illustration(self, elapsed, reference=False):
        t = min(24.,max(0.,elapsed))
        x,base,alt,speed = [np.interp(t,self.storyboard[:,0],self.storyboard[:,i])
                            for i in range(1,5)]
        pulse = 0 if reference else self.gust(t)/40
        if reference or not self.drag:
            alt = base
        lat = 28.485 + pulse*.00085
        return t,-80.544+x*.00001,lat,alt*(1+.09*pulse),speed

    def scene(self, elapsed):
        """Stylized animation offsets for the fixed 24-second demo only."""
        if self.staged:
            return self.illustration(elapsed)
        t, lon, lat, alt, spd = self.frame(elapsed)
        phase = t / self.duration
        if self.drag:
            alt *= .86 - .23 * phase
            lon -= .0014 * phase**2
            spd *= 1 - .35 * phase
        pulse = self.gust(t) / 40
        lat += .00085 * pulse
        alt *= 1 + .09 * pulse
        return t, lon, lat, alt, spd

    def measurement(self, elapsed):
        t, lon, lat, alt, spd = self.scene(elapsed)
        pulse = self.gust(t) / 40
        # Illustrative, independent one-sigma errors. Freeze after touchdown.
        scale = self.noise if 0 < t < self.duration else 0
        def error(sigma):
            return self.rng.gauss(0, sigma * scale)
        pitch = (np.interp(t,self.storyboard[:,0],self.storyboard[:,5]) if self.staged
                 else math.degrees(math.atan2(9.81 * (self.duration / 2 - t), 25)))
        return TelemetryPacket(
            ts=t, rate_hz=DEFAULT_SIM_HZ, demo_time=t,
            roll=16*pulse + error(.6), pitch=pitch + error(.6),
            yaw=90.0 + 12*pulse + error(1), alt_m=alt + error(3), spd_mps=spd + error(.5),
            lat=lat + error(.000009), lon=lon + error(.0000102),
            rssi_dbm=-55 - 10 * math.log10(1 + 0.2 * t) + error(1))


CHANNELS = {
    'alt_m': ('Altitude', 'm'), 'spd_mps': ('Speed', 'm/s'),
    'roll': ('Roll', '°'), 'pitch': ('Pitch', '°'), 'yaw': ('Yaw', '°'),
    'lat': ('Latitude', '°'), 'lon': ('Longitude', '°'),
    'rssi_dbm': ('Signal', 'dBm'), 'rate_hz': ('Packet rate', 'Hz')
}


def decode(row, timestamp=None):
    """Read the V1 serial and CSV schemas. Never accept simulator flags."""
    def value(name, *aliases, default=math.nan):
        for key in (name, *aliases):
            if row.get(key) not in (None, ''):
                return float(row[key])
        return default
    ts = timestamp if timestamp is not None else value('ts', 'time')
    if not math.isfinite(ts):
        raise ValueError('A numeric ts column in seconds is required')
    speed = value('spd_mps')
    if math.isnan(speed) and 'N' in row and 'E' in row:
        speed = math.hypot(value('N'), value('E'))
    return TelemetryPacket(ts, value('roll_raw','roll'), value('pitch_raw','pitch'),
                           value('yaw_raw','yaw','yawNav'), value('alt_m_raw','alt_m','alt_rel_m'),
                           speed, value('lat'), value('lon'), value('rssi_dbm'), value('rate_hz'))


def read_run(path):
    with open(path, encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        if not set(reader.fieldnames or ()).intersection([*CHANNELS, 'alt_m_raw','alt_rel_m','pitch_raw','roll_raw','yaw_raw']):
            raise ValueError('Select a dashboard CSV. For an OpenRocket export use the separate replay window.')
        rows = [decode(row) for row in reader]
    if len(rows) < 2 or any(a.ts>b.ts for a,b in zip(rows,rows[1:])) or rows[0].ts==rows[-1].ts:
        raise ValueError('Expected two or more samples with increasing timestamps')
    return rows


def export_run(path, rows):
    with open(path, 'w', newline='', encoding='utf8') as f:
        out = csv.writer(f)
        out.writerow(['ts', *CHANNELS])
        for row in rows:
            out.writerow([row.ts]+[getattr(row,k) for k in CHANNELS])


def demo_run(settings):
    sim = SimulatorSource(**settings)
    sim.samples = [sim.measurement(i/DEFAULT_SIM_HZ)
                 for i in range(int(sim.duration*DEFAULT_SIM_HZ)+1)]
    return sim, sim.samples


def smooth(rows, level):
    filt = DisplayFilter()
    return [filt.apply(row, level) for row in rows]


def demo_overlay(sim, index, order, history, *, scene_seconds=3.):
    """Only the synthetic 24 s timeline. Never consumes a recording or serial data."""
    if not sim:
        return [], []
    t = sim.samples[index].ts
    if sim.staged:
        # Two differently colored previews of prerecorded animation paths only.
        def preview(seconds, reference):
            stop = min(t + seconds, sim.duration)
            if stop <= t:
                return []
            frames = np.linspace(t,stop,max(2,round((stop-t)*10)+1))
            return [sim.illustration(u,reference) for u in frames]
        return preview(20,True), preview(scene_seconds,False)
    yellow = sim.remaining(t)
    if not order or not yellow or t < .5:
        return yellow, []
    subset = sim.samples[max(0,index-history*DEFAULT_SIM_HZ):index+1]
    curve = np.polynomial.Polynomial.fit([r.ts for r in subset],[r.alt_m for r in subset],order)
    if order == 1:
        curve += subset[-1].alt_m - curve(t)
    lat = sim.scene(t)[2]
    pink = [(u,sim.scene(u)[1],lat,max(0.,float(curve(u)))) for u in np.linspace(t,min(t+3,sim.duration),31)]
    return yellow, pink
