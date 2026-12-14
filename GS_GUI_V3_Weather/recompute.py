"""Optional repeated OpenRocket runs, isolated from Qt and serial input."""

import json
import sys


def conditioned_run(jp, cls, simulation, sample):
    coordinate = cls("util.Coordinate")
    listener = cls("simulation.listeners.SimulationListener")
    applied = []

    def update(state):
        t = state.getSimulationTime()
        if applied or t < sample["t"]:
            return True
        if sample["recovery"] and not state.getDeployedRecoveryDevices().size():
            raise ValueError("Recovery state differs from model")
        p, v = state.getRocketPosition(), state.getRocketVelocity()
        dt = t - sample["t"]

        def component(key, default):
            return default if sample.get(key) is None else sample[key]

        vx, vy, vz = component("vx", v.x), component("vy", v.y), component("vz", v.z)
        x, y = component("x", p.x), component("y", p.y)
        state.setRocketPosition(
            coordinate(x + dt * vx, y + dt * vy, sample["h"] + dt * vz)
        )
        state.setRocketVelocity(coordinate(vx, vy, vz))
        applied.append(t)
        return True

    proxy = jp.JProxy(
        listener,
        dict={
            "preStep": update,
            "postStep": lambda *_: None,
            "clone": lambda: proxy,
            "isSystemListener": lambda: True,
            "startSimulation": lambda *_: None,
            "endSimulation": lambda *_: None,
        },
    )
    simulation.simulate(jp.JArray(listener)([proxy]))
    if not applied:
        raise ValueError("Outside simulation range")
    return applied[0]


def serve(run):
    for line in sys.stdin.buffer:
        try:
            sample = json.loads(line)
            result = run(sample)
            start = next(i for i, t in enumerate(result["t"]) if t > result["updated"])
            frame = {key: result[key][start:] for key in ("t", "h", "x", "y")}
            frame["sample"] = sample["t"]
            data = json.dumps(frame, allow_nan=False)
        except Exception as exc:  # noqa: BLE001 - isolate Java exceptions per update
            data = json.dumps({"error": str(exc)[:160] or type(exc).__name__})
        print("@@FRAME@@" + data, flush=True)
    return {}
