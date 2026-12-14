"""Isolated OpenRocket 23.09 simulation worker. Input and output use local JSON."""

import json, sys, os, math
from recompute import serve, conditioned_run
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET
from project import read_design
from weather import environment

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / ".runtime"))


def simulate(req):
    import jpype as jp

    home = Path(os.getenv("OPENROCKET_HOME", r"C:\Program Files\OpenRocket"))
    jar = home / "OpenRocket.jar"
    if not jar.exists():
        raise ValueError(
            "Set OPENROCKET_HOME to the OpenRocket 23.09 installation folder."
        )
    env = environment(req["values"]) if req.get("values") else None
    design = read_design(req["path"])
    if design.fingerprint != req["fingerprint"]:
        raise ValueError("Design changed on disk. Reload the model to continue.")
    selected = req["index"]
    if selected is not None and not 0 <= selected < len(design.runs):
        raise ValueError("Unknown run settings.")
    key = req["config"]
    if key not in design.configs:
        raise ValueError("Unknown motor configuration. Reload the model.")
    xml = design.xml
    if b"<!" in xml.replace(b"<!--", b""):
        raise ValueError("Unsupported XML declarations in project")
    tree = ET.fromstring(xml)
    if any(
        x.tag.lower() in ("extension", "listener", "script", "simulationextension")
        for x in tree.iter()
    ):
        raise ValueError("Projects containing extensions or scripts are not run.")
    with TemporaryDirectory() as folder:
        copy = Path(folder) / "model.ork"
        copy.write_bytes(xml)
        jp.startJVM(
            str(home / "jre/bin/server/jvm.dll"),
            "-Djava.awt.headless=true",
            "--add-opens=java.base/java.lang=ALL-UNNAMED",
            classpath=[str(jar)],
        )

        def cls(name):
            return jp.JClass("net.sf.openrocket." + name)

        module = cls("startup.GuiModule")()
        cls("startup.Application").setInjector(
            jp.JClass("com.google.inject.Guice").createInjector(
                module, cls("plugin.PluginModule")()
            )
        )
        module.startLoader()
        loader = cls("file.GeneralRocketLoader")(jp.java.io.File(str(copy)))
        doc = loader.load()
        # The worker can be stopped at any time after startup.
        copy.unlink(missing_ok=True)
        types = cls("simulation.FlightDataType")
        rocket = doc.getRocket()
        config_id = cls("rocketcomponent.FlightConfigurationId")(key)
        if not rocket.containsFlightConfigurationID(config_id):
            raise ValueError("OpenRocket could not load this configuration.")
        if selected is None:
            s = cls("document.Simulation")(rocket)
        else:
            s = doc.getSimulation(selected)
            if str(s.getName()) != req["name"]:
                raise ValueError("Simulation order changed. Reload the model.")
        s.setFlightConfigurationId(config_id)
        if (
            not s.getFlightConfigurationId().equals(config_id)
            or not s.getActiveConfiguration().hasMotors()
        ):
            raise ValueError(
                "OpenRocket could not resolve the selected motor configuration."
            )
        if s.getSimulationExtensions().size():
            raise ValueError("Extensions unsupported.")
        options = s.getOptions()

        def run(sample=None):
            options.setRandomSeed(12345)
            updated = None
            if sample is None:
                s.simulate()
            else:
                updated = conditioned_run(jp, cls, s, sample)
            f = s.getSimulatedData()
            branch = f.getBranch(0)
            times = list(map(float, branch.get(types.TYPE_TIME)))
            heights = list(map(float, branch.get(types.TYPE_ALTITUDE)))
            if not times or len(times) != len(heights):
                raise ValueError("No valid altitude series")
            return dict(
                updated=updated,
                t=times,
                h=heights,
                x=list(map(float, branch.get(types.TYPE_POSITION_X))),
                y=list(map(float, branch.get(types.TYPE_POSITION_Y))),
                events=[
                    [
                        float(event.getTime()),
                        str(event.getType().name()),
                        str(event.getSource().getName()) if event.getSource() else "",
                    ]
                    for event in branch.getEvents()
                    if str(event.getType().name())
                    in (
                        "LAUNCH",
                        "LIFTOFF",
                        "BURNOUT",
                        "APOGEE",
                        "RECOVERY_DEVICE_DEPLOYMENT",
                        "GROUND_HIT",
                        "SIMULATION_END",
                    )
                ],
                peak=float(f.getMaxAltitude()),
                apogee=float(f.getTimeToApogee()),
                duration=float(f.getFlightTime()),
                warnings=[str(x) for x in f.getWarningSet()],
            )

        streaming = req.get("stream", False)
        reference = None if streaming else run()
        if env is None:
            if streaming:
                return serve(run)
            return dict(
                reference=reference,
                forecast=None,
                config=key,
                loadWarnings=[str(x) for x in loader.getWarnings()],
            )
        options.setLaunchLatitude(float(req["site"][0]))
        options.setLaunchLongitude(float(req["site"][1]))
        elevation = req["elevation"]
        if not isinstance(elevation, (float, int)) or not math.isfinite(elevation):
            raise ValueError("Weather response lacks a valid grid elevation.")
        options.setLaunchAltitude(float(elevation))
        options.setISAAtmosphere(False)
        options.setLaunchTemperature(env["kelvin"])
        options.setLaunchPressure(env["pressure"])
        options.setWindSpeedAverage(float(env["speed"]))
        # Provider gives a bearing FROM. This engine stores the wind vector heading.
        options.setWindDirection(math.radians((env["direction"] + 180) % 360))
        if streaming:
            return serve(run)
        forecast = run()
        return dict(
            reference=reference,
            forecast=forecast,
            config=key,
            loadWarnings=[str(x) for x in loader.getWarnings()],
        )


if __name__ == "__main__":
    try:
        data = simulate(json.loads(sys.stdin.buffer.readline()))
        encoded = json.dumps(data, allow_nan=False)
    except Exception as exc:
        encoded = json.dumps(dict(error=str(exc)[:500] or type(exc).__name__))
    print("@@RESULT@@" + encoded, flush=True)
