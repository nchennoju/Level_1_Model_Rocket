# Mission Control V3 Weather

Launch **Launch V3 Weather.cmd** on Windows. This sibling of V3 uses its own source, keeps the project read-only and opens ../Bounty.ork by default. The launcher prefers a local .venv and otherwise borrows the V2 Python interpreter. The local .runtime directory contains the bridge for that interpreter and is ignored by Git. The worker supports OpenRocket 23.09 and 24.12. It checks `C:\Program Files\OpenRocket` by default. For a custom installation set OPENROCKET_HOME to the root folder containing the jar and Java runtime folders. For example, in Command Prompt:

```cmd
set "OPENROCKET_HOME=C:\Program Files\OpenRocket"
"Launch V3 Weather.cmd"
```

The worker prefers jar/OpenRocket-24.12.jar over OpenRocket.jar. Keep the original filenames. If the installer does not bundle Java in jre, runtime or jdk, set JAVA_HOME to a 64-bit Java 17 folder containing bin/server/jvm.dll. Test coverage includes the standalone 24.12 release JAR on Java 17 and the 23.09 Windows installation.

## Workflow

1. Save the design in OpenRocket with one or more assigned motor configurations. Use **Open .ork model** or drop the file onto the window. **Reload .ork** reads edits saved in OpenRocket. The file stays read-only.
2. In **Flight simulator**, choose **Motor** and **Run settings** independently. The motor list comes from the design. To add choices, save additional configurations in OpenRocket and reload. Choosing a row in **Saved simulations** selects its original pairing. With no saved runs, use **OpenRocket defaults**. Simulation extensions are unsupported.
3. Leave **Compare weather** off for a local run without internet. Click **Run simulation** if automatic recomputation is off. The console runs the installed OpenRocket engine locally and displays a fresh result.

## Optional weather comparison

1. On Site weather enter decimal coordinates, select Project site or use the OS location service. Check the coordinates before Fetch weather. Project defaults may refer to a different place. Only weather coordinates and request parameters go to [Open-Meteo](https://open-meteo.com/en/docs). The rocket file stays local.
2. Select Current or one of the 24 hourly UTC values. Current conditions are gridded estimates. Refresh every 15 min is optional and stops on coordinate edits or offline import. If a request fails the console retains the previous retrieval time and reports the failure. Snapshots contain coordinates and weather. Keep them private. Legacy V3 snapshots can supply hourly-only data.
3. Enable **Compare weather** in **Flight simulator** to compute a fresh pair of runs. Recompute on change runs when this tab is active and inputs change, including refresh. Otherwise click Run comparison. Use the slider and Play at 1×, 2×, 5× or 10×. Cancel stops the worker. A changed site clears the old result.

## Interpretation

Yellow is a fresh run with the project conditions. Dashed pink is the selected site and weather run. Both use the same seed. A newly simulated baseline can differ from saved values produced with another engine or seed. Peak change includes differences in site coordinates and grid elevation. Plotting uses the first simulation branch. The Live overlay tab keeps a separate copy of the selected result for each session. V2 is unchanged.

The weather run takes surface pressure, temperature and 10 m wind speed and direction. The engine retains the project turbulence settings. The pressure-level profile is for viewing only. Dew point supplies vapor pressure with relative humidity as the fallback. Using virtual temperature approximates moist-air density in the dry-air engine, with no second humidity adjustment. Grid elevation, local wind variations and rapidly changing weather introduce uncertainty. One simulation is not a forecast confidence interval or launch authorization. Check the source and valid time. The UI reports OpenRocket warnings separately for both runs.

## Live overlay

Run Flight simulator first. If Compare weather is enabled, the weather run becomes the overlay reference. Changes to the simulator affect new sessions only.

- **Rehearse** plays delayed, noisy synthetic packets made from the reference. This exercises the interface and is not independent validation.
- **Open CSV / session** accepts CSV or a local JSON session. The first row is T+0. Trim pre-roll in CSV before importing. Pause, seek or use 1× through 10× playback. Seeking backward rebuilds history.
- **Scan** lists serial ports. **Connect** listens for newline-delimited JSON at 115200 baud. The first valid packet starts the session. **Mark T+0** discards pre-roll and resets the origin. **Stop** disconnects. Save before replacing a session.
- **Save session** writes the reference, normalized samples received so far, estimate settings and returned simulation frames. Files can include GPS coordinates. JSON replay uses recorded frames without starting Java. It does not restore raw serial bytes, invalid packets, individual parameter edits or the original .ork.
- The chart shows relative altitude and selectable error, vertical speed or attitude. Drag the rotation slider to turn the local projection. It is a local east/north view, not a globe. GPS starts at the first valid fix. The receiver's legacy spd_mps field contains acceleration, so vertical speed comes from altitude changes.

CSV and serial rows require numeric ts or time in seconds and relative altitude in metres (alt_m_raw, alt_m or alt_rel_m). Timestamps must increase. Optional columns include roll, pitch, yaw, lat, lon, east_m, north_m, phase and event. Missing position hides the spatial estimate. Use explicit event names such as RECOVERY_DEVICE_DEPLOYMENT, DROGUE DEPLOYED, MAIN DEPLOYED or GROUND_HIT. The current RF24 receiver omits deployment and phase, so live status can remain Unknown. The model still uses its own deployment schedule.

Yellow is the frozen reference, blue is received history, white is the current point and dashed pink is an experimental estimate. History sets the recent fitting interval. Ahead limits the displayed future. OR shows the age of the latest usable OpenRocket rerun in telemetry seconds. A separate worker reruns the same design, configuration and environment from launch and updates position and available velocity at the first simulation step reaching the sample time. It retains modeled attitude, motor and recovery events. The displayed continuation is translated to the newest measured point. Unavailable horizontal measurements leave the engine's corresponding state unchanged. One update runs at a time, at most twice per telemetry second.

FIT indicates a fallback that adjusts reference timing using recent altitude samples and translates the resulting path to the current measurement. It can appear during startup, accelerated replay, recovery mismatches and outside the model duration. Hover the indicator for details. A gap over two seconds suppresses the estimate and resets recent fitting history on return. Neither method has been validated against a physical flight. No commands are transmitted to the vehicle.

## Independent setup and tests

Use Python 3.12 x64. OpenRocket is an external runtime. Run these commands in this directory if setting up a fresh checkout.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
$env:TEST_OPENROCKET = "1"
.\.venv\Scripts\python.exe -B -m unittest discover -v
```

The engine test needs the adjacent original Bounty.ork. It compares the file bytes before and after both runs. Use trusted model files. Simulation extensions are excluded. Each comparison runs in a separate worker with a temporary copy and a 60-second timeout.