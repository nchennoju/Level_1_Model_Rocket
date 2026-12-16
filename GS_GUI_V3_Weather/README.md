# Mission Control V3 Weather

Launch **Launch V3 Weather.cmd** on Windows. This sibling of V3 uses its own source, keeps the project read-only and opens ../Bounty.ork by default. The launcher prefers a local .venv and otherwise borrows the V2 Python interpreter. The local .runtime directory contains the bridge for that interpreter and is ignored by Git. The worker supports OpenRocket 23.09 and 24.12. It checks `C:\Program Files\OpenRocket` by default. For a custom installation set OPENROCKET_HOME to the root folder containing the jar and Java runtime folders. For example, in Command Prompt:

```cmd
set "OPENROCKET_HOME=C:\Program Files\OpenRocket"
"Launch V3 Weather.cmd"
```

**Launch V3 Layers.cmd** opts into the locally available standalone 24.12 engine under `.runtime/test-24/jar` when OPENROCKET_HOME is unset. It can use the installed OpenRocket JRE. The standalone jar is local and excluded from Git. Otherwise normal engine discovery applies.

The worker prefers jar/OpenRocket-24.12.jar over OpenRocket.jar. Keep the original filenames. If the installer does not bundle Java in jre, runtime or jdk, set JAVA_HOME to a 64-bit Java 17 folder containing bin/server/jvm.dll. Test coverage includes the standalone 24.12 release JAR on Java 17 and the 23.09 Windows installation.

## Flight library and portable missions

Choose **Save mission** in the header to open **Flight library**. Add a name and notes on the right. Each save creates a separate local snapshot. Use the left side to search names, notes, motors, designs and dates, or filter by Plans and Flights. Select an entry for the altitude preview, then double-click it or use **Open mission**.

- **Save plan** captures the current model XML, motor and run settings, launch orientation override, site fields, weather snapshot and selected time, analysis controls and principal view settings. Completed comparisons are included. Plans without results use the normal Recompute on change setting when opened.
- **Archive flight** saves the active recording and the plan that produced it. For serial capture, rehearsal and CSV playback, it includes accepted samples and prediction frames through the current position. To archive the full run, let it finish first. For a previously saved session it retains the complete recording. Entering the library pauses playback. Serial capture continues until Stop. Opening a mission requires stopping serial capture. Standalone session JSON with no linked design can be archived for replay only.
- **Export .mission** copies the selected entry to a location you choose. On a second PC use **Import .mission**, drop the file on the console, or pass its path to the launcher. A validated copy goes into the local library. Recordings reopen paused at the beginning. No live connection or automatic weather refresh is restored. Existing JSON export remains available in Live overlay.

On Windows the library is stored under %LOCALAPPDATA%\Mission Control V3\Flights. Files are versioned ZIP archives with a manifest, member checksums and embedded data. They are unencrypted. Share only trusted files and check for sensitive location data before exporting. The app keeps the model XML used by the simulator, excluding auxiliary artwork and unrelated archive members. A saved mission does not depend on the original file path. OpenRocket is still required for fresh calculations. Open the original design separately to pick up later edits. Saving is explicit, and restoring a snapshot does not restore camera pose, raw serial bytes or parameter edit history. Each embedded result or session JSON is limited to 128 MiB.

## Workflow

1. Save the design in OpenRocket with one or more assigned motor configurations. Use **Open .ork model** or drop the file onto the window. **Reload .ork** reads edits saved in OpenRocket. The file stays read-only.
2. In **Flight simulator**, choose **Motor** and **Run settings** independently. The motor list comes from the design. To add choices, save additional configurations in OpenRocket and reload. Choosing a row in **Saved simulations** selects its original pairing. With no saved runs, use **OpenRocket defaults**. Simulation extensions are unsupported.
3. Leave **Compare weather** off for a local run without internet. Click **Run simulation** if automatic recomputation is off. The console runs the installed OpenRocket engine locally and displays a fresh result.

## Simulation orientation

Enable **Override launch rod** in Flight simulator to set elevation from the horizon (90° is vertical) and compass heading clockwise from north (0° N, 90° E, 180° S, 270° W). The controls accept tenths of a degree. The displayed limits reflect the software interface. These settings affect both simulated paths and their background reruns. Manual heading supersedes OpenRocket's automatic into-wind setting while enabled. Turn the override off to use the original configuration. The disabled readouts show the active run's values after a successful simulation, using the weather run when comparing. A new simulation does not alter a running overlay session. Start a new rehearsal to use changed settings.

## Optional weather comparison

1. On Site weather enter decimal coordinates, select Project site or use the OS location service. Check the coordinates before Fetch weather. Project defaults may refer to a different place. Only weather coordinates and request parameters go to [Open-Meteo](https://open-meteo.com/en/docs). The rocket file stays local.
2. Select Current or one of the 24 hourly UTC values. Current conditions are gridded estimates. Refresh every 15 min is optional and stops on coordinate edits or offline import. If a request fails the console retains the previous retrieval time and reports the failure. Snapshots contain coordinates and weather. Keep them private. Legacy V3 snapshots can supply hourly-only data.
3. Enable **Compare weather** in **Flight simulator** to compute a fresh pair of runs. Recompute on change runs when this tab is active and inputs change, including refresh. Otherwise click Run comparison. Use the slider and Play at 1×, 2×, 5× or 10×. Cancel stops the worker. A changed site clears the old result.

## Interpretation

Gray is the OpenRocket project run. Yellow is the weather-adjusted run, available after selecting Site weather and enabling Compare weather. During weather playback, dashed pink fits the gray reference to the last five seconds of elapsed weather samples for a preview of up to twenty seconds. It does not read future weather samples. The plain project run has no independent sample stream, so it shows gray only.

Drag the splitters between altitude, local 3D trajectory and attitude to resize them. Drag the rocket to orbit, scroll to zoom or double-click to reset. The model approximates the selected design's inline body, nose and supported fin shapes. Unsupported exteriors use the V2 display model. The horizon and body use complete measured roll, pitch and yaw when available. Otherwise the display labels an illustrative path orientation or preview. Playback effects follow simulation events. Live effects rely on reported events. Reopening a session uses the project exterior when the active simulation matches its model hash.

The two simulations request the same simulation seed. Native multilevel turbulence can vary between runs. A newly simulated baseline can differ from saved values produced with another engine or seed. Peak change includes differences in site coordinates and grid elevation. Plotting uses the first simulation branch. The Live overlay tab keeps a separate copy of the selected result for each session. V2 is unchanged.

The [Open-Meteo forecast API](https://open-meteo.com/en/docs) supplies 10, 80, 120 and 180 m wind and eight pressure levels from 1000 to 700 hPa. The table shows forecast temperature and relative humidity at pressure levels for inspection. Hourly levels accompany the selected hour. Current combines the current surface estimate with the first displayed forecast hour aloft. AGL is geopotential height minus grid elevation. Below-grid pressure levels are omitted. Incomplete wind pairs and levels below 10 m are excluded from the wind model. Fixed heights win ties.

OpenRocket 24.12 uses its multilevel model for weather comparisons and their overlay engine reruns. Wind bearings are FROM true north clockwise. The engine interpolates vectors between levels and holds the nearest wind outside the profile. Each layer uses the project average wind model’s turbulence intensity. With only surface data or OpenRocket 23.09 the engine uses 10 m wind. Check the result status for the active mode. Older snapshots still use their available pressure-level winds. Previously archived runs retain their original tracks. New weather runs correct the earlier 180° wind reversal.

Temperature and pressure follow OpenRocket’s atmosphere anchored at the surface. Upper-air temperatures and humidity are display-only. Dew point supplies vapor pressure with relative humidity as the fallback. Using virtual temperature approximates moist-air density in the dry-air engine, with no second humidity adjustment. Grid elevation, local wind variations and rapidly changing weather introduce uncertainty. One simulation is not a forecast confidence interval or launch authorization. Check the source and valid time. The UI reports OpenRocket warnings separately for both runs.

## Offline Cesium Earth

The center panel defaults to **3D Earth** after a simulation. Use Fit to frame the paths, Follow to follow the marker, Top for an overhead view, World for the entire globe and Grid to toggle the ground scale. Expand opens the map full screen. Press Esc to return. Drag to pan, wheel to zoom and Ctrl-drag to tilt. Select **Local 3D** to use the original plot without WebGL.

Both reference curves share the active simulation site for comparison. The first valid GPS fix takes precedence in a telemetry session. The globe uses local east, north and relative height on a WGS84 ellipsoid, without terrain elevation. Natural Earth imagery is global and coarse. The local grid provides scale at close zoom. Older sessions lacking a site and GPS use the local plot. The globe uses no remote imagery, tokens or external map services. The separate optional weather fetch still requires a network connection.

The local server binds to 127.0.0.1 on a random port and serves only the page and packaged assets. Overlay points are passed directly to the embedded web view. The included cesium-1.124.zip contains the browser build, textures and notices from cesium@1.124.0. See LICENSE.md and ThirdParty.json inside the archive. To reproduce the bundle, place the original npm tarball cesium-1.124.0.tgz in .runtime and run python bundle_earth.py. The script verifies the pinned SHA-512 before building. No installation step is needed for the globe.

## Live overlay

Run Flight simulator first. If Compare weather is enabled, the weather run becomes the overlay reference. Changes to the simulator affect new sessions only.

- **Live overlay → Altitude** defaults to **Raw**. **Kalman** smooths the blue altitude trace, position history, marker and readout. **Kalman + raw** overlays the original measurements in muted gray on the altitude chart. Both filtered modes retain the current raw readout. Switch during playback or serial capture without restarting. Sessions and missions remember the selection.
- The display uses a causal constant-rate Kalman filter with actual packet intervals, resetting after gaps over two seconds. Expect some lag during abrupt changes. Altitude errors, vertical speed, prediction inputs, saved measurements and validation always use raw telemetry. The pink prediction can therefore start slightly above or below the smoothed marker.
- **Simulate live** on either tab starts a new synthetic run. It replays the active reference with a delayed clock, measurement noise and randomized horizontal drift. This exercises the interface and is not independent validation.

  **Ground truth** toggles the dashed mint altitude and position history in synthetic rehearsals, including the offline globe. This is the simulated flight after clock, scale and drift changes, before sensor errors and packet loss. The reference remains separate. Truth is used for display and evaluation only.

  **Truth error** plots measured minus true altitude in blue and horizontal separation in yellow. Alt and XY RMSE use all received samples through the current time. RX shows received / generated packets. Lost measurements contribute no error samples. New session JSON and archived flights retain the elapsed truth history as [seconds, east m, north m, altitude m]. CSV, serial and older recordings have no synthetic truth.

  **Next sim** controls apply when you start a new rehearsal. GPS σ sets horizontal noise per axis (80% of steady-state variance from 6 s correlated wander, 20% white). Alt σ sets white altitude noise. Drift σ in metres adds slow altitude bias with 30 s correlation. Correlated errors start at zero. Set all three to zero for clean instruments. The existing time stretch, altitude scaling and environmental drift still apply.

  Loss targets the long-run percentage of dropped packets on the synthetic 10 Hz link. Burst sets mean loss streak length in packets (1 selects independent drops). The first packet anchors time. Lost samples and any events in them stay absent. Synthetic replay continues to the last recorded truth timestamp, even if the link drops out. Set loss to zero for perfect delivery. The notice reports whole-run totals. Sessions store the applied profile and received packets. Mission plans remember the next rehearsal settings. Serial and CSV inputs bypass this model.

- **Open CSV / session** accepts CSV or a local JSON session. The first row is T+0. Trim pre-roll in CSV before importing. Pause, seek or use 1× through 10× playback. Seeking backward rebuilds history.
- **Scan** lists serial ports. **Connect** listens for newline-delimited JSON at 115200 baud. The first valid packet starts the session. **Mark T+0** discards pre-roll and resets the origin. **Stop** disconnects. Save before replacing a session.
- **Save session** writes the reference, normalized samples received so far, estimate settings and returned simulation frames. Files can include GPS coordinates. JSON replay uses recorded frames without starting Java. It does not restore raw serial bytes, invalid packets, individual parameter edits or the original .ork.
- The chart shows relative altitude and selectable error, vertical speed or attitude. Drag the rotation slider to turn the local projection. Select 3D Earth for the offline globe or Local 3D for the original projection. GPS starts at the first valid fix. The receiver's legacy spd_mps field contains acceleration, so vertical speed comes from altitude changes.

CSV and serial rows require numeric ts or time in seconds and relative altitude in metres (alt_m_raw, alt_m or alt_rel_m). Timestamps must increase. Optional columns include roll, pitch, yaw, lat, lon, east_m, north_m, phase and event. Missing position hides the spatial estimate. Use explicit event names such as RECOVERY_DEVICE_DEPLOYMENT, DROGUE DEPLOYED, MAIN DEPLOYED or GROUND_HIT. The current RF24 receiver omits deployment and phase, so live status can remain Unknown. The model still uses its own deployment schedule.

Gray is the OpenRocket baseline and yellow is the weather-adjusted reference when available. Without weather, gray is the reference. In both cases, blue is received history, white is the current point and dashed pink is an experimental estimate. History sets the recent fitting interval. Ahead limits the displayed future. OR shows the age of the latest usable OpenRocket rerun in telemetry seconds. A separate worker reruns the same design, configuration and environment from launch and updates position and available velocity at the first simulation step reaching the sample time. It retains modeled attitude, motor and recovery events. The displayed continuation is translated to the newest measured point. Unavailable horizontal measurements leave the engine's corresponding state unchanged. One update runs at a time, at most twice per telemetry second.

FIT indicates a fallback that adjusts reference timing using recent altitude samples and translates the resulting path to the current measurement. It can appear during startup, accelerated replay, recovery mismatches and outside the model duration. Hover the indicator for details. A gap over two seconds suppresses the estimate and resets recent fitting history on return. Neither method has been validated against a physical flight. No commands are transmitted to the vehicle.

## Live correction and Monte Carlo

1. Run the project or weather comparison in **Flight simulator**, then choose **Simulate live**. The serial receiver remains disconnected during rehearsal. Each new run draws a fresh seed. Seeking within the same run preserves the simulated packets.
2. **Live correction** toggles the pink path. History selects 1–60 seconds of recent measurements, bounded by gaps and phase changes. Ahead selects 1–300 seconds. **To ground** uses the remaining available forecast. If it ends above the ground, the readout shows the actual forecast time. A modeled touchdown preserves zero altitude when the current altitude offset is applied.
3. **Monte Carlo** draws 500 horizontal endpoints around the pink endpoint. Use **Top down** for the plan view. R90 is the empirical 90th percentile of distances from the pink endpoint. It applies at the displayed time, or at simulated touchdown when labeled Ground. Missing horizontal position, stale input or an unavailable estimate hides the contours. Cyan P50, yellow P90 and orange P95 show approximate fractions of the 500 endpoints inside nested ellipses. Each ellipse uses the empirical percentile of distances scaled by the spread along the two principal axes around the pink endpoint. R90 remains a circular distance statistic and can differ from the P90 semi-axes. A line or single point is possible when spread is degenerate.
4. Wind σ is a steady horizontal velocity bias per axis in m/s. Gust σ is a per-axis stationary gust standard deviation in m/s with a two-second correlation time. Drift σ scales the remaining horizontal displacement as a percentage. Independent draws vary these quantities around one corrected forecast. The simulation uses the integrated variance of correlated gusts for each endpoint. The same random draws are reused as the display updates to avoid flicker. Change the controls to update the spread immediately. Restart the rehearsal to generate new synthetic measurements with those settings.

This sensitivity display does not run hundreds of independent OpenRocket flights or model individual component tolerances. Defaults are illustrative. The contours describe the drift model only. They exclude explicit sensor uncertainty propagation and have no validated real-world coverage. Sessions retain the final settings, seed, samples and recorded engine frames. Old sessions use default spread settings.

## Independent setup and tests

Use Python 3.12 x64. OpenRocket is an external runtime. Run these commands in this directory if setting up a fresh checkout.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
$env:TEST_OPENROCKET = "1"
.\.venv\Scripts\python.exe -B -m unittest discover -v
```

The engine test needs the adjacent original Bounty.ork. It compares the file bytes before and after both runs. Use trusted model files. Simulation extensions are excluded. Each comparison runs in a separate worker with a temporary copy and a 60-second timeout.
## Attitude display

Use the dropdown above the model in **Flight simulator** or **Live overlay**. **Raw** (default) switches filtering off. **Smoothed** applies exponential quaternion interpolation with a 0.32 s time constant. **Kalman** uses a rotational random-walk model with a shared gain for the three angular errors. Both follow the shortest rotation and restart after gaps over two seconds. A change of orientation source also resets the filter.

Only the visual orientation, its readout and the artificial horizon change. Filtered views can lag sudden rotations. Measured packets take priority. Path direction and canopy swing remain illustrations when no actual attitude is available. The attitude chart, recorded data, altitude setting, validation and forecast inputs remain unchanged. Mission plans store both selections. Live sessions store the overlay choice.

## Recovery playback and historical validation

Deployment events in the simulation and received recovery markers in Live overlay start an illustrative line stretch, inflation, breathing and swing sequence. Orbit with the mouse. Recorded roll, pitch and yaw take precedence over the illustrated swing. The folded canopy at touchdown requires a reported landing after recovery. These visuals do not alter the flight model or estimate canopy forces.

Select an archived flight in **Flight library → Validate flight**, or choose a recording under **Validation → Analyze archive**. To review a CSV, load the corresponding reference simulation first, open the CSV in Live overlay and play or seek through the desired interval. **Use active samples** takes a snapshot through the current playhead. Selecting Validation pauses replay. Serial recording continues.

- Compare received samples with the saved reference, optional project baseline, or synthetic truth. Synthetic results are internal consistency checks. No independent physical flight is implied.
- T+0 is the first received timestamp. Confirm the same origin, relative altitude datum and launch time. Horizontal separation uses recorded east/north or the overlay’s first GPS fix as its origin.
- Bias is received minus comparison. RMSE is sample-weighted at matched timestamps, with linear interpolation inside the curve only. Peak altitude and time use those same samples. Recovery sink is net altitude lost divided by elapsed time after the first reported deployment, excluding gaps over two seconds and known synthetic dropouts.
- The +5 s check compares each stored engine frame against the first measurement 5 to 5.5 seconds after frame receipt, at that measurement time. Frames must span that time. This checks raw stored engine outputs, before display alignment or clipping. No scores are reconstructed for missing forecasts. Packet delivery requires synthetic truth.
- Select a recorded event to zoom and **Fit** to reset. **Export CSV** saves elapsed time, received and comparison altitude, signed altitude error and horizontal separation. Unavailable values remain blank.
