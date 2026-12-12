# Mission Control V2

Double-click **Launch V2.cmd**. The demo starts paused. Press **Play** or Space to begin.
**Launch Offline.cmd** starts with the local ground track and makes no imagery requests until you choose 3D Earth.

![Mission Control showing the built-in animation](preview.png)

## Workspaces and controls

* Drag the dividers to resize panels. Drag a title bar out onto another monitor. Double-click to dock it again. Use **Panels** to bring closed panels back or **Reset layout** to restore the default arrangement.
* Click **Expand** for a larger map. Drag the globe, scroll to zoom, and Ctrl-drag to tilt. **Recenter** frames the demo or the latest recorded position. Drag the attitude model to orbit it and double-click to reset.
* Choose up to four charts. The latest 90 seconds or 1,500 samples appear for recordings. The map shows up to 3,000 positions. Smoothing changes the display, leaving the CSV, archived samples, and summary statistics untouched.
* **Simulation** loads a new 24-second synthetic run. The default random seed is 42. Gust and drag controls are illustrative animation effects. The default **Boost / Coast / Parachute** animation uses authored keyframes. At zero the model is in prelaunch with no flame. Boost starts on the first positive playback sample. The next phase changes occur at 4, 12 and 24 seconds. Double-click an event to jump to its cue. Yellow shows the next 20 seconds of the scripted reference. Pink previews the scripted scene including its preselected effects. The **Pink preview** slider starts at 3 seconds, accepts 0–24 seconds in 0.1-second steps, and remembers your selection. Zero hides the line. **To ground** shows the remaining animation to its fixed endpoint. Pink reads ahead in the scripted scene and does not update from measurements. The attitude view uses the same clock for the animated boost flame, flame-free coast and opening parachute. Pause or scrub to inspect a frame. Both stop at the end. No phase is inferred from data. Select **Classic arc** for the previous no-drag reference and altitude-fit experiment. Neither overlay runs on real telemetry or imported data.
* Drag the timeline to seek. **Bookmark** adds an event. Double-click an event to jump back to it. Replay speeds range from 0.25× through 10×.
* **Library** shows full-run raw statistics. Use **Archive this run locally** to save a snapshot and bookmarks to local_data/runs.sqlite3. Archived simulations reopen as recordings. The library stores local, unencrypted data. The folder is ignored by Git.
* **Open CSV** loads dashboard files with a numeric ts column in seconds and increasing times. Both V1 raw and V2 channel names are supported. Missing values appear as dashes. Coordinates from imported runs appear as ground tracks.
* **OpenRocket** launches an independent read-only Qt window. Choose a project beside the V2 folder and click **View project**, or use **Open file** to select an .ork file. Project summaries show already saved values, with SI units assumed. Native file support covers plain XML, gzip and ZIP files containing rocket.ork, up to 16 MiB of XML. The **3D Model** tab displays an approximate exterior of supported inline shapes with saved colors where available and illustrative colors otherwise. Drag to orbit, scroll to zoom, or use the view buttons. Auto-rotate is for visual inspection only. The viewer does not run simulations or reconstruct sample histories. **CSV replay** uses a separately opened file with column names and a Time (s) field. Use the same time slider or Play button on the model tab when a CSV provides recorded roll, pitch or yaw. Angle headers can have degree or radian units. Bare angle columns and V1 raw columns are interpreted as degrees. Missing axes show a dash and use neutral rotation. The tabs keep the project and CSV filenames visible so you can check that the manually paired files belong together. The exterior is never passed to simulation or forecast code.
* **Serial** receives newline-delimited JSON using a read-only port. V2 timestamps serial samples on arrival. Disconnect before saving a final snapshot with **Save CSV**. Raw samples remain in memory until you save or replace the run. There is no automatic recording. The app warns before discarding unsaved serial samples.

## Dependencies and privacy

V2 runs separately from GS_GUI and does not import it. The embedded globe uses online CesiumJS and Esri World Imagery. Requests for tiles can reveal the viewed region. The globe reads display data from a temporary localhost-only server. Use the offline launcher for local-only viewing. If imagery fails to load or WebGL is unavailable, select **Ground track**.

## Fresh setup on Windows

The included launchers expect a private environment in this directory. The environment is already installed on the development PC. For a new checkout, run these commands in this folder with Python 3.12 installed.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -B main.py
```

Run the offline checks with ` .\.venv\Scripts\python.exe -B -m unittest -v `. No physical device is required.
## Synthetic signal lab

Select **Signal lab** next to **Simulation**. The separate window uses a repeating six-second waveform, sampled ten times per second. It has no flight-data input. Changing lab settings does not affect the main dashboard or the three-second pink overlay.

Select raw, trailing moving average, or exponential smoothing before the fit. A span of 1 bypasses smoothing. The filter gets two warm-up cycles, then the lab averages the observed values at each phase of the cycle over the selected history. The resulting pattern repeats for 1–20 seconds ahead, with a default of 10 seconds. Only past observations are used in the fit. The known future is used for scoring.

**Forecast & uncertainty** shows the selected forecast in pink against the known future in green. The stronger inner pink band targets 50% pointwise coverage and the outer band targets 90%. For each method and lead time, 200 calibration trials set the band radius using the corresponding percentile of absolute forecast error. These bands only describe the synthetic waveform and current settings. They do not give a probability for the entire curve.

**Benchmarks** automatically scores 500 separate matched test trials. All methods receive the same observations within each trial. The displayed example is separate from calibration and testing. The chart plots root-mean-square error (RMSE) across trials at each lead time. The table gives mean per-trial RMSE, mean absolute error, largest absolute error, filter delay at the fundamental frequency, batch processing time, and observed coverage for both bands. Coverage is pooled across all test times and trials. Batch timing is a single local measurement and includes all 701 signals. Because the signal repeats, longer horizons can repeat the same errors.

Select **Export CSV** to save one row per method and lead time with the experiment settings, scores, band radii and error by lead time. Change the seed for another set of trials.

## State estimation

In **Signal lab → State estimation**, compare a scalar Kalman estimate and an exponential moving average (EMA) against a generated signal. No files, live telemetry or recorded runs enter this tab.

Start with **Random walk** and enable **3 s observation gap**. In the amber interval the estimate holds its last level and its uncertainty grows. The next observed sample updates the estimate. Try **Abrupt steps** or **Changing frequency** to see what happens when the random-walk assumption does not describe the signal.

* **Noise σ** controls Gaussian measurement noise. **Drift σ** controls how much change the filter assumes between samples. The generator and observation stream are unchanged when adjusting drift or EMA weight.
* **Loss %** removes random observations. **Seed** repeats the same signal and noise. The history covers 18 seconds at 10 Hz.
* **Future** extends the graph from 1 to 20 seconds after observations end. Both methods hold their last estimate. The dashed pink line is the Kalman hold and the green curve is the known signal. This model does not extrapolate a slope.
* The lower chart shows estimate minus truth. Cards report root-mean-square error (RMSE) over 200 separate trials for the observed period, including gaps, and the future period. The shaded 90% band is based on the assumed model. Measured coverage shows how often it contains the signal across trial points.
