# Signal Lab • preimplementation review

## Existing application and input contracts

The requested references are telemetry_filter_gui_variance.py and telemetry_filter_gui_fixed.py. Neither script nor the two SG exports was present in the checked-out repository or its Git history at review time. The written requirements describe seven existing filters, elapsed minutes for the two-state Kalman model, Joseph covariance updates, 30-minute variance windows, aggregate min/max pairs and a Pandas Copy-on-Write fix. These are specification requirements. Exact initial conditions, Q discretization, edge handling, rejection logic, gap policy, automatic estimates and export compatibility require confirmation against the originals. A generated file with the same dimensions cannot establish parity.

The sample header groups a refdes and a terminal measurement by a shared prefix. Pair only min and max of identical stems and units. Keep source text and original order alongside an analysis index. Never average away duplicate timestamps implicitly. Timestamp conversion, including the first subtraction, belongs on the Python side. Midpoints are derived bounds centers. The distributions inside aggregate bins are unknown.

## Reuse audit

| Source inspected | Reuse decision |
| --- | --- |
| GS_GUI_V2/main.py | Compact header, docked panes, selectable traces, muted diagnostics and checked controls. Qt-specific application lifecycle and serial readers stay separate. |
| GS_GUI_V2/instruments.py | Use the measured trace color and small axes with subdued grids. The Python Qt widgets cannot mount inside React. |
| GS_GUI_V2/flight-sim.html | Reuse the local CSS palette, compact toolbar, numeric label hierarchy, bordered stages and transport-like controls. No map, network imagery or vehicle assets. |
| GS_GUI_V2/signal_lab.py, test_signal_lab.py | Reuse deterministic random seeds, aligned signal/truth series, separate evaluation, prefix invariance tests and explicit settings in exports. The periodic trial generator assumes fixed spacing and is unsuitable as an arbitrary CSV reader. |
| GS_GUI_V2/state_lab.py | Reuse scalar experiment organization, ground truth and nonstationary signal cases. No dependence on its fixed 10 Hz timebase. |
| GS_GUI_V3/main.py | Preserve surface hierarchy, label typography and compact data tables. No imports from V3, weather or external providers. |

Base #07101b, panels #101d2b, borders #26394c, foreground #e9f4ff, muted #91a5bc. Active mint #55ebcd, measured cyan #52e5cf, blue #50bdff, reference gold #ffce62. Reserve pink #ff78c5 for genuine predictions. Use red for flagged observations. Use Segoe UI for controls, Consolas for numbers, channel paths and diagnostics.

## Proposed architecture and impact

A sibling app under signal-lab owns its dependencies, tests and launcher. No Rocket Console source, project files, recorded data, launchers, virtual environments or database migrations need changes. Keep CSVs local. FastAPI and Uvicorn bind to loopback. Serve the compiled Vite client and Plotly locally. No CDNs or remote processing. Keep the Python numerical package independent of HTTP and React.

1. Implement timestamp normalization and element discovery, a metadata-driven filter registry, full-resolution parallel evaluation, variance tables and exports. Preserve conventional units and explicitly separate original records from analysis values.
2. Add offline smoothing, frequency views with explicit sampling checks, independent anomaly evidence, residual and comparison metrics, and seeded synthetic tests. Avoid ranking filter quality by variance alone.
3. Separate worker lifetime from dataset lifetime. Cache by immutable input and normalized settings, page through rows, and request extrema-preserving chart slices. Save reproducible configurations without storing private measurements in Git.

## Acceptance plan

Run Python numeric tests, frontend tests and Windows browser checks at each milestone. Include timestamp precision, unit scaling, undefined variance, empty windows, short records, missing data, irregular intervals and causal prefix invariance. Verify the SG3 file has 1,424 rows and six-gauge file has 1,433 rows and 24 elements. Compare per-filter sample arrays, flags and variance outputs with the reference scripts under identical settings before claiming compatibility. Keep machine-specific paths and user CSVs out of all commits. Benchmark realistic independent row and width cases and record environment, measurement method and limits.