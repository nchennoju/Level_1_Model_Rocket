# SIGNAL LAB

A local telemetry workstation for one operator and one active dataset. Python runs the numerical engine. The browser runs the React interface and renders Plotly charts. All assets are served from loopback. No accounts, external APIs, tracking or hosted assets are required.

## Start on Windows

Use 64-bit Python 3.12 with the python command on PATH. Use an up-to-date desktop browser.

* **Offline Windows bundle** — Extract the complete folder into a short, writable path such as C:\SignalLab. Double-click **launch.bat**. It builds a private environment from the bundled wheels using pip with --no-index. The bundle contains the compiled interface. No Node installation is needed.
* **Source checkout** — Install Node 22.12+ and run **setup.bat** once from signal-lab. This step downloads dependencies unless your package managers have local copies. Run **launch.bat** after setup. Rebuild after changing the frontend.

The launcher opens http://127.0.0.1:8794/ or prints a replacement address if the port is occupied. Leave its console open. Press Ctrl+C there to stop. Initial installation and first compilation of numerical kernels can take time. Each server has a single active dataset shared by its tabs. Keep one tab per server. Closing the process clears in-memory results. The app has no authentication and should stay bound to loopback.

## First analysis

1. Use **Test bench** to generate a seeded waveform, or select **Open CSV** or drop a recording. Use Settings before import to specify an unusual time header or change the duplicate policy.
2. Search the explorer, expand groups and check elements. Changing a query preserves prior selections. The pencil gives a display alias. Select only what you need for wide files.
3. Enable filters, expand their settings and press **Apply filters**. Parallel compares each filter to the source. Pipeline runs stages in the displayed selection order. Uncheck and recheck a stage to move it to the end. Auto-apply waits 500 ms after edits.
4. In **Signal Comparison**, drag a box to zoom, pan via the modebar, double-click or use Fit to reset, and click legend entries to hide traces. Bounds shows recorded min/max pairs and available two-sigma bands. Drag dividers or use panel toggles to reclaim space.
5. In **Variance**, set width and optional rolling stride in minutes, then apply. **Statistics** has sortable performance and per-window tables. Use **Residuals** to inspect structure and **Frequency Analysis** to compare spectra. Select an event in **Anomalies** to zoom around it. Read **Diagnostics** for skipped algorithms, effective parameters and cache hits.
6. **Export** provides original selected columns, full-resolution analyzed samples with derived values and filter diagnostics, window statistics, residual summaries, performance, events and JSON. Chart buttons export PNG, SVG or an interactive standalone HTML snapshot of the plotted points. Snapshots can contain private data.
7. For a recording, reopen the same CSV using the original time column and duplicate policy, then use **Settings → Load preset or session**. Sessions check the file hash and store settings, selected channels, aliases and the active tab. Synthetic sessions regenerate from their seed. Presets apply settings across recordings. Save session JSON for repeatability. Zoom, temporary trace visibility and panel dimensions are transient.

## Tare a signal

In Signal Comparison, open **Tare** and select one element or **All selected**. Drag horizontally across the plot to zoom to a baseline interval, or type the two elapsed times in seconds. Review the mean and valid count for each element and click **Apply tare**. The current filter settings and selections are applied at the same time. Use Fit to see the whole recording again. Choose individual elements to set different windows. **Clear tare** removes the offsets for the chosen targets.

Each offset is the arithmetic mean of the original finite samples in the inclusive interval, with equal weight per sample even at irregular intervals. A window with no valid readings is rejected. The preview and diagnostics show source units. The offset is subtracted once before filtering and unit conversion. Tared results use offline calibration. Bounds and synthetic truth shift with their selected signal. The original CSV export remains unchanged. Sessions store the windows for repeatable analysis. Opening a new recording clears them.

## Numerical conventions

* UTF-8 headers, delimited columns and numeric channels. Time may be ISO 8601 or numeric. Unlabelled numeric time defaults to seconds. Preserve timestamp text and subtract integer nanoseconds before converting to elapsed seconds. Sort stably for analysis. Keep duplicate rows by default, with first, last and error alternatives. Original CSV export retains source order and text values for selected columns, including the source pair of derived data.
* Minimum and maximum must share a stem and unit. Their midpoint is the center of the range. It cannot recover the acquisition mean. Span is maximum minus minimum. A gap exceeds 1.5 median intervals. Missing row estimates are approximate. No rows are inserted for window statistics.
* Windows start at elapsed zero, include their left edge and exclude their right edge. Include the last partial window and empty windows. Sample variance uses ddof=1 and is undefined with fewer than two valid observations. Reduction is 100 × (1 − filtered variance / raw variance), undefined at zero baseline. Common valid intersects finite masks across the selected filters per channel. Whole-record performance uses pairwise masks. Filters use source units even with mV display conversion. Variances then scale by 10⁶.
* Kalman uses value and rate per minute with variable time steps, Joseph covariance, an innovation gate and optional reacquisition. Continuous rate diffusion Q is in signal²/min³. For step d minutes the process covariance is Q times [[d³/3,d²/2],[d²/2,d]]. R equals σ². The preset estimates σ from the median absolute deviation of first differences and scales Q as σ² divided by median step cubed times a smoothing factor. Choose Custom and disable noise estimation for fixed causal settings. Whole-record calibration uses future data. RTS runs a backward smoothing pass.
* Trailing average, EMA, trailing median, Hampel + EMA and One Euro are causal. Gaussian, Savitzky–Golay and zero-phase Butterworth low-pass use future samples. High-pass, band-pass and notch support either mode. Sample-index filters use the exported cadence and can be misleading over gaps. Inspect diagnostics for runs too short to filter.
* FFT amplitudes exclude DC. Welch shows power density. Spectrograms show time-frequency power in dB. Linear response is available for supported linear filters. Over 2% timing deviation or missing values requires explicit linear interpolation for spectra. It can bridge long gaps. Resolve duplicate times first. The displayed Nyquist limit uses the median export interval.
* Events are review candidates. A large residual can also represent a real transient. Gate status describes the first row of a flagged run. Lag is an approximate correlation peak for complete regular records. Compare it with attenuation, coverage and residuals. Synthetic runs also report truth errors, peak preservation and time to first 90% step crossing.

## Integration and development

The independent Python interface works without starting the server.

```python
from pathlib import Path
from backend.dataset import read
from backend.analysis import build

dataset = read(Path("example.csv").read_bytes())
config = dict(ids=[next(iter(dataset.x))], filters=["ema", "kalman"],
              params={"kalman": {"auto": False, "sigma": 0.03}},
              window=30, common=True)
result = build(dataset, config, lambda progress, label: None)
print(result["performance"])
```

* backend/dataset.py and bench.py handle recordings and synthetic truth. filters.py contains the registry. Add a function with @register, parameter metadata and the (elapsed_seconds, samples, parameters, median_interval) interface. Return the aligned array and diagnostic arrays. The UI reads /api/filters.
* backend/analysis.py and advanced.py implement windows, analysis, diagnostics, spectra, events and performance. cache.py provides a 256 MiB LRU for filter outputs. app.py handles worker jobs, plot slices and streaming exports.
* frontend/src contains the React shell, generated controls, chart and table components, common helpers and CSS tokens. launch.py serves the production build.
* [Design review](docs/architecture.md) · [Acceptance plan](docs/acceptance.md) · [Validation, benchmarks and limitations](docs/report.md).

Install requirements-dev.txt in the source environment to run python -m pytest. Run npm test and npm run build inside frontend. Run python -m backend.tests.browser from signal-lab with Chrome installed and SIGNAL_REFERENCE pointing to the six-pair recording. Set SIGNAL_OUTPUT to a private output directory. The optional six-channel regression additionally needs SIGNAL_BASELINE pointing to an independent CSV of channel, element and sample_variance_V2 ordered by window. Private inputs are excluded from Git.