# Signal Lab • validation report

[Setup, operating guide and source layout](../README.md)

![Restored synthetic session on Windows](bench.png)

## Delivered

The standalone React application and importable Python engine support CSV exploration, 13 filters, parallel and ordered processing, seven workspaces, resizable panels, seeded tests, configuration replay and local export. The backend runs imports and batch analyses in a worker. The UI requests viewport slices and a virtual sample table. Window and performance calculations use full resolution. The original console remains independent.

## Evidence

* Windows 11, Python 3.12.4. Production TypeScript/Vite build passed. 13 Pytest tests and 2 Vitest tests passed with the private reference configured.
* The supplied 1,433-row recording yielded six matched pairs and 24 selectable elements. Two time gaps were detected. All 13 algorithms ran across all 24 elements. The 48 raw half-hour windows for each element agreed with an independent high-precision decimal calculation across 1,152 comparisons (relative tolerance 1e-8, absolute 1e-28 V²). These checks validate raw statistics. They do not establish legacy filter parity.
* Checked 1 ns spacing at epoch scale, source text export, duplicate policy, empty and single-observation windows, rolling windows, constants, gate rejection and reacquisition, Copy-on-Write, pipeline equivalence, unchanged causal prefixes at fixed settings, and V to mV scaling including filtered variance. Synthetic checks include a 2 Hz unit sine, irregular sampling restrictions, frozen and missing readings, and smoothing against a known constant.
* Playwright with local Chrome exercised the seven workspaces, virtual table scrolling, heatmap, the expected spectral refusal on irregular input followed by opt-in resampling, event selection, session replay, standalone HTML reopening, PNG and SVG downloads. The main page made no external HTTP requests in this test. The API test checked the six CSV export routes, origin rejection and cache reuse.
* A fresh environment installed the bundled runtime wheels with pip --no-index and passed pip check. The packaged Python launcher served the compiled page over loopback, processed the supplied CSV and returned four traces. An automated HTTP check substituted for opening the default browser in this launcher test. Screenshots of private data remain outside version control.
* The legacy Python scripts and original 1,424-row SG3 file were unavailable. Exact agreement of filter defaults, numerical results and edge policies remains open. See the [reference comparison plan](acceptance.md).

## Performance

One run per workload in separate processes on Windows 11 build 26200, Intel family 6 model 154 stepping 3, cached JIT kernels, float64 data without missing measurements. The generator constructs the input bytes before timing. The starting analysis includes Kalman, moving average, EMA, 30-minute common-valid windows, diagnostics, event detection and performance metrics. The repeat reuses cached filter arrays and recomputes statistics.

| Synthetic rows × input channels | Selected | CSV parse | Analysis | Repeat | Plot response construction | Response bytes | Peak process working set |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1,000,000 × 1 | 1 | 1.388 s | 3.113 s | 2.805 s | 41.69 ms | 259,520 | 662.7 MiB |
| 500 × 2,000 | 8 | 1.259 s | 0.383 s | 0.080 s | 3.03 ms | 357,561 | 226.2 MiB |

Run from the source directory with development dependencies installed.

```text
python -m backend.tests.benchmark 1000000 1
python -m backend.tests.benchmark 500 2000
```

Response construction measures the server chart function and JSON serialization at 1,100 pixels. It excludes HTTP transfer and browser drawing. Peak memory includes input generation. The tests measure row count and width separately. They do not demonstrate simultaneous processing of millions of rows across thousands of channels.

## Limits

* Data, active outputs and diagnostic arrays reside in memory. Memory use rises with selected channels and retained filter stages. Chart decimation preserves extrema for line displays. A snapshot captures displayed samples. Use CSV exports for numerical work.
* Cancellation is cooperative between stages. A CSV parse or individual numerical call can finish before cancellation takes effect. Cold JIT startup, cancellation latency and end-to-end chart latency were not benchmarked.
* Rolling windows are recomputed for each stride, with a limit of 200,000 windows per series. Spectral interpolation is limited to five million points. Linear interpolation across gaps can distort frequency estimates. Lag is withheld for missing or irregular measurements.
* Use the original time column and duplicate policy to reopen CSV sessions. The app stores one active analysis per process. Large trace counts, simultaneous tabs and extremely wide sample tables can reduce responsiveness. The offline bundle targets x64 CPython 3.12 on Windows. Other platforms and browser versions have not been validated.