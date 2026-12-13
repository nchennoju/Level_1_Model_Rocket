# Signal Lab • numerical acceptance plan

## Reference capture before porting

Record the exact hashes of both Python files and CSVs in a local, untracked manifest. Inspect the two script entry points before loading code. Map UI defaults, callback behavior, parameter validation, rate units, missing handling, resampling, array writes, rejected measurements and exports. Record any differences between the fixed and variance versions. For each legacy filter, save numeric arrays and metadata from identical raw data and settings in an isolated temporary directory. Export floating-point values before display formatting.

Compare elapsed times in integer nanoseconds, categorical metadata, event indices, window membership and validity masks exactly. Compare valid filter outputs in original units. Report sample count, maximum absolute deviation, RMS difference and the first mismatch, with tolerances derived from the reference data type and rounding. Never compare a decimated trace to the reference. Matching plots alone cannot establish numerical agreement.

## Small hand-checkable cases

| Case | Expected result |
| --- | --- |
| Time (ns) = 1700000000000000001, 1700000000000000002 | Original timestamp text survives export. The interval is exactly 1 ns. |
| Existing example header, minimum 1 V and maximum 5 V | Midpoint 3 V, span 4 V. For a source with six complete pairs, 24 elements appear. |
| Minimum 5 V and maximum 1 V | Flag invalid bounds. Preserve both inputs. Never silently swap values. |
| Elapsed seconds 0, 10, 1800, 5400 and observations 1, 3, 9, 11 V | With left-closed windows anchored to the first sample, counts are 2, 1, 0, 1. Variance is 2 V² for the first window and undefined thereafter. Confirm the reference origin and boundary convention. |
| Window 1, missing, 3 V | Count 3, valid 2, missing 33⅓%, mean and median 2 V, sample variance 2 V², standard deviation √2 V, MAD 1 V, range 2 V, RMS √5 V. |
| Convert the preceding values to mV | Sample variance 2,000,000 mV². |
| Constant series of four identical values | Sample variance 0. Variance reduction undefined. |
| Raw 1, 3 and filtered 1.5, 2.5 | Sample variance 2 and 0.5 respectively. Reduction 75%. |
| Raw 1, 3, 10 and filtered 1, 3, missing | Common-valid reduction 0%. Raw-only statistics still retain 10. |
| Duplicate timestamp with conflicting values | Both rows appear in the original export. Identify the resolution policy before any ordered calculation. |
| Exported intervals of 2 s | Nyquist 0.25 Hz regardless of underlying acquisition rate. |
| Fixed causal configuration, overwrite suffix | Identical outputs and flags before the changed sample. Disable full-record auto-calibration in this test. |

## Regression matrix

Run each SG fixture under untouched defaults, manual noise and process settings, short windows, sequential outlier rejection with and without reacquisition, and each supported unit conversion. Compare every window and all seven filters against their respective references. Test the seven legacy methods individually and in parallel. Compare pipeline stages against individually applied transforms. Keep raw input arrays and timestamp strings unchanged.

In browser tests verify both import paths, retained hidden selections, drag resizing, keyboard navigation, synchronized axis ranges, a spike that survives display decimation, event zoom, cancellation and stale job suppression. On Windows run an offline cold start with network access denied except loopback. Exercise all export formats and reopen the session with the same dataset. Check that no network requests leave localhost.

Measure tall and wide files independently. Report actual dimensions, numeric dtype, missing percentage, import duration, first plot latency, filter time, peak resident memory, response bytes, cancel latency and warmed cache latency. Record hardware and package versions. Label generated workloads separately from the supplied recordings.