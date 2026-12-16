"""Read-only synthetic history and time-matched receiver diagnostics."""

import numpy as np


class Truth:
    def __init__(self, samples, packets):
        data = np.asarray(samples, dtype=float)
        if (data.ndim != 2 or data.shape[1] != 4 or not len(data)
                or not np.isfinite(data).all() or data[0, 0] != 0
                or np.any(np.diff(data[:, 0]) <= 0)):
            raise ValueError("Invalid synthetic truth history")
        self.data = data
        self.t = data[:, 0]
        self.xyz = data[:, 1:].T
        measured = np.array([[r["ts"], r["east_m"], r["north_m"], r["alt_m"]]
                             for r in packets], dtype=float)
        indices = np.searchsorted(self.t, measured[:, 0])
        if (not np.isfinite(measured).all() or indices[0] != 0
                or np.any(indices >= len(data))
                or not np.array_equal(self.t[indices], measured[:, 0])):
            raise ValueError("Synthetic truth must match every received timestamp")
        self.indices = indices
        dx, dy, dz = (measured[:, 1:] - data[indices, 1:]).T
        self.errors = np.array([dz, np.hypot(dx, dy)])
        count = np.arange(1, len(indices) + 1)
        self.rmse = np.sqrt(np.cumsum(self.errors**2, axis=1) / count)

    def count(self, clock):
        return int(np.searchsorted(self.t, clock + 1e-8, side="right"))

    def export(self, clock):
        return self.data[:self.count(clock)].tolist()
