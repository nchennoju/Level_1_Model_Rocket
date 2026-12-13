import { useEffect, useState } from "react";
import { api, fmt } from "./lib";

type Windows = Record<string, number[]>;
type Mean = {
  offset: number;
  count: number;
  unit: string;
  start: number;
  end: number;
};
export type TareOptions = {
  ids: string[];
  duration: number;
  busy: boolean;
  windows: Windows;
  active: Record<string, Mean>;
  apply: (next: Windows) => void;
};

export function Tare({
  options,
  range,
}: {
  options: TareOptions;
  range: number[];
}) {
  const { duration, ids, busy, windows, active, apply } = options;
  const [target, choose] = useState("");
  const key = ids.includes(target) ? target : "";
  const targets = key ? [key] : ids;
  const [start, from] = useState(""),
    [end, to] = useState("");
  const [response, show] = useState<{
    query: string;
    means?: Record<string, Mean>;
    error?: string;
  }>();
  useEffect(() => {
    const interval = range.length
      ? [Math.max(0, range[0]), Math.min(duration, range[1])]
      : key
        ? windows[key]
        : undefined;
    from(interval ? String(interval[0]) : "");
    to(interval ? String(interval[1]) : "");
  }, [key, range, duration]);
  const interval = [+start, +end];
  const valid =
    targets.length &&
    start !== "" &&
    end !== "" &&
    +start >= 0 &&
    +end >= +start &&
    +end <= duration;
  const query = valid ? JSON.stringify({ ids: targets, interval }) : "";
  useEffect(() => {
    if (!query) return;
    const controller = new AbortController();
    const timer = setTimeout(
      () =>
        api("tare", JSON.parse(query), controller.signal)
          .then((means) => show({ query, means }))
          .catch((e) => {
            if (!controller.signal.aborted) show({ query, error: e.message });
          }),
      200,
    );
    return () => {
      clearTimeout(timer);
      controller.abort();
    };
  }, [query]);
  const result = response?.query === query ? response : undefined;
  function update(clear: boolean) {
    const next = { ...windows };
    for (const k of targets) {
      if (clear) delete next[k];
      else next[k] = interval;
    }
    apply(next);
  }
  return (
    <div style={{ borderBottom: "1px solid var(--line)", flex: "none" }}>
      <div className="toolbar">
        <select
          aria-label="Tare target"
          style={{ maxWidth: 220 }}
          value={key}
          onChange={(e) => choose(e.target.value)}
        >
          <option value="">All selected ({ids.length})</option>
          {ids.map((k) => (
            <option key={k} value={k}>
              {k}
            </option>
          ))}
        </select>
        <label>
          From (s)
          <input
            aria-label="Tare start"
            type="number"
            min={0}
            step="any"
            value={start}
            onChange={(e) => from(e.target.value)}
          />
        </label>
        <label>
          To (s)
          <input
            aria-label="Tare end"
            type="number"
            step="any"
            min={0}
            value={end}
            onChange={(e) => to(e.target.value)}
          />
        </label>
        <button
          className="primary"
          disabled={busy || !result?.means}
          onClick={() => update(false)}
        >
          Apply tare
        </button>
        <button
          disabled={
            busy ||
            !targets.some((k) =>
              Object.prototype.hasOwnProperty.call(windows, k),
            )
          }
          onClick={() => update(true)}
        >
          Clear tare
        </button>
      </div>
      <div
        className="hint"
        style={{
          maxHeight: 105,
          overflow: "auto",
          font: "12px/1.6 var(--mono)",
        }}
      >
        {!valid ? (
          "Box zoom on the plot or enter elapsed seconds within 0 – " +
          duration +
          "."
        ) : result?.error ? (
          <span className="warn">{result.error}</span>
        ) : !result?.means ? (
          "Calculating…"
        ) : (
          "Subtract each mean before filtering · endpoints included"
        )}
        {targets.map((k) => {
          const applied = active[k],
            preview = result?.means?.[k];
          if (!preview && !applied) return null;
          return (
            <div key={k}>
              {k}{" "}
              {preview && (
                <span style={{ color: "var(--a)" }}>
                  {" "}
                  · Mean {fmt(preview.offset)} {preview.unit} · {preview.count}{" "}
                  valid
                </span>
              )}
              {applied && (
                <span>
                  {" "}
                  · Applied {fmt(applied.offset)} {applied.unit} (
                  {fmt(applied.start)} – {fmt(applied.end)} s)
                </span>
              )}
            </div>
          );
        })}
      </div>
    </div>
  );
}
