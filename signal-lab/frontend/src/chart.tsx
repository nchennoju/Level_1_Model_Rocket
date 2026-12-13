import { useEffect, useState, useRef } from "react";
import { Tare, type TareOptions } from "./tare";
import { Maximize, Scan } from "lucide-react";
import { api, fmt, download } from "./lib";
import type { Spec } from "./lib";
import plotURL from "plotly.js-cartesian-dist-min/plotly-cartesian.min.js?url";
const ready = new Promise<any>((resolve, reject) => {
  const script = document.createElement("script");
  script.src = plotURL;
  script.onload = () => resolve((window as any).Plotly);
  script.onerror = reject;
  document.head.append(script);
});
type Trace = {
  k: string;
  f: string;
  u: string;
  x: number[];
  y: number[];
  stamp?: string[];
  [key: string]: any;
};
export function Plot({
  view,
  revision,
  specs,
  aliases,
  settings,
  error,
  focus,
  tare,
}: {
  view: string;
  revision: number;
  specs: Spec[];
  aliases: Record<string, string>;
  settings: any;
  error: (msg: string) => void;
  focus?: number;
  tare: TareOptions;
}) {
  const [taring, openTare] = useState(false);
  const ref = useRef<HTMLDivElement>(null);
  const [lines, setLines] = useState<Trace[]>([]),
    [metric, measure] = useState("variance"),
    [detail, show] = useState("signal"),
    [group, layout] = useState("Overlay"),
    [raw, toggle] = useState(true),
    [bands, shade] = useState(false),
    [log, scale] = useState(false),
    [variant, change] = useState("Lines");
  const [range, zoom] = useState<number[]>([]),
    [width, resize] = useState(1000);
  async function exportChart() {
    const el = ref.current as any;
    if (!el?.data) return;
    const lib = await (await fetch(plotURL)).text();
    const clean = (x: unknown) => JSON.stringify(x).replaceAll("<", "\\u003c");
    download(
      '<!doctype html><meta charset="utf-8"><title>Signal Lab • Plot</title><style>body{background:#101d2b;margin:0}#plot{height:100vh}</style><div id="plot"></div><script>' +
        lib.replace(/<\/script/gi, "<\\/script") +
        '\n</script><script>Plotly.newPlot("plot",' +
        clean(el.data) +
        "," +
        clean(el.layout) +
        ",{responsive:true,displaylogo:false})</script>",
      "signal-plot.html",
      "text/html",
    );
  }
  const variance = view === "Variance",
    freq = view === "Frequency",
    residual = view === "Residuals";
  const [resample, allow] = useState(false),
    [warning, warn] = useState("");
  const modes = freq
    ? ["FFT", "Welch", "Spectrogram", "Response"]
    : residual
      ? [
          "Residual",
          "Histogram",
          "Autocorrelation",
          "Window variance",
          "Signal + residual",
        ]
      : [
          "signal",
          "rate_per_min",
          "uncertainty",
          "innovation",
          "normalized",
          "NIS",
          "gain",
          "rejected",
          "reacquired",
        ];
  const choice = modes.includes(detail) ? detail : modes[0];
  const seconds = !freq && !["Histogram", "Autocorrelation"].includes(choice);
  const xTitle = freq
    ? choice === "Spectrogram"
      ? "Elapsed (s)"
      : "Frequency (Hz)"
    : choice === "Histogram"
      ? "Residual"
      : choice === "Autocorrelation"
        ? "Lag (samples)"
        : "Elapsed (" + settings.time + ")";
  const div = !seconds
    ? 1
    : settings.time === "h"
      ? 3600
      : settings.time === "min"
        ? 60
        : 1;
  useEffect(() => {
    const el = ref.current!,
      obs = new ResizeObserver(() => {
        resize(el.clientWidth);
        if ((el as any).data)
          ready.then((p) => {
            if (el.isConnected && el.clientWidth && el.clientHeight)
              p.Plots.resize(el).catch((e: Error) => {
                if (el.isConnected && el.clientWidth) error(e.message);
              });
          });
      });
    obs.observe(el);
    return () => {
      obs.disconnect();
      ready.then((p) => p.purge(el));
    };
  }, []);
  useEffect(() => {
    if (view === "Anomalies" && focus !== undefined)
      zoom([Math.max(0, focus - settings.span), focus + settings.span]);
  }, [focus]);
  useEffect(() => {
    const abort = new AbortController();
    const args = new URLSearchParams({
      view,
      measure: metric,
      detail: choice,
      resample: String(resample),
      pixels: String(width),
      lo: String(range[0] ?? -1),
      hi: String(range[1] ?? -1),
      envelope: String(bands),
    });
    const timer = setTimeout(
      () =>
        api("chart?" + args, undefined, abort.signal)
          .then((v) => {
            warn("");
            setLines(v);
          })
          .catch((e) => {
            if (!abort.signal.aborted) {
              setLines([]);
              warn(e.message);
              error(e.message);
            }
          }),
      90,
    );
    return () => {
      clearTimeout(timer);
      abort.abort();
    };
  }, [revision, view, metric, detail, resample, width, range, bands]);
  useEffect(() => {
    let dead = false;
    ready
      .then(async (P) => {
        if (dead) return;
        const el: any = ref.current!;
        const list = lines.filter((t) => raw || t.f !== "raw");
        const key = (t: Trace) =>
          [
            t.u,
            t.axis,
            t.z ? t.k + t.f : "",
            group === "Channel" || group === "Grid"
              ? t.k
              : group === "Filter"
                ? t.f
                : group === "Raw vs filtered"
                  ? t.f === "raw"
                    ? "raw"
                    : "filtered"
                  : "",
          ].join("|");
        const groups = [...new Set(list.map(key))];
        const cols =
          group === "Grid" ? Math.min(settings.cols, groups.length || 1) : 1;
        const rows = Math.ceil(groups.length / cols);
        const obj: any = {
          paper_bgcolor: "#101d2b",
          plot_bgcolor: "#0c1826",
          font: { family: "Consolas,monospace", size: 11, color: "#a6bed5" },
          showlegend: true,
          legend: {
            orientation: "h",
            y: 1.015,
            yanchor: "bottom",
            font: { size: 11 },
          },
          margin: { l: 72, r: 18, b: 48, t: 12 },
          hovermode: "x unified",
          hoversubplots: "axis",
          uirevision: view + revision + group + settings.time + range.join(),
          dragmode: "zoom",
        };
        if (!list.length)
          obj.annotations = [
            {
              text: "No matching traces · check filters and display options",
              showarrow: false,
            },
          ];
        const data = list.map((t) => {
          const i = groups.indexOf(key(t)),
            axis = i ? i + 1 : "",
            r = Math.floor(i / cols),
            c = i % cols;
          const common = {
            gridcolor: "#21364b",
            zerolinecolor: "#37516b",
            automargin: true,
            showspikes: true,
            spikemode: "across",
            spikesnap: "cursor",
            spikecolor: "#93bdcd",
            spikethickness: 1,
          };
          obj["xaxis" + axis] = {
            ...common,
            domain: [c / cols + (c ? 0.055 : 0), (c + 1) / cols],
            anchor: "y" + axis,
            matches: i ? "x" : undefined,
            title: { text: r === rows - 1 ? xTitle : "" },
            range: range.length ? range.map((v) => v / div) : undefined,
          };
          obj["yaxis" + axis] = {
            ...common,
            domain: [
              1 - (r + 1) / rows + (r < rows - 1 ? 0.1 / rows : 0),
              1 - r / rows,
            ],
            anchor: "x" + axis,
            type: log ? "log" : "linear",
            title: { text: t.u || "unitless" },
          };
          const spec = specs.find((s) => s.id === t.f);
          const color =
            settings.colors[t.f] ||
            spec?.color ||
            (t.f === "truth" ? "#ffce62" : "#52e5cf");
          const x = t.x.map((a) => a / div);
          if (settings.absolute && seconds && t.stamp && x.length) {
            const ticks = Array.from(
              { length: Math.min(4, x.length) },
              (_, i) =>
                Math.round(
                  (i * (x.length - 1)) / Math.max(1, Math.min(3, x.length - 1)),
                ),
            );
            Object.assign(obj["xaxis" + axis], {
              tickmode: "array",
              tickvals: ticks.map((j) => x[j]),
              ticktext: ticks.map((j) => t.stamp![j]),
              tickangle: -15,
              title: { text: "Source timestamp" },
            });
          }
          const name =
            (t.peak ? "Peak " + fmt(t.peak) + " Hz · " : "") +
            (aliases[t.k] || t.k) +
            (t.tared ? " · tared" : "") +
            " · " +
            (spec?.name || t.f);
          const base: any = {
            x,
            y: t.y,
            name,
            xaxis: "x" + axis,
            yaxis: "y" + axis,
            mode: "lines",
            type: "scatter",
            line: { color, width: settings.thickness },
            opacity: settings.opacity,
            customdata: t.stamp,
            hovertemplate:
              "%{y:.6g} " +
              t.u +
              (t.stamp ? "<br>%{customdata}" : "") +
              "<extra>" +
              name +
              "</extra>",
          };
          if (t.f === "flag") {
            base.mode = "markers";
            base.marker = { color: "#ff6a67", size: 8, symbol: "diamond-open" };
          }
          if (t.z) {
            base.z = t.z;
            base.type = "heatmap";
            base.hovertemplate = "%{z:.4g} dB";
            base.colorscale = "Viridis";
            delete base.mode;
            base.showscale = false;
          }
          if (choice === "Histogram") {
            base.type = "bar";
            base.marker = { color };
            base.opacity = 0.65;
          }
          if (t.f === "bounds") {
            base.line.width = 0.6;
            base.showlegend = false;
            base.fill = t.fill ? "tonexty" : "none";
            base.fillcolor = "rgba(96,185,255,.14)";
          }
          if (variance && variant === "Bars") {
            base.type = "bar";
            base.marker = { color };
          }
          if (variance && variant === "Heatmap") {
            base.type = "heatmap";
            base.z = [t.y];
            base.y = [name];
            base.colorscale = "Viridis";
            base.hovertemplate = "%{z:.5g} " + t.u;
            delete base.mode;
            obj["yaxis" + axis].type = "category";
          }
          return base;
        });
        if (variance && variant === "Heatmap") {
          const merged: any[] = [];
          for (const axis of new Set(data.map((d) => d.yaxis))) {
            const parts = data.filter((d) => d.yaxis === axis);
            const xs = [...new Set<number>(parts.flatMap((d) => d.x))].sort(
              (a, b) => a - b,
            );
            const matrix = parts.map((d) => {
              const m = new Map(
                d.x.map((x: number, i: number) => [x, d.z[0][i]]),
              );
              return xs.map((x) => m.get(x) ?? null);
            });
            merged.push({
              ...parts[0],
              x: xs,
              y: parts.map((d) => d.name),
              z: matrix,
              showscale: true,
            });
          }
          data.splice(0, data.length, ...merged);
        }
        el.style.minHeight = Math.max(260, rows * 205) + "px";
        el.removeAllListeners?.("plotly_relayout");
        await P.react(el, data, obj, {
          displaylogo: false,
          responsive: false,
          scrollZoom: true,
          modeBarButtonsToRemove: ["select2d", "lasso2d"],
        });
        if (dead) return;
        el.on("plotly_relayout", (e: any) => {
          const k = Object.keys(e).find((k) => /^xaxis\d*\.range\[0\]/.test(k));
          if (k) zoom([e[k] * div, e[k.replace("[0]", "[1]")] * div]);
          else if (
            range.length &&
            Object.keys(e).some((k) => k.endsWith(".autorange"))
          )
            zoom([]);
        });
      })
      .catch((e) => error(e.message));
    return () => {
      dead = true;
    };
  }, [lines, group, raw, log, variant, settings, aliases, choice]);
  return (
    <>
      <div className="toolbar">
        {view === "Signal" && (
          <button
            className={taring ? "primary" : ""}
            onClick={() => openTare(!taring)}
          >
            Tare
            {Object.keys(tare.active).length
              ? " · " + Object.keys(tare.active).length
              : ""}
          </button>
        )}
        {freq && (
          <label title="Explicitly interpolate irregular intervals and missing rows onto a median-interval grid">
            <input
              type="checkbox"
              checked={resample}
              onChange={() => allow(!resample)}
            />
            Linear resample
          </label>
        )}
        {view === "Anomalies" ? (
          <span>Flagged intervals</span>
        ) : variance ? (
          <>
            <select value={metric} onChange={(e) => measure(e.target.value)}>
              {[
                "variance",
                "std",
                "reduction_pct",
                "mad",
                "rms",
                "peak_to_peak",
                "missing_pct",
              ].map((v) => (
                <option key={v}>{v}</option>
              ))}
            </select>
            <select value={variant} onChange={(e) => change(e.target.value)}>
              {["Lines", "Bars", "Heatmap"].map((v) => (
                <option key={v}>{v}</option>
              ))}
            </select>
          </>
        ) : (
          <select
            value={choice}
            onChange={(e) => {
              zoom([]);
              show(e.target.value);
            }}
          >
            {modes.map((v) => (
              <option key={v}>{v}</option>
            ))}
          </select>
        )}
        <select value={group} onChange={(e) => layout(e.target.value)}>
          {["Overlay", "Channel", "Filter", "Grid", "Raw vs filtered"].map(
            (v) => (
              <option key={v}>{v}</option>
            ),
          )}
        </select>
        <label>
          <input type="checkbox" checked={raw} onChange={() => toggle(!raw)} />
          Raw
        </label>
        {view === "Signal" && (
          <label>
            <input
              type="checkbox"
              checked={bands}
              onChange={() => shade(!bands)}
            />
            Bounds
          </label>
        )}
        <label>
          <input type="checkbox" checked={log} onChange={() => scale(!log)} />
          Log
        </label>
        <button
          title="Fit axes"
          onClick={() => {
            zoom([]);
            ready.then((p) =>
              p.relayout(ref.current, {
                "xaxis.autorange": true,
                "yaxis.autorange": true,
              }),
            );
          }}
        >
          <Scan />
        </button>
        <button
          title="Full screen"
          onClick={() =>
            ref.current?.parentElement?.parentElement?.requestFullscreen()
          }
        >
          <Maximize />
        </button>
        {["png", "svg"].map((f) => (
          <button
            key={f}
            onClick={() =>
              ready.then((p) =>
                p.downloadImage(ref.current, {
                  format: f,
                  filename: "signal-lab",
                }),
              )
            }
          >
            {f.toUpperCase()}
          </button>
        ))}
        <button
          title="Export plotted traces as standalone HTML"
          onClick={exportChart}
        >
          HTML
        </button>
      </div>
      {taring && <Tare options={tare} range={range} />}
      {warning && <div className="hint warn">{warning}</div>}
      <div className="plotwrap">
        <div ref={ref} style={{ height: "100%" }} />
      </div>
    </>
  );
}
export function Table({
  kind,
  revision,
  pick,
}: {
  kind: string;
  revision: number;
  pick?: (t: number) => void;
}) {
  if (kind === "signals") return <VirtualSamples revision={revision} />;
  return <PagedTable {...{ kind, revision, pick }} />;
}
function VirtualSamples({ revision }: { revision: number }) {
  const ref = useRef<HTMLDivElement>(null);
  const [base, move] = useState(0),
    [data, setData] = useState<any>(),
    [message, fail] = useState("");
  useEffect(() => {
    const controller = new AbortController();
    const timer = setTimeout(
      () =>
        api(
          "rows?kind=signals&limit=200&offset=" + base,
          undefined,
          controller.signal,
        )
          .then((d) => setData({ ...d, base }))
          .catch((e) => {
            if (!controller.signal.aborted) fail(e.message);
          }),
      40,
    );
    return () => {
      clearTimeout(timer);
      controller.abort();
    };
  }, [revision, base]);
  if (message) return <p className="warn">{message}</p>;
  if (!data) return <p>Loading samples…</p>;
  const jump = (offset: number) => {
    ref.current!.scrollTop = offset * 30;
  };
  const last = data.base + data.rows.length;
  return (
    <>
      <div className="toolbar">
        <input
          aria-label="Jump to row"
          type="range"
          style={{ width: 120 }}
          min="0"
          max={data.total - 1}
          value={base}
          onChange={(e) => jump(+e.target.value)}
        />
        <button disabled={!base} onClick={() => jump(base - 100)}>
          Previous
        </button>
        {data.base + 1} – {last} / {data.total}
        <button disabled={last >= data.total} onClick={() => jump(base + 100)}>
          Next
        </button>
      </div>
      <div
        className="scroll"
        ref={ref}
        onScroll={(e) =>
          move(Math.floor(e.currentTarget.scrollTop / 3000) * 100)
        }
      >
        <table className="virtual">
          <thead>
            <tr>
              {data.columns.map((c: string) => (
                <th key={c}>{c}</th>
              ))}
            </tr>
          </thead>
          <tbody>
            <tr style={{ height: data.base * 30 }} />
            {data.rows.map((row: any[], i: number) => (
              <tr key={data.base + i}>
                {row.map((v, j) => (
                  <td key={j}>{fmt(v)}</td>
                ))}
              </tr>
            ))}
            <tr style={{ height: (data.total - last) * 30 }} />
          </tbody>
        </table>
      </div>
    </>
  );
}
function PagedTable({
  kind,
  revision,
  pick,
}: {
  kind: string;
  revision: number;
  pick?: (t: number) => void;
}) {
  const [sort, order] = useState(""),
    [desc, reverse] = useState(false);
  const [page, go] = useState(0),
    [data, update] = useState<any>();
  useEffect(() => {
    api(
      "rows?kind=" +
        kind +
        "&offset=" +
        page * 100 +
        "&sort=" +
        encodeURIComponent(sort) +
        "&descending=" +
        desc,
    ).then(update);
  }, [page, revision, kind, sort, desc]);
  return data ? (
    <>
      <div className="toolbar">
        <input
          aria-label="Jump to row"
          type="range"
          style={{ width: 100 }}
          min="0"
          max={Math.max(0, Math.ceil(data.total / 100) - 1)}
          value={page}
          onChange={(e) => go(+e.target.value)}
        />
        <button disabled={!page} onClick={() => go(page - 1)}>
          Previous
        </button>
        {page * 100 + 1} – {Math.min(data.total, (page + 1) * 100)} /{" "}
        {data.total}
        <button
          disabled={(page + 1) * 100 >= data.total}
          onClick={() => go(page + 1)}
        >
          Next
        </button>
      </div>
      <div className="scroll">
        <table>
          <thead>
            <tr>
              {data.columns.map((c: string) => (
                <th
                  key={c}
                  onClick={() => {
                    go(0);
                    order(c);
                    reverse(sort === c ? !desc : false);
                  }}
                >
                  {c}
                  {sort === c ? (desc ? " ↓" : " ↑") : ""}
                </th>
              ))}
            </tr>
          </thead>
          <tbody>
            {data.rows.map((row: any[], i: number) => (
              <tr key={i} onClick={() => pick?.(row[1])}>
                {row.map((v, j) => (
                  <td key={j}>{fmt(v)}</td>
                ))}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </>
  ) : null;
}
