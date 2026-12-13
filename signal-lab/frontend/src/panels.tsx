import { useMemo, useState } from "react";
import {
  Search,
  ChevronRight,
  SlidersHorizontal,
  Layers,
  RotateCcw,
  Play,
} from "lucide-react";
import { visible, group, paramChange, initial, fmt } from "./lib";
import type { Meta, Spec, Config, Channel } from "./lib";
export function Explorer({
  meta,
  ids,
  set,
  aliases,
  rename,
}: {
  meta: Meta | null;
  ids: string[];
  set: (s: string[]) => void;
  aliases: Record<string, string>;
  rename: (id: string) => void;
}) {
  const [q, search] = useState(""),
    [fold, toggle] = useState<Record<string, boolean>>({});
  const chosen = new Set(ids);
  const list = useMemo(
    () => visible(meta?.channels || [], q, aliases),
    [meta, q, aliases],
  );
  const tree = useMemo(() => {
    const map = new Map<string, Map<string, Channel[]>>();
    for (const c of list) {
      const g = group(c.stem);
      if (!map.has(g)) map.set(g, new Map());
      const m = map.get(g)!;
      if (!m.has(c.stem)) m.set(c.stem, []);
      m.get(c.stem)!.push(c);
    }
    return map;
  }, [list]);
  const branch = (id: string, name: string, n: number, level = 0) => (
    <button
      className="branch"
      style={{ paddingLeft: 9 + level * 14 }}
      onClick={() => toggle({ ...fold, [id]: !fold[id] })}
    >
      <ChevronRight
        size={13}
        style={{ transform: fold[id] ? "" : "rotate(90deg)" }}
      />
      {name}
      <small>{n}</small>
    </button>
  );
  return (
    <aside>
      <h3>
        <Layers /> Data explorer <b>{list.length}</b>
      </h3>
      <div className="search">
        <Search size={15} />
        <input
          placeholder="Search elements"
          value={q}
          onChange={(e) => search(e.target.value)}
        />
      </div>
      <div className="buttons">
        <button onClick={() => set(meta?.channels.map((c) => c.id) || [])}>
          All
        </button>
        <button
          onClick={() => set([...new Set([...ids, ...list.map((c) => c.id)])])}
        >
          Select visible
        </button>
        <button onClick={() => set([])}>Clear</button>
      </div>
      <div className="scroll tree">
        {!list.length && (
          <p>
            {meta
              ? "No matching elements"
              : "Open a recording to browse signals."}
          </p>
        )}
        {[...tree].map(([g, m]) => (
          <div key={g}>
            {branch("g" + g, g, m.size)}
            {!fold["g" + g] &&
              [...m].map(([stem, cs]) => (
                <div key={stem}>
                  {cs.length > 1 &&
                    branch(
                      stem,
                      stem.startsWith(g + ".")
                        ? stem.slice(g.length + 1)
                        : stem,
                      cs.length,
                      1,
                    )}
                  {(!fold[stem] || cs.length === 1) &&
                    cs.map((c) => (
                      <div
                        key={c.id}
                        className={"leaf " + (chosen.has(c.id) ? "chosen" : "")}
                      >
                        <label title={c.id + " • " + c.valid + " valid"}>
                          <input
                            type="checkbox"
                            checked={chosen.has(c.id)}
                            onChange={() => {
                              chosen.has(c.id)
                                ? chosen.delete(c.id)
                                : chosen.add(c.id);
                              set([...chosen]);
                            }}
                          />
                          <span>
                            {aliases[c.id] || (cs.length === 1 ? c.id : c.kind)}
                          </span>
                          {c.constant && <em title="Constant signal">=</em>}
                          {c.valid < meta!.rows && (
                            <em title="Missing values">!</em>
                          )}
                          <small>{c.unit}</small>
                        </label>
                        <button title="Edit alias" onClick={() => rename(c.id)}>
                          ✎
                        </button>
                      </div>
                    ))}
                </div>
              ))}
          </div>
        ))}
      </div>
      <div className="hint">= constant · ! missing · ✎ alias</div>
    </aside>
  );
}

export function Controls({
  specs,
  cfg,
  patch,
  apply,
  auto,
  toggle,
  busy,
}: {
  specs: Spec[];
  cfg: Config;
  patch: (x: Partial<Config>) => void;
  apply: () => void;
  auto: boolean;
  toggle: () => void;
  busy: boolean;
}) {
  const [expanded, open] = useState<Record<string, boolean>>({ kalman: true });
  function update(f: string, k: string, v: any) {
    const params = {
      ...cfg.params,
      [f]: paramChange(cfg.params[f] || {}, k, v),
    };
    patch({
      params,
      ...(["q", "sigma", "R", "auto"].includes(k) ? { preset: "Custom" } : {}),
    });
  }
  return (
    <aside>
      <h3>
        <SlidersHorizontal /> Processing <b>{cfg.filters.length}</b>
      </h3>
      <div className="buttons">
        <select
          value={Number(cfg.pipeline)}
          onChange={(e) => patch({ pipeline: !!+e.target.value })}
        >
          <option value="0">Parallel</option>
          <option value="1">Pipeline</option>
        </select>
        <label>
          <input type="checkbox" checked={auto} onChange={toggle} />
          Auto-apply
        </label>
      </div>
      {cfg.pipeline && (
        <div className="hint">Selection order · {cfg.filters.join(" → ")}</div>
      )}
      <div className="scroll">
        {specs.map((s) => {
          const on = cfg.filters.includes(s.id),
            p = cfg.params[s.id] || {};
          return (
            <div className="filter" key={s.id}>
              <div className="fhead">
                <input
                  aria-label={s.name}
                  type="checkbox"
                  checked={on}
                  onChange={() =>
                    patch({
                      filters: on
                        ? cfg.filters.filter((f) => f !== s.id)
                        : [...cfg.filters, s.id],
                    })
                  }
                />
                <button
                  onClick={() => open({ ...expanded, [s.id]: !expanded[s.id] })}
                >
                  <i style={{ background: s.color }} />
                  {s.name}
                  <small
                    title={
                      s.causal
                        ? "Uses past measurements"
                        : "Uses future samples"
                    }
                  >
                    {s.causal &&
                    !p.offline &&
                    (!(s.id === "kalman") ||
                      (p.auto === false && cfg.preset === "Custom"))
                      ? "Causal"
                      : "Offline"}
                  </small>
                  <ChevronRight
                    size={13}
                    style={{ transform: expanded[s.id] ? "rotate(90deg)" : "" }}
                  />
                </button>
              </div>
              {expanded[s.id] && (
                <div className="params">
                  {["kalman", "rts"].includes(s.id) && (
                    <>
                      <label>
                        Smoothing
                        <select
                          value={cfg.preset}
                          onChange={(e) => patch({ preset: e.target.value })}
                        >
                          {[
                            "Custom",
                            "Responsive",
                            "Light",
                            "Moderate",
                            "Heavy",
                            "Extreme",
                          ].map((x) => (
                            <option key={x}>{x}</option>
                          ))}
                        </select>
                      </label>
                      {((p.auto ?? true) || cfg.preset !== "Custom") && (
                        <small>
                          Offline noise calibration uses the full record. Turn
                          it off for causal operation.
                        </small>
                      )}
                    </>
                  )}
                  {Object.entries(s.params).map(([k, a]) => {
                    const v = p[k] ?? a.default;
                    const disable =
                      ((k === "sigma" || k === "R") &&
                        ((p.auto ?? true) || cfg.preset !== "Custom")) ||
                      (k === "q" && cfg.preset !== "Custom");
                    return (
                      <div key={k}>
                        <label title={a.description}>
                          {a.name} {a.unit}
                          {a.type === "bool" ? (
                            <input
                              type="checkbox"
                              checked={v}
                              onChange={(e) =>
                                update(s.id, k, e.target.checked)
                              }
                            />
                          ) : (
                            <input
                              disabled={disable}
                              type="number"
                              min={a.min}
                              max={a.max}
                              step={a.type === "integer" ? 1 : "any"}
                              value={v}
                              onChange={(e) =>
                                update(
                                  s.id,
                                  k,
                                  e.target.value === "" ? "" : +e.target.value,
                                )
                              }
                            />
                          )}
                        </label>
                        {a.log && !disable && (
                          <input
                            aria-label={a.name + " log scale"}
                            type="range"
                            min={Math.log10(a.min)}
                            max={Math.log10(a.max)}
                            step=".05"
                            value={Math.log10(Math.max(a.min, +v))}
                            onChange={(e) =>
                              update(
                                s.id,
                                k,
                                Number((10 ** +e.target.value).toPrecision(6)),
                              )
                            }
                          />
                        )}
                      </div>
                    );
                  })}
                  <button
                    onClick={() =>
                      patch({
                        params: { ...cfg.params, [s.id]: {} },
                        preset: "Custom",
                      })
                    }
                  >
                    Reset parameters
                  </button>
                </div>
              )}
            </div>
          );
        })}
      </div>
      <div className="buttons">
        <button title="Restore defaults" onClick={() => patch(initial)}>
          <RotateCcw size={14} />
        </button>
        <button className="primary fill" disabled={busy} onClick={apply}>
          <Play size={14} /> Apply filters
        </button>
      </div>
    </aside>
  );
}
export function VarianceOptions({
  cfg,
  patch,
}: {
  cfg: Config;
  patch: (x: Partial<Config>) => void;
}) {
  return (
    <div className="toolbar">
      <label>
        Window{" "}
        <input
          type="number"
          min=".001"
          step="any"
          list="minutes"
          value={cfg.window}
          onChange={(e) => patch({ window: +e.target.value })}
        />{" "}
        min
      </label>
      <datalist id="minutes">
        {[1, 5, 10, 15, 30, 60, 120].map((v) => (
          <option value={v} key={v} />
        ))}
      </datalist>
      <label>
        <input
          type="checkbox"
          checked={cfg.rolling}
          onChange={(e) => patch({ rolling: e.target.checked })}
        />
        Rolling
      </label>
      {cfg.rolling && (
        <label>
          Stride{" "}
          <input
            type="number"
            min=".001"
            step="any"
            value={cfg.stride}
            onChange={(e) => patch({ stride: +e.target.value })}
          />{" "}
          min
        </label>
      )}
      <label>
        <input
          type="checkbox"
          checked={cfg.common}
          onChange={(e) => patch({ common: e.target.checked })}
        />
        Common valid
      </label>
    </div>
  );
}
