export type Field = {
  name: string;
  description: string;
  unit: string;
  type: string;
  min: number;
  max: number;
  default: number | boolean;
  log: boolean;
};
export type Spec = {
  id: string;
  name: string;
  params: Record<string, Field>;
  color: string;
  causal: boolean;
};
export type Channel = {
  id: string;
  stem: string;
  unit: string;
  kind: string;
  valid: number;
  constant: boolean;
};
export type Meta = {
  name: string;
  rows: number;
  sourceRows: number;
  median: number;
  rate: number;
  duration: number;
  validPercent: number;
  irregular: boolean;
  channels: Channel[];
  [key: string]: any;
};
export type Config = {
  filters: string[];
  params: Record<string, Record<string, any>>;
  window: number;
  stride: number;
  rolling: boolean;
  common: boolean;
  mv: boolean;
  pipeline: boolean;
  preset: string;
  [key: string]: any;
};
export const initial: Config = {
  filters: ["kalman", "sma", "ema"],
  params: {},
  window: 30,
  stride: 5,
  rolling: false,
  common: true,
  mv: false,
  pipeline: false,
  preset: "Custom",
};
export const fmt = (v: any) =>
  typeof v === "number"
    ? Number(v.toPrecision(7)).toString()
    : v == null
      ? "—"
      : String(v);
export const group = (s: string) =>
  s.split(/[./:]/).slice(0, -2).join(".") ||
  s.split(/[./:]/).slice(0, -1).join(".") ||
  "Channels";
export function visible(
  list: Channel[],
  text: string,
  aliases: Record<string, string>,
) {
  return list.filter((c) =>
    (c.id + " " + c.kind + " " + (aliases[c.id] || ""))
      .toLowerCase()
      .includes(text.trim().toLowerCase()),
  );
}
export async function api(path: string, body?: any, signal?: AbortSignal) {
  const response = await fetch("/api/" + path, {
    method: body ? "POST" : "GET",
    body: body instanceof File ? body : JSON.stringify(body),
    headers: body instanceof File ? {} : { "Content-Type": "application/json" },
    signal,
  });
  if (!response.ok) {
    const msg = await response.text();
    let body;
    try {
      body = JSON.parse(msg);
    } catch {}
    throw new Error(
      typeof body?.detail === "string" ? body.detail : msg.slice(0, 300),
    );
  }
  return response.json();
}
export function download(
  content: string,
  name: string,
  type = "application/json",
) {
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([content], { type }));
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 10000);
}
export function paramChange(
  prev: Record<string, any>,
  key: string,
  v: any,
): Record<string, any> {
  return {
    ...prev,
    [key]: v,
    ...(key === "sigma"
      ? { R: v * v }
      : key === "R"
        ? { sigma: Math.sqrt(v) }
        : {}),
  };
}
