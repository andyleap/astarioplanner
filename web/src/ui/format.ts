export function fmtDist(m: number): string {
  if (!isFinite(m)) return "∞";
  const a = Math.abs(m);
  if (a >= 1e9) return `${(m / 1e9).toFixed(2)} Gm`;
  if (a >= 1e6) return `${(m / 1e6).toFixed(2)} Mm`;
  if (a >= 1e4) return `${(m / 1e3).toFixed(1)} km`;
  if (a >= 1e3) return `${(m / 1e3).toFixed(2)} km`;
  return `${m.toFixed(0)} m`;
}

export function fmtSpeed(v: number): string {
  if (!isFinite(v)) return "∞";
  return Math.abs(v) >= 1e4 ? `${(v / 1e3).toFixed(2)} km/s` : `${v.toFixed(1)} m/s`;
}

export function fmtForce(n: number): string {
  const a = Math.abs(n);
  if (a >= 1e6) return `${(n / 1e6).toFixed(2)} MN`;
  if (a >= 1e3) return `${(n / 1e3).toFixed(1)} kN`;
  return `${n.toFixed(0)} N`;
}

export function fmtMass(kg: number): string {
  return kg >= 1e3 ? `${(kg / 1e3).toFixed(2)} t` : `${kg.toFixed(0)} kg`;
}

/** Electric energy, joules (the game's battery capacities are in J: a battery holds 12 MJ). */
export function fmtEnergy(j: number): string {
  const a = Math.abs(j);
  if (a >= 1e9) return `${(j / 1e9).toFixed(2)} GJ`;
  if (a >= 1e6) return `${(j / 1e6).toFixed(a >= 1e8 ? 0 : 1)} MJ`;
  if (a >= 1e3) return `${(j / 1e3).toFixed(0)} kJ`;
  return `${j.toFixed(0)} J`;
}

export function fmtAccel(a: number): string {
  return `${a.toFixed(2)} m/s²`;
}

export function fmtDuration(s: number): string {
  if (!isFinite(s)) return "∞";
  const neg = s < 0;
  s = Math.abs(s);
  const d = Math.floor(s / 86400), h = Math.floor((s % 86400) / 3600), m = Math.floor((s % 3600) / 60);
  const sec = s % 60;
  let out: string;
  if (d > 0) out = `${d}d ${h}h ${m}m`;
  else if (h > 0) out = `${h}h ${m}m ${sec.toFixed(0)}s`;
  else if (m > 0) out = `${m}m ${sec.toFixed(0)}s`;
  else out = `${sec.toFixed(1)}s`;
  return neg ? `-${out}` : out;
}

export const fmtDeg = (rad: number) => `${((rad * 180) / Math.PI).toFixed(1)}°`;

export function el<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  attrs: Record<string, string> = {},
  ...children: (Node | string)[]
): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") e.className = v;
    else e.setAttribute(k, v);
  }
  for (const c of children) e.append(c);
  return e;
}

/** "Ion", "Combustion + Monopropellant": readable thruster kinds (ThrusterIon -> Ion). */
export function kindsLabel(kinds: string[]): string {
  return kinds.map((k) => k.replace(/^Thruster/, "")).join(" + ");
}
