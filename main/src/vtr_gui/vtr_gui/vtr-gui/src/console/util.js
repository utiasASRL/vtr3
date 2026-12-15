/**
 * Copyright 2025, Autonomous Space Robotics Lab (ASRL)
 * Licensed under the Apache License, Version 2.0
 *
 * Small helpers shared by the console: vertex ids, distances, event badges.
 */

const RUN_SHIFT = 2 ** 32;

/** Vertex ids are (run << 32 | minor); bit operators are 32-bit in JS, so use arithmetic. */
/**
 * How much larger than 1 CSS px the console draws its text and controls: what used to need
 * 150 % browser zoom. The panels are scaled with CSS zoom (--ui-scale); the map's tiles and
 * lines stay at native resolution, and its markers and labels are sized by this instead.
 */
export const UI_SCALE = 1.5;
if (typeof document !== "undefined") document.documentElement.style.setProperty("--ui-scale", String(UI_SCALE));

export const runOf = (id) => Math.floor(id / RUN_SHIFT);
export const minorOf = (id) => id % RUN_SHIFT;
export const makeId = (run, minor) => run * RUN_SHIFT + minor;
export const idText = (id) => `${runOf(id)}-${minorOf(id)}`;

export function parseIdText(text) {
  const m = /^\s*(\d+)\s*-\s*(\d+)\s*$/.exec(text);
  return m ? makeId(Number(m[1]), Number(m[2])) : null;
}

/** Metres between two {lat, lng}; plenty accurate over a pose graph. */
export function distance(a, b) {
  const R = 6371000, toRad = Math.PI / 180;
  const x = (b.lng - a.lng) * toRad * Math.cos(((a.lat + b.lat) / 2) * toRad);
  const y = (b.lat - a.lat) * toRad;
  return Math.hypot(x, y) * R;
}

export const goalKey = (g) => g.id.map((b) => b.toString(16).padStart(2, "0")).join("");
export const ZERO_ID = Array(16).fill(0);
export const depKey = (d) => `${d.robot_id}:${d.hash}`;

// one colour + shape per ⟨robot, hash⟩ event, matched across every lane
const EV_COLORS = ["#e8590c", "#1c7ed6", "#2f9e44", "#ae3ec9", "#e0a100", "#0ca678", "#d6336c", "#7a8794"];
const EV_SHAPES = ["circle", "triangle", "square", "diamond", "star", "hexagon"];
export function eventStyle(styles, key) {
  if (!styles.has(key)) {
    const i = styles.size;
    styles.set(key, { color: EV_COLORS[i % EV_COLORS.length], shape: EV_SHAPES[i % EV_SHAPES.length] });
  }
  return styles.get(key);
}

export const SPARE_COLORS = ["#1a9a9c", "#d0457f", "#b59a12", "#7d63e0", "#3f7fd0", "#5e9a2e", "#c2560c"];

export function fmtTime(seconds) {
  const s = Math.max(0, Math.floor(seconds));
  return `${String(Math.floor(s / 60)).padStart(2, "0")}:${String(s % 60).padStart(2, "0")}`;
}
