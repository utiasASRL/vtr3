/**
 * Copyright 2025, Autonomous Space Robotics Lab (ASRL)
 * Licensed under the Apache License, Version 2.0
 *
 * Console state. The browser is the only place robots come together: it opens one
 * Socket.IO connection to each robot's bridge (robot_bridge.py) and merges what they
 * report. Robots to monitor come from ?robots=host1,host2; with none listed the console
 * monitors the robot that served the page, so one robot is just the one-entry case.
 */
import { useEffect, useState } from "react";
import io from "socket.io-client";

import { ZERO_ID, depKey, goalKey, idText, makeId, minorOf, parseIdText, runOf, SPARE_COLORS } from "./util";

const listeners = new Set();
let scheduled = false;
function changed() {
  if (scheduled) return;
  scheduled = true;
  requestAnimationFrame(() => {
    scheduled = false;
    listeners.forEach((fn) => fn({}));
  });
}

export const S = {
  hosts: [],            // monitored hostnames, in display order
  robots: {},           // host -> robot record
  fleet: {},            // config/fleet.yaml: host -> {name, color, adg_id}
  events: new Map(),    // "robot_id:hash" -> {robot_id, hash, t}
  evStyles: new Map(),
  drafts: {},           // host -> new-goal draft
  // moveGraph: {root, dlat, dlng, theta, scale} while the graph is being aligned by hand
  ui: { collapsed: true, picking: null, hoverRobot: null, hoverDep: null, naming: null, confirm: null, toast: null, moveGraph: null },
  t0: Date.now(),
};

export function useStore() {
  const [, set] = useState(null);
  useEffect(() => {
    listeners.add(set);
    return () => listeners.delete(set);
  }, []);
  return S;
}
export const touch = changed;

// ------------------------------------------------------------------ robots
const PORT = window.location.port || "5200";
const bridgeUrl = (host) => `${window.location.protocol}//${host.includes(":") ? host : `${host}:${PORT}`}`;

function newRobot(host) {
  return {
    host, conn: "connecting", lostAt: 0, info: null, online: false,
    graph: null, robot: null, server: null, route: null, mapInfo: null,
    history: [],          // finished goals; server_state only lists queued ones
    cancelled: new Set(), // goals this console cancelled, so they read as cancelled, not done
    clearing: false,
    merge: null,          // {stage: "setup", guess, half} | {stage: "active", window}
    socket: null,
  };
}

export function displayName(r) {
  return S.fleet[r.host]?.name || r.info?.name || r.host;
}
export function robotColor(r) {
  const c = S.fleet[r.host]?.color;
  if (c) return c;
  const used = new Set(S.hosts.map((h) => S.fleet[h]?.color).filter(Boolean));
  const spare = SPARE_COLORS.filter((x) => !used.has(x));
  return spare[S.hosts.indexOf(r.host) % spare.length] || SPARE_COLORS[0];
}
/** ADG robot id; from the fleet config, otherwise the robot's position in the list (marked auto). */
export function adgId(r) {
  const c = S.fleet[r.host];
  return c && c.adg_id !== undefined ? { id: Number(c.adg_id), auto: false } : { id: S.hosts.indexOf(r.host), auto: true };
}
export const robotByAdg = (id) => S.hosts.map((h) => S.robots[h]).find((r) => adgId(r).id === id);

function onServer(r, s) {
  const prev = r.server;
  if (prev) {
    const now = new Set(s.goals.map(goalKey));
    const prevCurrent = goalKey({ id: prev.current_goal_id });
    for (const g of prev.goals) {
      const k = goalKey(g);
      if (now.has(k)) continue;
      const wasCurrent = k === prevCurrent && prev.server_state !== "EMPTY";
      const cancelled = r.clearing || r.cancelled.has(k);
      if (cancelled && !wasCurrent) continue;            // a queued goal that was removed
      r.history.push({ ...g, status: cancelled ? "cancelled" : "done" });
    }
    if (r.history.length > 60) r.history.splice(0, r.history.length - 60);
  }
  r.clearing = false;
  r.server = s;
  // a merge only lives inside the teach goal that started it
  const cur = currentGoal(r);
  if (r.merge && (!cur || cur.type !== "teach")) r.merge = null;
}

function connect(r) {
  const sock = io(bridgeUrl(r.host), { transports: ["websocket", "polling"], reconnection: true, reconnectionDelay: 1000 });
  r.socket = sock;
  sock.on("connect", () => { r.conn = "connected"; changed(); });
  sock.on("disconnect", () => { r.conn = "lost"; r.lostAt = Date.now(); changed(); });
  sock.on("connect_error", () => { if (r.conn !== "lost") { r.conn = r.info ? "lost" : "connecting"; r.lostAt = r.lostAt || Date.now(); } changed(); });
  sock.on("robot/info", (info) => { r.info = info; r.online = info.online; changed(); });
  sock.on("snapshot", (d) => {
    r.info = d.info; r.online = d.info.online;
    if (d.graph) r.graph = indexGraph(d.graph);
    r.robot = d.robot; r.route = d.route; r.mapInfo = d.map_info;
    if (d.server) onServer(r, d.server);
    (d.events || []).forEach(addEvent);
    changed();
  });
  sock.on("graph/state", (g) => { r.graph = indexGraph(g); changed(); });
  sock.on("graph/update", (u) => { if (r.graph) { updateGraph(r.graph, u); changed(); } });
  sock.on("robot/state", (s) => { r.robot = s; changed(); });
  sock.on("route", (rt) => { r.route = rt; changed(); });
  sock.on("server/state", (s) => { onServer(r, s); changed(); });
  sock.on("adg/event", (e) => { addEvent(e); changed(); });
}

function addEvent(e) {
  const k = depKey(e);
  if (!S.events.has(k)) S.events.set(k, { ...e, t: (Date.now() - S.t0) / 1000 });
}

function writeUrl() {
  const url = new URL(window.location.href);
  url.searchParams.set("robots", S.hosts.join(","));
  window.history.replaceState(null, "", url);
}

export function addRobot(hostText) {
  const host = hostText.trim().toLowerCase().replace(/^https?:\/\//, "").replace(/\/.*$/, "");
  if (!host || S.robots[host]) return;
  const r = newRobot(host);
  S.robots[host] = r;
  S.hosts.push(host);
  connect(r);
  writeUrl();
  changed();
}

export function removeRobot(host) {
  const r = S.robots[host];
  if (!r) return;
  r.socket.close();
  delete S.robots[host];
  delete S.drafts[host];
  S.hosts = S.hosts.filter((h) => h !== host);
  if (S.ui.picking && S.ui.picking.host === host) S.ui.picking = null;
  writeUrl();
  changed();
}

export function start() {
  const params = new URL(window.location.href).searchParams;
  // ?view=plans opens with the full plans instead of the robot cards
  if (params.get("view") === "plans") S.ui.collapsed = false;
  const param = params.get("robots");
  const hosts = param ? param.split(",").map((h) => h.trim()).filter(Boolean) : [window.location.hostname];
  fetch("/fleet").then((res) => res.json()).then((d) => { S.fleet = d.robots || {}; changed(); }).catch(() => {});
  hosts.forEach(addRobot);
}

// ------------------------------------------------------------------ commands
export function send(r, name, data = {}) {
  return new Promise((resolve) => {
    if (!r.socket || r.conn !== "connected") { toast(`${displayName(r)} is not connected.`); resolve(false); return; }
    r.socket.timeout(4000).emit(name, data, (err, res) => {
      if (err) { toast(`${displayName(r)} did not answer.`); resolve(false); return; }
      if (!res.ok) toast(`${displayName(r)}: ${res.error}`);
      resolve(res.ok);
    });
  });
}
export function cancelGoal(r, g) {
  r.cancelled.add(goalKey(g));
  return send(r, "command/cancel_goal", { id: g.id });
}
export function clearRobot(r) {
  r.clearing = true;
  return send(r, "command/cancel_goal", { id: ZERO_ID });
}
export function toast(text) {
  S.ui.toast = { text, at: Date.now() };
  changed();
  setTimeout(() => { if (S.ui.toast && Date.now() - S.ui.toast.at >= 4900) { S.ui.toast = null; changed(); } }, 5000);
}

// ------------------------------------------------------------------ goals
export const currentGoal = (r) => {
  const s = r.server;
  if (!s || s.server_state === "EMPTY") return null;
  const k = goalKey({ id: s.current_goal_id });
  return s.goals.find((g) => goalKey(g) === k) || null;
};
export const queuedGoals = (r) => (r.server ? r.server.goals : []);
/** Goals wait for Begin while the mission server is idle. */
export const awaitingBegin = (r) => (r.server && r.server.server_state === "EMPTY" ? r.server.goals.length : 0);

// ------------------------------------------------------------------ graph
function indexGraph(g) {
  const byId = new Map(g.vertices.map((v) => [v.id, v]));
  return { ...g, byId, names: namesOf(g.vertices) };
}
function namesOf(vertices) {
  const names = new Map();
  vertices.forEach((v) => { if (v.name) names.set(v.name.toLowerCase(), v.id); });
  return names;
}
function updateGraph(graph, u) {
  for (const v of [u.vertex_from, u.vertex_to]) {
    if (graph.byId.has(v.id)) Object.assign(graph.byId.get(v.id), v);
    else { graph.vertices.push(v); graph.byId.set(v.id, v); }
  }
  graph.names = namesOf(graph.vertices);
}

/** All robots repeat on one pose graph; show the first one any robot has sent. */
export function sharedGraph() {
  for (const h of S.hosts) if (S.robots[h].graph) return S.robots[h].graph;
  return null;
}
export function vName(id) {
  const v = sharedGraph()?.byId.get(id);
  return v && v.name ? v.name : idText(id);
}
export const vFull = (id) => (vName(id) !== idText(id) ? `${vName(id)} (${idText(id)})` : idText(id));
export function resolveVertex(text) {
  const g = sharedGraph();
  if (!g) throw new Error("No pose graph has been received yet.");
  const t = String(text).trim();
  const id = parseIdText(t);
  if (id !== null && g.byId.has(id)) return id;
  if (g.names.has(t.toLowerCase())) return g.names.get(t.toLowerCase());
  throw new Error(`${t || "(empty)"} is not a vertex or a waypoint name.`);
}
/** A run of vertices centred on the guess; VTR treats the middle one as the guess. */
export function vertexWindow(guess, half) {
  const g = sharedGraph();
  if (!g) return [];
  const run = runOf(guess), m = minorOf(guess), ids = [];
  for (let i = m - half; i <= m + half; i++) if (i >= 0 && g.byId.has(makeId(run, i))) ids.push(makeId(run, i));
  return ids;
}
export const windowGuess = (win) => win[Math.floor(win.length / 2)];
