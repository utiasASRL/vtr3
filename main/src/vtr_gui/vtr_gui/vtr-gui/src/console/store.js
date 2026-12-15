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
  primary: null,        // the host that served the page; its pose graph is the one shown
  robots: {},           // host -> robot record
  fleet: {},            // config/fleet.yaml: host -> {name, color, adg_id, controllers}
  fleetControllers: [], // config/fleet.yaml: controllers suggested for robots that don't list their own
  events: new Map(),    // "robot_id:hash" -> {robot_id, hash, t}
  evStyles: new Map(),
  drafts: {},           // host -> new-goal draft
  // moveGraph: {root, dlat, dlng, theta, scale} while the graph is being aligned by hand
  ui: { collapsed: true, picking: null, hoverRobot: null, hoverDep: null, naming: null, confirm: null, toast: null, moveGraph: null, setup: null, corridor: null },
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
const hostKey = (host) => (host.includes(":") ? host : `${host}:${PORT}`).toLowerCase();
const pageKey = () => `${window.location.hostname}:${PORT}`.toLowerCase();

function newRobot(host) {
  return {
    host, conn: "connecting", lostAt: 0, info: null, online: false,
    graph: null, robot: null, server: null, route: null, mapInfo: null,
    history: [],          // finished goals; server_state only lists queued ones
    cancelled: new Set(), // goals this console cancelled, so they read as cancelled, not done
    clearing: false,
    adoptSession: false,  // set on reconnecting: the next server state's session is taken as is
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
/**
 * Controllers for the select-controller goal: the fleet config's suggestions for this robot
 * (or for the fleet) first, then the rest of the navigator's whitelist.
 */
export function controllerChoices(r) {
  const own = S.fleet[r.host]?.controllers;
  const suggested = (Array.isArray(own) && own.length ? own : S.fleetControllers).map(String);
  const available = (r.info && r.info.controllers) || [];
  return { suggested, others: available.filter((c) => !suggested.includes(c)) };
}
export const robotByAdg = (id) => S.hosts.map((h) => S.robots[h]).find((r) => adgId(r).id === id);

/**
 * The navigator restarted or unloaded its graph, so its queue is gone: the goal that was
 * running is recorded as cancelled, and goals that hadn't started are dropped.
 */
function endSession(r, prev) {
  const cur = prev.server_state !== "EMPTY" && prev.goals.find((g) => goalKey(g) === goalKey({ id: prev.current_goal_id }));
  if (cur) r.history.push({ ...cur, status: "cancelled" });
  r.cancelled.clear();
}

function onServer(r, s) {
  const prev = r.server;
  // after this console reconnects to the bridge, a different session number may only mean
  // the bridge restarted, so it is taken as is
  const restarted = prev && !r.adoptSession && prev.session !== undefined && s.session !== prev.session;
  r.adoptSession = false;
  if (restarted) endSession(r, prev);
  else if (prev) {
    const now = new Set(s.goals.map(goalKey));
    const prevCurrent = goalKey({ id: prev.current_goal_id });
    for (const g of prev.goals) {
      const k = goalKey(g);
      if (now.has(k)) continue;
      const wasCurrent = k === prevCurrent && prev.server_state !== "EMPTY";
      const cancelled = r.clearing || r.cancelled.has(k);
      // a queued goal removed on its own just leaves the queue; clearing the whole plan
      // keeps every goal it cancelled, struck through, so the plan that was dropped stays visible
      if (cancelled && !wasCurrent && !r.clearing) continue;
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

// Where the robot is along the route it follows (r.routePos, an index into r.route.ids).
// robot_state.index is the vertex it's localized to, and a route can pass a vertex more
// than once (out and back, crossing loops), so take the occurrence nearest where it was.
function trackRoute(r) {
  const ids = r.route && r.route.ids;
  const v = r.robot && r.robot.index;
  if (!ids || ids.length < 2 || v == null || v < 0) return;
  const from = r.routePos == null ? 0 : r.routePos;
  let best = -1;
  for (let j = 0; j < ids.length; j++)
    if (ids[j] === v && (best < 0 || Math.abs(j - from) < Math.abs(best - from) ||
                         (Math.abs(j - from) === Math.abs(best - from) && j > best))) best = j;
  if (best >= 0) r.routePos = best;  // off the route (e.g. on another run's vertex): keep the last
}

function connect(r) {
  const sock = io(bridgeUrl(r.host), { transports: ["websocket", "polling"], reconnection: true, reconnectionDelay: 1000 });
  r.socket = sock;
  sock.on("connect", () => { r.conn = "connected"; r.adoptSession = !!r.server; changed(); });
  sock.on("disconnect", () => { r.conn = "lost"; r.lostAt = Date.now(); changed(); });
  sock.on("connect_error", () => { if (r.conn !== "lost") { r.conn = r.info ? "lost" : "connecting"; r.lostAt = r.lostAt || Date.now(); } changed(); });
  sock.on("robot/info", (info) => { r.info = info; r.online = info.online; changed(); });
  sock.on("snapshot", (d) => {
    r.info = d.info; r.online = d.info.online;
    if (d.graph) r.graph = indexGraph(d.graph);
    r.robot = d.robot; r.route = d.route; r.mapInfo = d.map_info;
    r.routePos = null; trackRoute(r);
    if (d.server) onServer(r, d.server);
    else if (r.server) {   // the graph was unloaded, or a restarted bridge hasn't heard from the navigator yet
      if (!r.adoptSession) endSession(r, r.server);
      r.server = null;
    }
    (d.events || []).forEach(addEvent);
    changed();
  });
  sock.on("graph/state", (g) => { r.graph = indexGraph(g); changed(); });
  sock.on("graph/update", (u) => { if (r.graph) { updateGraph(r.graph, u); changed(); } });
  sock.on("robot/state", (s) => { r.robot = s; trackRoute(r); changed(); });
  sock.on("route", (rt) => { r.route = rt; r.routePos = null; trackRoute(r); changed(); });
  sock.on("map_info", (m) => { r.mapInfo = m; changed(); });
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
  if (!r || host === S.primary) return;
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
  const hosts = param ? param.split(",").map((h) => h.trim().toLowerCase()).filter(Boolean) : [];
  // the robot that served the page is always monitored; its graph is the one shown
  const primary = hosts.find((h) => hostKey(h) === pageKey());
  if (primary) S.primary = primary;
  else { S.primary = window.location.hostname.toLowerCase(); hosts.unshift(S.primary); }
  fetch("/fleet").then((res) => res.json()).then((d) => { S.fleet = d.robots || {}; S.fleetControllers = d.controllers || []; changed(); }).catch(() => {});
  hosts.forEach(addRobot);
}

// ------------------------------------------------------------------ commands
export function send(r, name, data = {}) {
  return new Promise((resolve) => {
    if (!r.socket || r.conn !== "connected") { toast(`${displayName(r)} is not connected.`); resolve(false); return; }
    if (!onPrimaryGraph(r)) { toast(`${displayName(r)} is not on the shown pose graph, so it takes no commands.`); resolve(false); return; }
    r.socket.timeout(4000).emit(name, data, (err, res) => {
      if (err) { toast(`${displayName(r)} did not answer.`); resolve(false); return; }
      if (!res.ok) toast(`${displayName(r)}: ${res.error}`);
      resolve(res.ok);
    });
  });
}
/**
 * A localize goal runs until it is ended. Once the robot has localized, the operator checks
 * the result on the map: accepting it connects the robot to the graph and ends the goal
 * (recorded as done); cancelling rejects it, and the robot is not connected.
 */
export function localizeSucceeded(r) {
  const cur = currentGoal(r);
  return !!(cur && cur.type === "localize" && r.robot && r.robot.valid && r.robot.localized);
}
export const acceptLocalize = (r) => send(r, "command/confirm_localize");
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
  extendActiveRoute(graph, u);
  graph.names = namesOf(graph.vertices);
}
/**
 * An incremental update is a new temporal edge from -> to, being taught now. The navigator
 * appends it to its active routes but only sends them with the next full graph state, so
 * extend them here the same way (GraphMapServer::updateIncrementally), or the path being
 * taught isn't drawn until the teach ends.
 */
export function extendActiveRoute(graph, u) {
  const from = u.vertex_from, to = u.vertex_to;
  const routes = graph.active_routes || (graph.active_routes = []);
  if (!routes.length) routes.push({ type: from.type, ids: [from.id] });
  const last = routes[routes.length - 1];
  if (last.ids[last.ids.length - 1] !== to.id) last.ids.push(to.id);
  if (last.type !== to.type) routes.push({ type: to.type, ids: [to.id] });
}

// ------------------------------------------------------------------ which pose graph
export const primaryRobot = () => (S.primary ? S.robots[S.primary] : null);
export const setupOf = (r) => (r.info && r.info.setup) || { available: false, state: "unknown", status: "", data_dir: "" };
/** Folder of the loaded graph, relative to the robot's graph root, or null. */
export function loadedGraph(r) {
  const s = setupOf(r);
  return s.available && s.data_dir && (s.state === "active" || s.state === "inactive") ? s.data_dir : null;
}
export const baseName = (path) => String(path).replace(/\/+$/, "").split("/").pop();
/**
 * The pose graph's name: its folder's name. Robots keep their own copy of a graph, usually
 * under different roots, so graphs are matched by name. Null if none is loaded or known yet.
 */
export function graphName(r) {
  const s = setupOf(r);
  if (s.available) {
    const d = loadedGraph(r);
    return d ? (d === "." ? baseName(r.graph?.name?.replace(/\/graph\/?$/, "") || ".") : baseName(d)) : null;
  }
  return r.graph && r.graph.name ? baseName(r.graph.name.replace(/\/graph\/?$/, "")) : null;
}
/** The primary robot, or one whose graph has the primary's name. Only these take commands. */
export function onPrimaryGraph(r) {
  if (r.host === S.primary) return true;
  const p = primaryRobot(), name = graphName(r);
  return !!(p && name && name === graphName(p));
}
export const offGraphRobots = () => S.hosts.map((h) => S.robots[h]).filter((r) => !onPrimaryGraph(r));

/** The pose graph shown: the primary robot's, the robot that served the page. */
export function sharedGraph() {
  const p = primaryRobot();
  return p ? p.graph : null;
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
