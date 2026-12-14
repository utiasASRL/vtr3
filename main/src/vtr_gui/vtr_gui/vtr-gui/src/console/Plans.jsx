/**
 * Copyright 2025, Autonomous Space Robotics Lab (ASRL)
 * Licensed under the Apache License, Version 2.0
 *
 * Plans panel: collapsed robot cards (default) or one lane per robot with its queue.
 */
import React, { useState } from "react";

import {
  S, touch, send, toast, cancelGoal, clearRobot, addRobot, removeRobot, displayName, robotColor, adgId, robotByAdg,
  currentGoal, queuedGoals, awaitingBegin, localizeSucceeded, acceptLocalize, controllerChoices, vName, vFull, resolveVertex, vertexWindow, windowGuess, sharedGraph,
  graphName, onPrimaryGraph, primaryRobot,
} from "./store";
import { depKey, distance, eventStyle, goalKey } from "./util";
import { clampHalf, corridorHalfWidth, corridorIds, corridorType, graphRoot } from "./PoseGraph";
import { CrashNote, setupOf } from "./Setup";

// ------------------------------------------------------------------ small pieces
const SHAPES = {
  circle: <circle cx="7" cy="7" r="5" />,
  triangle: <path d="M7 1.6 L12.6 12 L1.4 12 Z" />,
  square: <rect x="2" y="2" width="10" height="10" rx="1.2" />,
  diamond: <path d="M7 0.9 L13.1 7 L7 13.1 L0.9 7 Z" />,
  star: <path d="M7 1.2l1.75 3.7 4.05.5-3 2.8.8 4L7 10.25 3.4 12.2l.8-4-3-2.8 4.05-.5z" />,
  hexagon: <path d="M4.1 1.8h5.8L12.8 7l-2.9 5.2H4.1L1.2 7z" />,
};
/** The events a goal names: a wait's or publish's own, and the event that ends any goal early. */
function goalEvents(g) {
  const evs = [];
  if ((g.type === "wait" || g.type === "publish") && g.dependency) evs.push(g.dependency);
  if (g.end_event && g.type !== "wait") evs.push(g.end_event);
  return evs;
}

export function Badge({ dep }) {
  const key = depKey(dep), st = eventStyle(S.evStyles, key), seen = S.events.has(key);
  const src = robotByAdg(dep.robot_id);
  const title = `Event ⟨${dep.robot_id}, ${dep.hash}⟩ from ${src ? displayName(src) : `robot ${dep.robot_id} (not monitored)`} · ${seen ? "published" : "not yet published"}`;
  return (
    <span className="ev" data-dep={key} title={title}
      onMouseEnter={() => { S.ui.hoverDep = key; touch(); }} onMouseLeave={() => { S.ui.hoverDep = null; touch(); }}>
      <svg viewBox="0 0 14 14" role="img" aria-label={title} style={{ color: st.color }} fill={seen ? "currentColor" : "none"} stroke="currentColor" strokeWidth="1.6" strokeLinejoin="round">{SHAPES[st.shape]}</svg>
    </span>
  );
}

function ConnIcon({ r }) {
  const state = r.conn === "connected" ? (r.online ? "up" : "nav") : r.conn;
  const label = { up: "Connected", nav: "Connected, navigator not running", lost: "Connection lost", connecting: "Connecting" }[state];
  const bar = (x, y, h, fill, stroke, dash) => <rect key={x} x={x} y={y} width="2.6" height={h} rx="0.6" fill={fill} stroke={stroke} strokeWidth={stroke === "none" ? 0 : 1} strokeDasharray={dash ? "1.4 1" : undefined} />;
  const bars = (fill, stroke, dash) => [bar(2, 9, 3, fill, stroke, dash), bar(6, 6, 6, fill, stroke, dash), bar(10, 3, 9, fill, stroke, dash)];
  return (
    <span className="conn-ic" title={label}>
      <svg viewBox="0 0 14 14" role="img" aria-label={label}>
        {state === "up" && bars("var(--ok)", "none")}
        {state === "nav" && bars("none", "var(--wait)")}
        {state === "lost" && <>{bars("none", "var(--bad)")}<path d="M1.5 1.5 L12.5 12.5" stroke="var(--bad)" strokeWidth="1.6" strokeLinecap="round" /></>}
        {state === "connecting" && bars("none", "var(--muted)", true)}
      </svg>
    </span>
  );
}

const CHECK = <svg viewBox="0 0 20 20" aria-hidden="true"><path d="M5.5 10.5l3 3 6-7" fill="none" stroke="currentColor" strokeWidth="2.2" strokeLinecap="round" strokeLinejoin="round" /></svg>;

function rowText(g) {
  switch (g.type) {
    case "localize": {
      const w = g.waypoints, guess = w.length ? windowGuess(w) : null;
      return ["Select Robot Position", "", guess !== null ? `Move the robot to ${vFull(guess)}, then search ${w.length} vertices around it` : "Select Robot Position"];
    }
    case "select": return ["Controller", g.controller, `Select controller ${g.controller}`];
    case "repeat": {
      // only a named final waypoint is shown; the whole route is in the tooltip
      const last = g.waypoints.length ? sharedGraph()?.byId.get(g.waypoints[g.waypoints.length - 1]) : null;
      return ["Repeat", last && last.name ? last.name : "", `Repeat to ${g.waypoints.map(vFull).join(" → ")}`];
    }
    case "publish": return ["Emit", "", "Emit an event that other robots can wait for"];
    case "wait": {
      const src = robotByAdg(g.dependency.robot_id);
      return ["Wait for", "", `Wait for an event from ${src ? displayName(src) : `robot #${g.dependency.robot_id}`}`];
    }
    case "pause": return ["Wait", "", "Wait until cancelled"];
    case "teach": return ["Teach", "", "Teach a new run"];
    default: return [g.type, "", g.type];
  }
}

function pill(r) {
  if (r.conn === "connecting") return ["Connecting", "idle"];
  if (r.conn === "lost") return ["Link lost", "bad"];
  if (!r.online) {
    const st = setupOf(r);
    if (st.error) return [st.available ? "Crashed" : "Restarting", "bad"];
    if (st.available) return st.state === "unconfigured" ? ["No graph", "idle"] : ["Loading graph", "pause"];
    return ["Navigator off", "bad"];
  }
  const s = r.server;
  if (!s) return ["Idle", "idle"];
  if (s.server_state === "CRASHED") return ["Crashed", "bad"];
  if (s.server_state === "PAUSED" || s.server_state === "PENDING_PAUSE") return ["Paused", "pause"];
  if (s.server_state === "EMPTY") return s.goals.length ? ["Ready", "idle"] : ["Idle", "idle"];
  const cur = currentGoal(r);
  if (!cur) return ["Running", "ok"];
  if (cur.type === "localize") return localizeSucceeded(r) ? ["Check position", "wait"] : ["Localizing", "ok"];
  if (cur.type === "teach") {
    if (r.merge && r.merge.stage === "active") return r.robot && r.robot.target_localized ? ["Confirm merge", "wait"] : ["Merging", "pause"];
    return ["Teaching", "ok"];
  }
  if (cur.type === "wait") return S.events.has(depKey(cur.dependency)) ? ["Running", "ok"] : ["Waiting", "wait"];
  if (cur.type === "pause") return ["Waiting", "wait"];
  return ["Running", "ok"];
}

function where(r) {
  const rs = r.robot;
  if (!rs || !rs.valid) return "No Position";
  if (!rs.localized) return "Not Localized";
  return "Localized";
}

function confirmArmed(id) { return S.ui.confirm && S.ui.confirm.id === id && S.ui.confirm.until > Date.now(); }
function ClearButton({ id, label, onClear, disabled }) {
  const armed = confirmArmed(id);
  return (
    <button className={"btn small " + (armed ? "confirm" : "danger")} disabled={disabled}
      onClick={() => {
        if (confirmArmed(id)) { S.ui.confirm = null; onClear(); }
        else { S.ui.confirm = { id, until: Date.now() + 3000 }; setTimeout(touch, 3050); }
        touch();
      }}>{armed ? "Confirm" : label}</button>
  );
}

// ------------------------------------------------------------------ merge
function mergeInfo(r) {
  const m = r.merge;
  if (!m) return null;
  if (m.stage === "setup") return "Merge: pick a guess on the pose graph";
  const rs = r.robot, g = sharedGraph();
  if (rs && rs.valid && rs.target_valid && rs.target_localized) {
    const d = distance({ lat: rs.lat, lng: rs.lng }, { lat: rs.target_lat, lng: rs.target_lng });
    return <>Proposed closure, {d.toFixed(1)} m away</>;
  }
  let near = null;
  if (rs && rs.valid && g) for (const id of m.window) {
    const v = g.byId.get(id);
    if (!v) continue;
    const d = distance({ lat: rs.lat, lng: rs.lng }, v);
    if (!near || d < near.d) near = { id, d };
  }
  return <>No match yet{near ? <> · nearest <span className="mono">{vName(near.id)}</span> {near.d.toFixed(1)} m</> : null}</>;
}

function MergeControls({ r }) {
  const cur = currentGoal(r);
  if (!cur || cur.type !== "teach" || r.conn !== "connected" || !r.online) return null;
  const m = r.merge;
  const info = mergeInfo(r);
  let buttons = null;
  if (!m) {
    buttons = <>
      <button className="btn small" title="Look for a loop closure with the existing pose graph" onClick={() => {
        S.hosts.forEach((h) => { const x = S.robots[h]; if (x.merge && x.merge.stage === "setup") x.merge = null; });
        r.merge = { stage: "setup", guess: null, half: 5 };
        S.ui.picking = { host: r.host, field: "merge", onPick: (id) => { if (r.merge && r.merge.stage === "setup") { r.merge.guess = id; touch(); } } };
        touch();
      }}>Merge…</button>
      <button className="btn small" title="End this teach and keep the new run without a loop closure"
        onClick={() => send(r, "command/cancel_goal", { id: cur.id })}>Finish</button>
    </>;
  } else if (m.stage === "active") {
    const found = r.robot && r.robot.target_localized;
    buttons = <>
      <button className="btn small primary" disabled={!found} title="Add the closure edge and finish this teach"
        onClick={async () => { if (await send(r, "command/confirm_merge")) { r.merge = null; touch(); } }}>Accept</button>
      <button className="btn small" title="Drop this proposal and keep teaching"
        onClick={async () => { if (await send(r, "command/continue_teach")) { r.merge = null; touch(); } }}>Reject</button>
    </>;
  }
  return <>{info && <div className="merge-st">{info}</div>}{buttons && <div className="lane-actions">{buttons}</div>}</>;
}

export function MergeSetupBar() {
  const r = S.hosts.map((h) => S.robots[h]).find((x) => x.merge && x.merge.stage === "setup");
  if (!r) return null;
  const m = r.merge;
  const win = m.guess !== null ? vertexWindow(m.guess, m.half) : [];
  const eff = win.length ? windowGuess(win) : null;
  const cancel = () => { r.merge = null; S.ui.picking = null; touch(); };
  return (
    <span className="mergebar">
      <b>Merge {displayName(r)}</b>
      <span className="note">{eff !== null ? <>guess <span className="mono">{vName(eff)}</span>{eff !== m.guess ? " (window clipped at the run's end)" : ""}</> : "click the vertex it is probably near"}</span>
      <span className="stepper">window ±
        <button className="btn small" aria-label="Smaller window" onClick={() => { m.half = Math.max(1, m.half - 1); touch(); }}>−</button>
        <span className="mono">{m.half}</span>
        <button className="btn small" aria-label="Larger window" onClick={() => { m.half = Math.min(30, m.half + 1); touch(); }}>+</button>
      </span>
      <button className="btn small primary" disabled={eff === null} onClick={async () => {
        if (await send(r, "command/start_merge", { window: win })) { r.merge = { stage: "active", window: win }; S.ui.picking = null; touch(); }
      }}>Start merge</button>
      <button className="btn small" onClick={cancel}>Cancel</button>
    </span>
  );
}

// ------------------------------------------------------------------ move graph (manual alignment)
export function startMoveGraph() {
  const g = sharedGraph();
  if (!g || !g.vertices.length) return;
  const root = graphRoot(g);
  S.ui.picking = null; S.ui.naming = null; S.ui.corridor = null;
  S.ui.moveGraph = { root: { lat: root.lat, lng: root.lng }, dlat: 0, dlng: 0, theta: 0, scale: 1 };
  touch();
}

/** Two map alignments differ by more than about a centimetre, a hundredth of a degree or 1e-4 in scale. */
function alignmentDiffers(a, b) {
  if (!a || !b) return false;
  const cl = Math.cos((a.lat * Math.PI) / 180);
  return Math.hypot((a.lat - b.lat) * 111320, (a.lng - b.lng) * 111320 * cl) > 0.01
    || Math.abs(a.theta - b.theta) > 1.7e-4 || Math.abs(a.scale - b.scale) > 1e-4;
}

export function MoveGraphBar() {
  const mg = S.ui.moveGraph;
  if (!mg) return null;
  const cl = Math.cos((mg.root.lat * Math.PI) / 180);
  const shift = Math.hypot(mg.dlat * 111320, mg.dlng * 111320 * cl);
  const deg = (mg.theta * 180) / Math.PI;
  const changed = shift > 0.005 || Math.abs(deg) > 0.01 || Math.abs(mg.scale - 1) > 1e-4;
  const base = primaryRobot()?.mapInfo;
  const live = S.hosts.map((h) => S.robots[h]).filter((r) => r.conn === "connected" && r.online && onPrimaryGraph(r));
  // robots whose copy of the graph sits differently on the map from the one shown
  const drifted = base && base.set ? live.filter((r) => r.host !== S.primary && alignmentDiffers(r.mapInfo, base)) : [];
  const cancel = () => { S.ui.moveGraph = null; touch(); };
  const apply = async () => {
    if (!live.length) { toast("No robot is connected to move the graph on."); return; }
    if (!base || !base.set) { toast(`${displayName(primaryRobot())} has not reported where its graph sits on the map.`); return; }
    // every robot keeps its own copy of the graph; each is given the same absolute alignment,
    // the shown graph's plus this move, so copies that had drifted apart line up again
    const data = { lat: base.lat + mg.dlat, lng: base.lng + mg.dlng, theta: base.theta + mg.theta, scale: base.scale * mg.scale };
    const ok = await Promise.all(live.map((r) => send(r, "command/move_graph", data)));
    if (ok.every(Boolean)) cancel();
  };
  return (
    <span className="mergebar">
      <b>Move graph</b>
      <span className="note">drag the centre to move it, the top handle to rotate, the side handle to scale</span>
      <span className="mono">{shift.toFixed(2)} m · {deg >= 0 ? "+" : ""}{deg.toFixed(1)}° · ×{mg.scale.toFixed(3)}</span>
      {drifted.length > 0 && <span className="err" title="Apply gives every robot the alignment shown here">
        {drifted.map(displayName).join(", ")} {drifted.length > 1 ? "are" : "is"} aligned differently; Apply lines {drifted.length > 1 ? "them" : "it"} up</span>}
      <button className="btn small primary" disabled={!changed && !drifted.length} onClick={apply}>Apply</button>
      <button className="btn small" disabled={!changed} onClick={() => { Object.assign(mg, { dlat: 0, dlng: 0, theta: 0, scale: 1 }); touch(); }}>Reset</button>
      <button className="btn small" onClick={cancel}>Cancel</button>
    </span>
  );
}

// ------------------------------------------------------------------ waypoint names
export function NameBar() {
  const n = S.ui.naming;
  if (!n) return null;
  const done = () => { S.ui.naming = null; if (S.ui.picking && S.ui.picking.field === "name") S.ui.picking = null; touch(); };
  const broadcast = async (data) => {
    const live = S.hosts.map((h) => S.robots[h]).filter((r) => r.conn === "connected" && r.online && onPrimaryGraph(r));
    if (!live.length) { n.error = "No robot is connected to save the name."; touch(); return; }
    // every robot keeps its own copy of the pose graph, so each one gets the name
    await Promise.all(live.map((r) => send(r, "command/update_waypoint", data)));
    S.ui.naming = { vertex: null, value: "", error: "" }; touch();
  };
  const save = () => {
    const name = n.value.trim(), g = sharedGraph();
    if (!name) return broadcast({ vertex_id: n.vertex, remove: true });
    if (!/^[A-Za-z0-9_][A-Za-z0-9_\- ]{0,31}$/.test(name)) { n.error = "Use letters, digits, spaces, - or _, up to 32 characters."; touch(); return; }
    if (/^\d+\s*-\s*\d+$/.test(name)) { n.error = "A name can't look like a vertex id."; touch(); return; }
    const other = g && g.names.get(name.toLowerCase());
    if (other !== undefined && other !== n.vertex) { n.error = `${name} already names another vertex.`; touch(); return; }
    broadcast({ vertex_id: n.vertex, name });
  };
  const existing = n.vertex !== null && sharedGraph()?.byId.get(n.vertex)?.name;
  return (
    <span className="mergebar">
      {n.vertex === null
        ? <><b>Name Waypoints</b><span className="note">click a vertex on the pose graph</span></>
        : <><b>Name</b><span className="mono">{vFull(n.vertex)}</span>
          <label className="sr" htmlFor="wpNameInput">Waypoint name</label>
          <input id="wpNameInput" autoFocus value={n.value} placeholder="e.g. junction" autoComplete="off"
            onChange={(e) => { n.value = e.target.value; n.error = ""; touch(); }}
            onKeyDown={(e) => { if (e.key === "Enter") save(); if (e.key === "Escape") done(); }} />
          <button className="btn small primary" onClick={save}>Save</button>
          {existing && <button className="btn small danger" onClick={() => broadcast({ vertex_id: n.vertex, remove: true })}>Remove name</button>}
        </>}
      <button className="btn small" onClick={done}>Done</button>
      {n.error && <span className="err">{n.error}</span>}
    </span>
  );
}
export function startNaming() {
  S.ui.moveGraph = null; S.ui.corridor = null;
  S.ui.naming = { vertex: null, value: "", error: "" };
  S.ui.picking = { host: null, field: "name", onPick: (id) => { S.ui.naming = { vertex: id, value: sharedGraph()?.byId.get(id)?.name || "", error: "" }; touch(); } };
  touch();
}

// ------------------------------------------------------------------ corridor width
export function startCorridor() {
  S.ui.moveGraph = null; S.ui.naming = null;
  S.ui.corridor = { center: null, half: "5", width: "1.0", whole: false, error: "" };
  S.ui.picking = { host: null, field: "corridor", onPick: (id) => {
    const c = S.ui.corridor;
    if (c) { c.center = id; c.whole = false; c.error = ""; touch(); }
  } };
  touch();
}

export function CorridorBar() {
  const c = S.ui.corridor;
  if (!c) return null;
  const done = () => { S.ui.corridor = null; if (S.ui.picking && S.ui.picking.field === "corridor") S.ui.picking = null; touch(); };
  const ids = corridorIds(c);
  const snap = corridorType(c.width);
  const g = sharedGraph();
  const now = [...new Set(ids.map((id) => corridorHalfWidth(g?.byId.get(id)?.type)))].sort((a, b) => a - b);
  const set = (patch) => { Object.assign(c, patch, { error: "" }); touch(); };
  const apply = async () => {
    if (!snap) { c.error = "Enter a half-width in metres."; touch(); return; }
    const live = S.hosts.map((h) => S.robots[h]).filter((r) => r.conn === "connected" && r.online && onPrimaryGraph(r));
    if (!live.length) { c.error = "No robot is connected to set the corridor on."; touch(); return; }
    // every robot keeps its own copy of the pose graph, so each one gets the change
    const ok = await Promise.all(live.map((r) => send(r, "command/annotate_route", { ids, type: snap.type })));
    if (ok.every(Boolean)) toast(`Corridor set to ${snap.width} m each side on ${ids.length} vertices`);
  };
  return (
    <span className="mergebar">
      <b>Corridor width</b>
      {c.whole
        ? <span className="note">whole graph</span>
        : c.center === null
          ? <span className="note">click a vertex on the pose graph, or</span>
          : <span className="stepper">around <span className="mono">{vFull(c.center)}</span>,
            <label className="sr" htmlFor="cwHalf">Vertices each side</label>
            <input id="cwHalf" className="mono narrow" value={c.half} inputMode="numeric" onChange={(e) => set({ half: e.target.value })} />
            each side</span>}
      <button className={"btn small" + (c.whole ? " on" : "")} aria-pressed={c.whole}
        title="Set the corridor on every vertex of the pose graph" onClick={() => set({ whole: !c.whole })}>Whole graph</button>
      <label htmlFor="cwWidth" className="stepper" title="How far the robot may stray from the taught path, to either side">half-width</label>
      <input id="cwWidth" className="mono narrow" value={c.width} inputMode="decimal" autoComplete="off"
        onChange={(e) => set({ width: e.target.value })} onKeyDown={(e) => { if (e.key === "Enter" && ids.length) apply(); if (e.key === "Escape") done(); }} />
      <span className="note">{snap ? (Math.abs(snap.width - parseFloat(c.width)) > 1e-9 ? `m → ${snap.width} m (nearest the navigator supports)` : "m") : "m"}</span>
      {ids.length > 0 && <span className="note">{ids.length} vertices, now {now.length > 1 ? `${now[0]}–${now[now.length - 1]}` : now[0]} m</span>}
      <button className="btn small primary" disabled={!ids.length || !snap} onClick={apply}>Apply</button>
      <button className="btn small" onClick={done}>Done</button>
      {c.error && <span className="err">{c.error}</span>}
    </span>
  );
}

// ------------------------------------------------------------------ goal rows
function GoalRow({ r, g, status, staged }) {
  const cur = status === "active";
  const waiting = cur && g.type === "wait" && !S.events.has(depKey(g.dependency));
  const cls = status === "done" ? "done" : status === "cancelled" ? "cancelled" : cur ? (waiting ? "waiting" : "active") : staged ? "pending staged" : "pending";
  const [kind, detail, full] = rowText(g);
  const timing = (g.pause_before ? `, wait ${g.pause_before} s first` : "") + (g.pause_after ? `, hold ${g.pause_after} s after` : "");
  const phase = cur && r.server ? ` · ${waiting ? "waiting" : r.server.current_goal_state.toLowerCase()}` : "";
  let prog = null;
  if (cur && g.type === "repeat" && r.route && r.route.ids.length > 1 && r.robot && r.robot.index >= 0) {
    prog = <div className="prog"><i style={{ width: `${Math.min(100, (100 * r.robot.index) / (r.route.ids.length - 1))}%` }} /></div>;
  }
  const hl = S.ui.hoverDep && goalEvents(g).some((d) => depKey(d) === S.ui.hoverDep);
  const hlColor = hl ? eventStyle(S.evStyles, S.ui.hoverDep).color : undefined;
  return (
    <li className={`goal ${cls}${hl ? " hl" : ""}`} style={hl ? { "--hl": hlColor } : undefined} title={full + timing + phase}>
      <span className="st">{status === "done" ? CHECK : null}</span>
      <span className="gtxt"><b>{kind}</b>{detail ? <> <span className="mono">{detail}</span></> : null}</span>
      <span className="end">
        {(g.type === "wait" || g.type === "publish") && <Badge dep={g.dependency} />}
        {g.end_event && g.type !== "wait" && <span className="until" title="Ends early, as done, once this event is received">until <Badge dep={g.end_event} /></span>}
        {(cur || status === "pending") && r.conn === "connected" && (cur && g.type === "localize" && localizeSucceeded(r)
          ? <>
              <button className="x ok" aria-label="Accept the position" title="The robot is where the map shows it: accept, connecting it to the graph" onClick={() => acceptLocalize(r)}>{CHECK}</button>
              <button className="x" aria-label="Reject the position" title="Wrong place: reject without connecting it to the graph" onClick={() => cancelGoal(r, g)}>×</button>
            </>
          : <button className="x" aria-label={`${cur ? "Cancel" : "Remove"} ${kind}`} title={cur ? "Cancel the current goal" : "Remove from queue"}
            onClick={() => cancelGoal(r, g)}>×</button>)}
      </span>
      {prog}
    </li>
  );
}

function goalList(r) {
  const cur = currentGoal(r), curKey = cur ? goalKey(cur) : null;
  const staged = awaitingBegin(r) > 0;
  return [
    ...r.history.map((g) => ({ g, status: g.status, staged: false })),
    ...queuedGoals(r).map((g) => ({ g, status: goalKey(g) === curKey ? "active" : "pending", staged })),
  ];
}

// ------------------------------------------------------------------ new-goal form
// goals a plan can add; pause goals (from scripts) still display but aren't offered
const TYPES = [["teach", "TEACH"], ["repeat", "REPEAT"], ["localize", "SELECT ROBOT POSITION"],
  ["select", "SELECT CONTROLLER"], ["publish", "EMIT EVENT"], ["wait", "WAIT FOR EVENT"]];

function draftOf(r) {
  if (!S.drafts[r.host]) {
    S.drafts[r.host] = { type: "", wps: [], wpInput: "", vertex: "", half: "5", controller: "",
      depKey: "", before: "0", after: "0", error: "" };
  }
  return S.drafts[r.host];
}
function nextHash(r) {
  // unused by this robot's plan and by any event it has already published (they're replayed)
  const me = adgId(r).id;
  const used = new Set([...r.history, ...queuedGoals(r)].filter((g) => g.type === "publish").map((g) => g.dependency.hash));
  for (const e of S.events.values()) if (e.robot_id === me) used.add(e.hash);
  let h = 0; while (used.has(h)) h++; return h;
}

function NewGoal({ r }) {
  const d = draftOf(r), id = `ng-${r.host}`;
  const set = (patch) => { Object.assign(d, patch); touch(); };
  const off = r.conn !== "connected" || !r.online;
  const picking = S.ui.picking && S.ui.picking.host === r.host && (S.ui.picking.field === "waypoints" || S.ui.picking.field === "vertex");
  const startPick = (field) => {
    S.ui.picking = { host: r.host, field, onPick: (vid) => {
      if (field === "waypoints") set({ wps: [...d.wps, vid], error: "" });
      else { set({ vertex: vName(vid), error: "" }); S.ui.picking = null; touch(); }
    } };
    touch();
  };
  const pick = (field) => {
    if (picking) { S.ui.picking = null; touch(); return; }
    startPick(field);
  };
  // repeat and localize start out picking on the map, unless another map tool is in use
  const pickByDefault = (type) => {
    const field = type === "repeat" ? "waypoints" : type === "localize" ? "vertex" : null;
    const busy = S.ui.moveGraph || S.ui.naming || S.ui.corridor || (S.ui.picking && S.ui.picking.host !== r.host);
    if (field && !busy) startPick(field);
  };
  const addWp = () => { try { set({ wps: [...d.wps, resolveVertex(d.wpInput)], wpInput: "", error: "" }); } catch (e) { set({ error: e.message }); } };
  const ctl = controllerChoices(r);

  const submit = async () => {
    const num = (s, name) => { const n = Number(s); if (s === "" || !isFinite(n) || n < 0) throw new Error(`${name} must be zero or a positive number.`); return n; };
    let goal;
    try {
      if (d.type === "repeat") {
        const wps = [...d.wps, ...(d.wpInput.trim() ? [resolveVertex(d.wpInput)] : [])];
        if (!wps.length) throw new Error("Add at least one waypoint.");
        goal = { type: "repeat", waypoints: wps, pause_before: num(d.before, "Wait before"), pause_after: num(d.after, "Hold after") };
      } else if (d.type === "localize") {
        const win = vertexWindow(resolveVertex(d.vertex), clampHalf(d.half));
        if (win.length < 2) throw new Error("The search window needs at least two vertices.");
        goal = { type: "localize", waypoints: win };
      } else if (d.type === "select") {
        if (!d.controller) throw new Error("Choose a controller.");
        goal = { type: "select", controller: d.controller };
      } else if (d.type === "publish") goal = { type: "publish", dependency: { robot_id: adgId(r).id, hash: nextHash(r) } };
      else if (d.type === "wait") {
        const dep = knownEvents().find(([k]) => k === d.depKey);
        if (!dep) throw new Error("Choose the event to wait for.");
        goal = { type: "wait", dependency: { robot_id: dep[1].robot_id, hash: dep[1].hash } };
      }
      else goal = { type: d.type };
    } catch (e) { set({ error: e.message }); return; }
    if (await send(r, "command/add_goal", goal)) {
      // back to a closed "Add a goal…" row
      set({ type: "", wps: [], wpInput: "", vertex: "", depKey: "", error: "" });
      if (S.ui.picking && S.ui.picking.host === r.host) { S.ui.picking = null; touch(); }
    }
  };

  const pickBtn = (field) => <button type="button" className={`btn small block ${picking ? "on" : ""}`} onClick={() => pick(field)}>{picking ? "Done picking" : "Pick on map"}</button>;
  return (
    <div className={`new-goal${d.type ? " open" : ""}${off ? " off" : ""}`}>
      <div className="ng-row">
        <span className="plus" aria-hidden="true">+</span>
        <label className="sr" htmlFor={`${id}-t`}>New goal type</label>
        <select className="ng-type" id={`${id}-t`} value={d.type} disabled={off} onChange={(e) => {
          if (S.ui.picking && S.ui.picking.host === r.host) S.ui.picking = null;
          set({ type: e.target.value, error: "" });
          pickByDefault(e.target.value);
        }}>
          <option value="">Add a goal…</option>
          {TYPES.map(([v, l]) => <option key={v} value={v}>{l}</option>)}
        </select>
      </div>
      {d.type && <div className="ng-fields">
        {d.type === "repeat" && <div className="field">
          <span className="flabel">Waypoints, in order</span>
          <ol className="wps">
            {d.wps.length ? d.wps.map((w, i) => (
              <li className="wp" key={i} title={vFull(w)}><span className="n">{i + 1}</span><span className="mono">{vName(w)}</span>
                <button type="button" aria-label={`Remove waypoint ${vName(w)}`} onClick={() => set({ wps: d.wps.filter((_, j) => j !== i) })}>×</button></li>
            )) : <li className="none">No waypoints yet.</li>}
          </ol>
          <div className="inl">
            <label className="sr" htmlFor={`${id}-wp`}>Add a waypoint vertex</label>
            <input className="mono" id={`${id}-wp`} value={d.wpInput} placeholder="0-15 or name" list="wpNames" disabled={off}
              onChange={(e) => set({ wpInput: e.target.value })} onKeyDown={(e) => { if (e.key === "Enter") { e.preventDefault(); addWp(); } }} />
            <button type="button" className="btn small" disabled={off} onClick={addWp}>Add</button>
          </div>
          {pickBtn("waypoints")}
        </div>}
        {d.type === "localize" && <>
          <div className="field"><label htmlFor={`${id}-v`}>Move robot to</label>
            <input className="mono" id={`${id}-v`} value={d.vertex} placeholder="0-0 or name" list="wpNames" disabled={off} onChange={(e) => set({ vertex: e.target.value })} />
            {pickBtn("vertex")}</div>
          <div className="field"><label htmlFor={`${id}-lh`}>Search window, ± vertices</label>
            <input className="mono" id={`${id}-lh`} value={d.half} inputMode="numeric" disabled={off} onChange={(e) => set({ half: e.target.value })} /></div>
        </>}
        {d.type === "select" && <div className="field"><label htmlFor={`${id}-c`}>Controller</label>
          {ctl.suggested.length || ctl.others.length
            ? <select id={`${id}-c`} value={d.controller} disabled={off} onChange={(e) => set({ controller: e.target.value })}>
                <option value="">Choose…</option>
                {ctl.suggested.map((c) => <option key={c}>{c}</option>)}
                {ctl.others.length > 0 && (ctl.suggested.length
                  ? <optgroup label="Other controllers">{ctl.others.map((c) => <option key={c}>{c}</option>)}</optgroup>
                  : ctl.others.map((c) => <option key={c}>{c}</option>))}
              </select>
            : <input className="mono" id={`${id}-c`} value={d.controller} placeholder="controller name" disabled={off} onChange={(e) => set({ controller: e.target.value })} />}
        </div>}
        {d.type === "publish" && <>
          <div className="field"><span className="lbl">Emits</span>
            <span className="ev-new"><Badge dep={{ robot_id: adgId(r).id, hash: nextHash(r) }} /> a new event from {displayName(r)}</span></div>
          <div className="hint">Other robots can then wait for it.</div>
        </>}
        {d.type === "wait" && <>
          <div className="field"><span className="lbl" id={`${id}-ev`}>Event</span>
            {knownEvents().length
              ? <div className="ev-pick" role="radiogroup" aria-labelledby={`${id}-ev`}>
                  {knownEvents().map(([k, dep]) => {
                    const src = robotByAdg(dep.robot_id);
                    return <button type="button" key={k} role="radio" aria-checked={d.depKey === k} disabled={off}
                      className={"ev-opt" + (d.depKey === k ? " sel" : "")} onClick={() => set({ depKey: k, error: "" })}>
                      <Badge dep={dep} /><span>{src ? displayName(src) : `#${dep.robot_id}`}</span></button>;
                  })}
                </div>
              : <div className="hint">No events yet. Add an EMIT EVENT goal to another robot's plan first.</div>}
          </div>
        </>}
        {d.type === "teach" && <div className="hint">Records a new run from here until you finish it.</div>}
        {d.type === "repeat" && <div className="pair">
          <div className="field"><label htmlFor={`${id}-b`}>Wait before (s)</label><input className="mono" id={`${id}-b`} value={d.before} inputMode="decimal" disabled={off} onChange={(e) => set({ before: e.target.value })} /></div>
          <div className="field"><label htmlFor={`${id}-a`}>Hold after (s)</label><input className="mono" id={`${id}-a`} value={d.after} inputMode="decimal" disabled={off} onChange={(e) => set({ after: e.target.value })} /></div>
        </div>}
      </div>}
      {d.type && <div className="ng-foot">
        <button type="button" className="btn small primary" disabled={off} onClick={submit}>Add to queue</button>
        <button type="button" className="btn small" onClick={() => { delete S.drafts[r.host]; if (picking) S.ui.picking = null; touch(); }}>Discard</button>
        {d.error && <span className="err">{d.error}</span>}
      </div>}
    </div>
  );
}

// ------------------------------------------------------------------ robot head, lanes, cards
/** Name, connection and ADG id. On the summary cards, other robots also get a × to stop monitoring them. */
function RobotTitle({ r, removable }) {
  const a = adgId(r);
  return (
    <div className="lane-title">
      <b title={r.host}>{displayName(r)}</b><ConnIcon r={r} />
      {!removable && <span className="adg mono" title={`ADG robot id${a.auto ? ", assigned automatically; set adg_id in the fleet config" : ""}`}>#{a.id}{a.auto ? "*" : ""}</span>}
      {removable && r.host !== S.primary && <button className="rm" aria-label={`Disconnect ${displayName(r)}`}
        title="Stop monitoring this robot. The robot keeps running its plan." onClick={() => removeRobot(r.host)}>×</button>}
    </div>
  );
}

function RobotActions({ r }) {
  const live = r.conn === "connected" && r.online;
  const n = awaitingBegin(r);
  const s = r.server;
  const running = s && (s.server_state === "PROCESSING" || s.server_state === "PENDING_PAUSE" || s.server_state === "PAUSED");
  const paused = s && (s.server_state === "PAUSED" || s.server_state === "PENDING_PAUSE");
  return (
    <div className="lane-actions">
      {live && n > 0 && <button className="btn small primary" onClick={() => send(r, "command/begin_goals")}>Begin {n}</button>}
      {live && running && <button className="btn small" onClick={() => send(r, "command/pause", { pause: !paused })}>{paused ? "Resume" : "Pause"}</button>}
      {live && s && s.goals.length > 0 && <ClearButton id={r.host} label={`Cancel ${s.goals.length}`} onClear={() => clearRobot(r)} />}
    </div>
  );
}

/** A robot on another pose graph (or none): its status only, and no commands. */
function OffGraph({ r, lane }) {
  const [label, cls] = pill(r);
  const name = graphName(r), p = primaryRobot();
  const why = r.conn === "connecting" || !r.info ? "Checking its pose graph."
    : !name ? "No pose graph loaded."
    : <>On <span className="mono">{name}</span>{p && graphName(p) ? <>, not <span className="mono">{graphName(p)}</span></> : null}.</>;
  return (
    <div className={(lane ? `lane ${r.conn}` : "sum") + " off-graph"} style={{ "--rc": robotColor(r) }}
      title="This robot is on a different pose graph from the one shown, so the console sends it no commands.">
      <div className={lane ? "lane-head" : undefined}>
        <RobotTitle r={r} removable={!lane} />
        <div className="lane-stats"><span className={`pill ${cls}`}>{label}</span></div>
        <div className="off-note">{why} Not controlled here.</div>
        <CrashNote r={r} />
      </div>
    </div>
  );
}

function Lane({ r }) {
  if (!onPrimaryGraph(r)) return <OffGraph r={r} lane />;
  const [label, cls] = pill(r);
  const rows = goalList(r);
  const cur = currentGoal(r);
  return (
    <div className={`lane ${r.conn}`} style={{ "--rc": robotColor(r) }}
      onMouseEnter={() => { S.ui.hoverRobot = r.host; touch(); }} onMouseLeave={() => { S.ui.hoverRobot = null; touch(); }}>
      <div className="lane-head">
        <RobotTitle r={r} />
        <div className="lane-stats"><span className={`pill ${cls}`}>{label}</span><span className="mono">{where(r)}</span></div>
        {r.conn === "lost" && <div className="lost-note">Last known state, {Math.floor((Date.now() - r.lostAt) / 1000)} s old. Retrying.</div>}
        <CrashNote r={r} />
        <RobotActions r={r} />
      </div>
      <ol className="goals">
        {rows.length ? rows.map(({ g, status, staged }, i) => (
          <React.Fragment key={goalKey(g) + i}>
            {cur && status === "active" && g.type === "teach" && <li className="merge-row"><MergeControls r={r} /></li>}
            <GoalRow r={r} g={g} status={status} staged={staged} />
          </React.Fragment>
        )) : <li className="empty">{r.conn === "connecting" ? "Waiting for the robot's plan." : "No goals yet."}</li>}
      </ol>
      <NewGoal r={r} />
    </div>
  );
}

function Card({ r }) {
  if (!onPrimaryGraph(r)) return <OffGraph r={r} />;
  const [label, cls] = pill(r);
  const cur = currentGoal(r);
  const next = cur || queuedGoals(r)[0];
  // goals after the one shown as now/next
  const queued = Math.max(0, queuedGoals(r).length - 1);
  // the pill already says what a running localize is doing
  let goal = null;
  if (next && !(cur && cur.type === "localize")) {
    const [kind, detail, full] = rowText(next);
    goal = <span className="txt" title={full}>{cur ? "" : "Next: "}<b>{kind}</b>{detail ? <> <span className="mono">{detail}</span></> : null}
      {(next.type === "wait" || next.type === "publish") && <> <Badge dep={next.dependency} /></>}
      {next.end_event && next.type !== "wait" && <span className="until"> until <Badge dep={next.end_event} /></span>}</span>;
  }
  return (
    <div className="sum" style={{ "--rc": robotColor(r) }}
      onMouseEnter={() => { S.ui.hoverRobot = r.host; touch(); }} onMouseLeave={() => { S.ui.hoverRobot = null; touch(); }}>
      <RobotTitle r={r} removable />
      <div className="now"><span className={`pill ${cls}`}>{label}</span>{goal}{queued > 0 && <span className="count">+{queued} queued</span>}</div>
      <CrashNote r={r} />
      <MergeControls r={r} />
      <Position r={r} />
    </div>
  );
}

/**
 * Telling the robot where it is, usually once at start-up, without opening the planner:
 * pick the vertex it is at on the map, which queues a localize goal searching around it
 * (started at once if nothing else is queued); once it has localized, check the robot on
 * the map and accept the result, which connects it to the graph, or reject it and pick again.
 */
function Position({ r }) {
  const live = r.conn === "connected" && r.online;
  const picking = S.ui.picking && S.ui.picking.host === r.host && S.ui.picking.field === "position";
  const cur = currentGoal(r);
  const graph = sharedGraph();
  const busy = S.ui.moveGraph || S.ui.naming || S.ui.corridor;
  const startPicking = () => {
    S.ui.picking = { host: r.host, field: "position", onPick: async (vid) => {
      S.ui.picking = null; touch();
      const win = vertexWindow(vid, clampHalf("5"));
      if (win.length < 2) { toast("The search window needs at least two vertices."); return; }
      const idle = r.server && r.server.server_state === "EMPTY" && !r.server.goals.length;
      if (await send(r, "command/add_goal", { type: "localize", waypoints: win }) && idle) send(r, "command/begin_goals");
    } };
    touch();
  };
  const stop = (e) => e.stopPropagation();
  if (!live) return null;

  if (picking) return (
    <div className="pos" onClick={stop}><span className="pos-q">Click the vertex where the robot is.</span>
      <button type="button" className="btn small" onClick={() => { S.ui.picking = null; touch(); }}>Cancel</button></div>
  );
  if (cur && cur.type === "localize") {
    if (localizeSucceeded(r)) return (
      <div className="pos" onClick={stop}><span className="pos-q">Is the robot where the map shows it?</span>
        <span className="pos-btns">
          <button type="button" className="btn small primary" title="Accept: connect the robot to the pose graph here" onClick={() => acceptLocalize(r)}>Accept</button>
          <button type="button" className="btn small" title="Reject without connecting it, and pick its position again"
            onClick={async () => { if (await cancelGoal(r, cur)) startPicking(); }}>Reject</button>
        </span></div>
    );
    return (
      <div className="pos" onClick={stop}><span className="pos-q">Localization unsuccessful.</span>
        <button type="button" className="btn small" onClick={() => cancelGoal(r, cur)}>Try Again</button></div>
    );
  }
  // offered while the robot is lost, or idle (to correct its position); not in the middle of a goal
  const localized = r.robot && r.robot.valid && r.robot.localized;
  if (localized && cur) return null;
  const off = !graph || !graph.vertices.length || busy;
  return (
    <button type="button" className={`btn small${localized ? "" : " primary"}`} disabled={off} onClick={(e) => { stop(e); startPicking(); }}
      title="Click the vertex the robot is at on the map; it then searches around it to localize">
      {localized ? "Select Robot Position" : "Not localized · Select Robot Position"}</button>
  );
}

/** Add a robot to monitor; only on the collapsed robot cards. */
function AddRobot() {
  const [value, setValue] = useState("");
  return (
    <form className="add-card" onSubmit={(e) => { e.preventDefault(); addRobot(value); setValue(""); }}>
      <label className="sr" htmlFor="addHostSum">Hostname of a robot to monitor</label>
      <input id="addHostSum" value={value} onChange={(e) => setValue(e.target.value)}
        placeholder="+ add robot by hostname" autoComplete="off" list="knownHosts" />
      <button className="btn small" type="submit">Add</button>
    </form>
  );
}

/** Hashes in order: a hash too big for a JS number arrives as a string of digits. */
const cmpHash = (a, b) => { const x = BigInt(a), y = BigInt(b); return x < y ? -1 : x > y ? 1 : 0; };

/** Every event in any plan or already published, as [key, dependency], by robot then hash. */
function knownEvents() {
  const keys = new Map();
  for (const h of S.hosts) {
    const r = S.robots[h];
    for (const g of [...r.history, ...queuedGoals(r)]) for (const d of goalEvents(g)) keys.set(depKey(d), d);
  }
  for (const [k, e] of S.events) keys.set(k, e);
  const sorted = [...keys.entries()].sort(([, a], [, b]) => a.robot_id - b.robot_id || cmpHash(a.hash, b.hash));
  sorted.forEach(([k]) => eventStyle(S.evStyles, k));
  return sorted;
}

// ------------------------------------------------------------------ panel
export default function Plans() {
  const robots = S.hosts.map((h) => S.robots[h]);
  const live = robots.filter((r) => r.conn === "connected" && r.online && onPrimaryGraph(r));
  const collapsed = S.ui.collapsed;
  const stateOf = (r) => r.server && r.server.server_state;
  const paused = live.filter((r) => stateOf(r) === "PAUSED" || stateOf(r) === "PENDING_PAUSE");
  const running = live.filter((r) => stateOf(r) === "PROCESSING");
  // one button for the whole fleet: pause while anything runs, resume once everything has
  // stopped, and begin when nothing has started
  const fleet = running.length
    ? { label: "Pause all", go: () => running.forEach((r) => send(r, "command/pause", { pause: true })) }
    : paused.length
      ? { label: "Resume all", go: () => paused.forEach((r) => send(r, "command/pause", { pause: false })) }
      : { label: "Begin all", primary: true, disabled: !live.some((r) => awaitingBegin(r)),
          go: () => live.forEach((r) => awaitingBegin(r) && send(r, "command/begin_goals")) };
  return (
    <section className="panel plans" aria-label="Mission plans">
      {collapsed && <button className="open-plans" aria-expanded="false" onClick={() => { S.ui.collapsed = false; touch(); }}>
        <span className="t">Select Robot Actions <span aria-hidden="true">›</span></span>
        <span className="d">Queue teach, repeat, and event goals for each robot</span>
      </button>}
      <div className="panel-head">
        {!collapsed && <button className="btn small toggle" aria-expanded="true" onClick={() => { S.ui.collapsed = true; touch(); }}>‹ Return to Overview</button>}
        <span className="right">
          <button className={`btn small${fleet.primary ? " primary" : ""}`} disabled={fleet.disabled} onClick={fleet.go}>{fleet.label}</button>
          <ClearButton id="*" label="Cancel all" disabled={!live.some((r) => r.server && r.server.goals.length)}
            onClear={() => live.forEach((r) => r.server && r.server.goals.length && clearRobot(r))} />
          {!collapsed && <button className="btn small" disabled={!robots.some((r) => r.history.length)}
            title="Remove finished and cancelled goals from every list. The robots are not affected."
            onClick={() => { robots.forEach((r) => { r.history = []; }); touch(); }}>Clear Completed</button>}
        </span>
      </div>
      {collapsed ? (
        <div className="summary">
          {robots.length > 1 && <div className="hint">Hover over a robot's card to isolate its route.</div>}
          <div className="sum-cards">{robots.map((r) => <Card key={r.host} r={r} />)}</div>
          <AddRobot />
        </div>
      ) : (<>
        <div className="board-scroll">
          <div className="lanes" style={{ minWidth: `calc(${robots.length} * 164px)` }}>
            {robots.map((r) => <Lane key={r.host} r={r} />)}
          </div>
        </div>
      </>)}
    </section>
  );
}
