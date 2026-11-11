/**
 * Copyright 2025, Autonomous Space Robotics Lab (ASRL)
 * Licensed under the Apache License, Version 2.0
 *
 * Mission console: plan robots (left) and the pose graph on the satellite map (right).
 */
import React, { useEffect, useRef } from "react";

import "./console.css";
import { S, sharedGraph, start, touch, useStore, displayName } from "./store";
import Plans, { MergeSetupBar, MoveGraphBar, NameBar, startMoveGraph, startNaming } from "./Plans";
import PoseGraph from "./PoseGraph";

let started = false;

// ------------------------------------------------------------------ plans panel width
// Sized to the robots by default (one lane each plus the add-robot column); dragging the
// divider sets a width that the browser remembers until a double-click resets it.
const WIDTH_KEY = "vtr-console-plans-width";
let customWidth = null;
try { const w = Number(localStorage.getItem(WIDTH_KEY)); if (w > 0) customWidth = w; } catch (_) { /* no storage */ }

function plansWidth(main) {
  const avail = main ? main.clientWidth : window.innerWidth;
  const max = Math.max(320, avail - 360);            // always leave room for the map
  const auto = Math.max(1, S.hosts.length) * 230 + 170;
  return Math.round(Math.min(max, Math.max(300, customWidth || auto)));
}
function setPlansWidth(w, main) {
  customWidth = w === null ? null : Math.max(300, Math.min(w, (main ? main.clientWidth : window.innerWidth) - 360));
  try { if (customWidth) localStorage.setItem(WIDTH_KEY, String(customWidth)); else localStorage.removeItem(WIDTH_KEY); } catch (_) { /* no storage */ }
  touch();
}
function startResize(e, main) {
  if (!main) return;
  e.preventDefault();
  const left = main.getBoundingClientRect().left;
  const move = (ev) => setPlansWidth(ev.clientX - left, main);
  const up = () => { window.removeEventListener("pointermove", move); window.removeEventListener("pointerup", up); document.body.classList.remove("resizing"); };
  document.body.classList.add("resizing");
  window.addEventListener("pointermove", move);
  window.addEventListener("pointerup", up);
}

export default function Console() {
  const store = useStore();
  const mainRef = useRef(null);
  useEffect(() => {
    if (!started) { started = true; start(); }
    const esc = (e) => {
      if (e.key === "Escape" && S.ui.moveGraph) { S.ui.moveGraph = null; touch(); return; }
      if (e.key !== "Escape" || !S.ui.picking) return;
      const field = S.ui.picking.field;
      if (field === "merge") S.hosts.forEach((h) => { const r = S.robots[h]; if (r.merge && r.merge.stage === "setup") r.merge = null; });
      if (field === "name") S.ui.naming = null;
      S.ui.picking = null;
      touch();
    };
    window.addEventListener("keydown", esc);
    // refresh relative times such as "last known state, 12 s old"
    const tick = setInterval(touch, 1000);
    return () => { window.removeEventListener("keydown", esc); clearInterval(tick); };
  }, []);

  const graph = sharedGraph();
  const pick = S.ui.picking;
  const merging = S.hosts.some((h) => S.robots[h].merge && S.robots[h].merge.stage === "setup");
  let right;
  if (merging || S.ui.naming || S.ui.moveGraph) right = null;
  else if (pick) right = <><span className="picking-note">Click vertices to {pick.field === "waypoints" ? "add waypoints" : "set the vertex"} for {displayName(S.robots[pick.host])}</span>
    <button className="btn small" onClick={() => { S.ui.picking = null; touch(); }}>Done</button></>;
  else right = <><span className="meta">hover a robot to isolate its route</span>
    <button className="btn small" disabled={!graph} onClick={startNaming}>Name waypoints</button>
    <button className="btn small" disabled={!graph} title="Align the pose graph with the satellite map by hand" onClick={startMoveGraph}>Move graph</button></>;

  return (
    <div className="app">
      <datalist id="knownHosts">{Object.keys(S.fleet).filter((h) => !S.robots[h]).map((h) => <option key={h} value={h} />)}</datalist>
      <datalist id="wpNames">{graph ? graph.vertices.filter((v) => v.name).map((v) => <option key={v.id} value={v.name} />) : null}</datalist>
      <main className={"main" + (S.ui.collapsed ? " collapsed" : "")} ref={mainRef}
        style={S.ui.collapsed ? undefined : { "--plans-w": `${plansWidth(mainRef.current)}px` }}>
        <Plans store={store} />
        {!S.ui.collapsed && <div className="splitter" role="separator" aria-orientation="vertical" aria-label="Resize the plans panel"
          title="Drag to resize · double-click to fit the robots" tabIndex={0}
          onPointerDown={(e) => startResize(e, mainRef.current)}
          onDoubleClick={() => setPlansWidth(null)}
          onKeyDown={(e) => {
            const step = e.key === "ArrowLeft" ? -40 : e.key === "ArrowRight" ? 40 : 0;
            if (step) { e.preventDefault(); setPlansWidth(plansWidth(mainRef.current) + step, mainRef.current); }
          }} />}
        <section className="panel" aria-label="Pose graph">
          <div className="panel-head">
            <h2>Pose Graph</h2>
            {graph && graph.name && <span className="meta mono">{graph.name}</span>}
            {!graph && <span className="meta">waiting for a robot to send its graph</span>}
            <MergeSetupBar />
            <NameBar />
            <MoveGraphBar />
            <span className="right">{right}</span>
          </div>
          <div className="map-wrap"><PoseGraph store={store} /></div>
        </section>
      </main>
      {S.ui.toast && <div className="toast" role="status">{S.ui.toast.text}</div>}
    </div>
  );
}
