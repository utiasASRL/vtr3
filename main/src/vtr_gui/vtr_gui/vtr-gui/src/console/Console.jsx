/**
 * Copyright 2025, Autonomous Space Robotics Lab (ASRL)
 * Licensed under the Apache License, Version 2.0
 *
 * Mission console: plan robots (left) and the pose graph on the satellite map (right).
 */
import React, { useEffect, useRef } from "react";

import "./console.css";
import { S, sharedGraph, start, touch, useStore, displayName, graphName, offGraphRobots, primaryRobot } from "./store";
import Plans, { CorridorBar, MergeSetupBar, MoveGraphBar, NameBar, startCorridor, startMoveGraph, startNaming } from "./Plans";
import PoseGraph from "./PoseGraph";
import SetupDialog, { openSetup, setupOf } from "./Setup";
import { UI_SCALE } from "./util";

let started = false;

// ------------------------------------------------------------------ plans panel width
// Sized to the robots by default (one lane each); dragging the
// divider sets a width that the browser remembers until a double-click resets it.
const WIDTH_KEY = "vtr-console-plans-width";
let customWidth = null;
try { const w = Number(localStorage.getItem(WIDTH_KEY)); if (w > 0) customWidth = w; } catch (_) { /* no storage */ }

function plansWidth(main) {
  const avail = main ? main.clientWidth : window.innerWidth;
  const max = Math.max(320 * UI_SCALE, avail - 360);            // always leave room for the map
  const auto = UI_SCALE * Math.max(440, S.hosts.length * 230 + 30);   // at least room for the header buttons
  return Math.round(Math.min(max, Math.max(300 * UI_SCALE, customWidth || auto)));
}
function setPlansWidth(w, main) {
  customWidth = w === null ? null : Math.max(300 * UI_SCALE, Math.min(w, (main ? main.clientWidth : window.innerWidth) - 360));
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
      if (field === "corridor") S.ui.corridor = null;
      S.ui.picking = null;
      touch();
    };
    window.addEventListener("keydown", esc);
    // refresh relative times such as "last known state, 12 s old"
    const tick = setInterval(touch, 1000);
    return () => { window.removeEventListener("keydown", esc); clearInterval(tick); };
  }, []);

  const graph = sharedGraph();
  const primary = primaryRobot();
  const off = offGraphRobots().filter((r) => r.info);   // robots still connecting aren't a mismatch yet
  const pick = S.ui.picking;
  // robots whose navigator runs under the lifecycle manager can have their graph chosen here
  const canChoose = S.hosts.some((h) => S.robots[h].conn === "connected" && setupOf(S.robots[h]).available);
  const merging = S.hosts.some((h) => S.robots[h].merge && S.robots[h].merge.stage === "setup");
  let right;
  if (merging || S.ui.naming || S.ui.moveGraph || S.ui.corridor) right = null;
  else if (pick) right = <><span className="picking-note">{pick.field === "position" ? `Click the vertex where ${displayName(S.robots[pick.host])} is`
      : `Click vertices to ${pick.field === "waypoints" ? "add waypoints" : "set the vertex"} for ${displayName(S.robots[pick.host])}`}</span>
    <button className="btn small" onClick={() => { S.ui.picking = null; touch(); }}>Done</button></>;
  else right = <><button className="btn small tool" disabled={!graph} onClick={startNaming}>Name Waypoints</button>
    <button className="btn small tool" disabled={!graph} title="Set how far robots may stray from the taught path, on part of the graph or all of it" onClick={startCorridor}>Set Corridor Width</button>
    <button className="btn small tool" disabled={!graph} title="Align the pose graph with the satellite map by hand" onClick={startMoveGraph}>Move Graph</button></>;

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
            <h2>Pose Graph Name:</h2>
            {graph && primary && <span className="meta mono" title={graph.name}>{graphName(primary) || graph.name}</span>}
            {!graph && <span className="meta">{primary ? `waiting for ${displayName(primary)} to send its graph` : "no robot"}</span>}
            <button className="btn small tool" disabled={!canChoose} title="Choose the pose graph each robot runs on" onClick={() => openSetup()}>Select Pose Graph</button>
            {off.length > 0 && <span className="graph-warn" role="alert"
              title="The map shows the pose graph of the robot this page was opened on. Robots on another graph are shown greyed out and take no commands.">
              ⚠ {off.map((r, i) => <React.Fragment key={r.host}>{i ? ", " : ""}<b>{displayName(r)}</b> {graphName(r) ? <>on <span className="mono">{graphName(r)}</span></> : "has no graph"}</React.Fragment>)}
              {" "}· not controlled
              {canChoose && <button className="btn small" onClick={() => openSetup()}>Fix…</button>}
            </span>}
            <MergeSetupBar />
            <NameBar />
            <MoveGraphBar />
            <CorridorBar />
            {right && <span className="right">{right}</span>}
          </div>
          <div className="map-wrap">
            <PoseGraph store={store} />
            {!graph && canChoose && <div className="map-empty">
              <p>{!primary ? "No robot has a pose graph loaded."
                : setupOf(primary).error ? `${displayName(primary)}'s navigator crashed. Reload its graph from its card, or choose one.`
                : `${displayName(primary)} has no pose graph loaded.`}</p>
              <button className="btn primary" onClick={() => openSetup()}>Choose a pose graph</button>
            </div>}
          </div>
        </section>
      </main>
      <SetupDialog />
      {S.ui.toast && <div className="toast" role="status">{S.ui.toast.text}</div>}
    </div>
  );
}
