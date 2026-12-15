/**
 * Copyright 2025, Autonomous Space Robotics Lab (ASRL)
 * Licensed under the Apache License, Version 2.0
 *
 * Choosing the pose graph each robot's navigator runs on. Each robot's bridge lists the
 * graph folders it has and loads or unloads one through the navigator's lifecycle. The
 * list is the primary robot's (the one that served the page and whose graph the map shows);
 * other robots load their own folder with the same name, wherever it sits under their root.
 */
import React, { useEffect, useState } from "react";

import { S, touch, displayName, robotColor, toast, setupOf, loadedGraph, baseName, primaryRobot } from "./store";

export { setupOf, loadedGraph };

const LOAD_MS = 200000;   // loading a large graph can take a while

/** Socket call with a long timeout, for load and unload. */
function call(r, name, data, timeout = 10000) {
  return new Promise((resolve) => {
    if (!r.socket || r.conn !== "connected") { resolve({ ok: false, error: "not connected" }); return; }
    r.socket.timeout(timeout).emit(name, data, (err, res) => resolve(err ? { ok: false, error: "no answer" } : res));
  });
}

export const graphLabel = (path) => (path === "." ? "(graph root)" : path);

export function openSetup(host = null) {
  S.ui.setup = { selected: null, robots: host ? [host] : null, newName: "", busy: {}, results: {} };
  touch();
}

/**
 * Why the robot's navigator last died, and a way back: reload the graph it had, as saved at
 * the end of its last finished run. The navigator restarts on its own with no graph loaded.
 */
export function CrashNote({ r }) {
  const [busy, setBusy] = useState(false);
  const st = setupOf(r), err = st.error;
  if (!err || r.conn !== "connected") return null;
  const name = err.data_dir ? baseName(err.data_dir) : null;
  const restarting = !st.available;
  const reload = async () => {
    setBusy(true);
    const res = await call(r, "setup/reload", {}, LOAD_MS);
    setBusy(false);
    toast(res.ok ? `Reloaded ${name} on ${displayName(r)}.` : `${displayName(r)}: ${res.error}`);
  };
  const dismiss = async () => {
    const res = await call(r, "setup/dismiss_error", {});
    if (!res.ok) toast(`${displayName(r)}: ${res.error}`);
  };
  return (
    <div className="crash-note" role="alert" onClick={(e) => e.stopPropagation()}>
      <div className="crash-head">Navigator crashed{err.time ? ` at ${new Date(err.time * 1000).toLocaleTimeString()}` : ""}
        {name && <> on <span className="mono" title={err.path}>{name}</span></>}</div>
      <div className="crash-msg mono">{err.message}</div>
      <div className="crash-actions">
        {name && <button className="btn small primary" disabled={busy || restarting}
          title="Load this graph again as it was saved at the end of its last finished run. The run in progress when it crashed is lost."
          onClick={reload}>{busy ? "Reloading…" : restarting ? "Restarting…" : `Reload ${name}`}</button>}
        <button className="btn small" disabled={busy || restarting} onClick={() => openSetup(r.host)}>Choose Graph…</button>
        <button className="btn small" disabled={busy} title="Hide this message" onClick={dismiss}>Dismiss</button>
      </div>
    </div>
  );
}

function ago(mtime) {
  const s = Date.now() / 1000 - mtime;
  if (s < 3600) return `${Math.max(1, Math.round(s / 60))} min ago`;
  if (s < 86400) return `${Math.round(s / 3600)} h ago`;
  return `${Math.round(s / 86400)} d ago`;
}

export default function SetupDialog() {
  const ui = S.ui.setup;
  const [lists, setLists] = useState({});   // host -> {root, graphs} | {error}
  const robots = S.hosts.map((h) => S.robots[h]);
  const managed = robots.filter((r) => r.conn === "connected" && setupOf(r).available);

  const refresh = () => {
    for (const r of robots) {
      call(r, "setup/graphs", {}).then((res) => setLists((l) => ({ ...l, [r.host]: res.ok ? res : { error: res.error } })));
    }
  };
  useEffect(() => { if (ui) refresh(); }, [!!ui]);   // eslint-disable-line react-hooks/exhaustive-deps
  if (!ui) return null;

  const primary = primaryRobot();
  const pList = primary && lists[primary.host];
  /** The folder on robot `host` matching the primary's `path`: the same path, else the same name. */
  const matchOn = (host, path) => {
    const graphs = (lists[host] && lists[host].graphs) || [];
    const same = graphs.find((g) => g.path === path) || graphs.find((g) => baseName(g.path) === baseName(path));
    return same || null;
  };
  // rows: the primary robot's graph folders, newest first; graphs only other robots have are left out
  const rows = new Map();
  for (const g of (pList && pList.graphs) || []) {
    const row = { path: g.path, mtime: g.mtime, on: {} };
    for (const r of robots) { const m = matchOn(r.host, g.path); if (m) row.on[r.host] = m; }
    rows.set(g.path, row);
  }
  const targets = (ui.robots || managed.map((r) => r.host)).map((h) => S.robots[h]).filter(Boolean);
  // only graphs every ticked robot has, so a load reaches all of them; a robot whose list
  // hasn't arrived (or failed) doesn't hide anything
  const listed = targets.filter((r) => managed.includes(r) && lists[r.host] && lists[r.host].graphs);
  const all = [...rows.values()].sort((a, b) => b.mtime - a.mtime);
  const sorted = all.filter((row) => listed.every((r) => row.on[r.host]));
  const hidden = all.length - sorted.length;
  const shown = new Set(sorted.map((row) => row.path));
  // until one is picked, the graph the primary runs on is selected
  const pLoaded = primary && loadedGraph(primary);
  const selected = ui.selected && shown.has(ui.selected) ? ui.selected : pLoaded && shown.has(pLoaded) ? pLoaded : null;
  const sel = selected && rows.get(selected);
  const eligible = (r) => sel && sel.on[r.host] !== undefined && managed.includes(r);
  const loadTargets = targets.filter(eligible);
  const close = () => { S.ui.setup = null; touch(); };
  const set = (patch) => { Object.assign(ui, patch); touch(); };
  const toggle = (host) => {
    const cur = new Set(ui.robots || managed.map((r) => r.host));
    cur.has(host) ? cur.delete(host) : cur.add(host);
    set({ robots: [...cur] });
  };

  const run = async (list, name, data, label) => {
    const oks = await Promise.all(list.map(async (r) => {
      ui.busy[r.host] = label; ui.results[r.host] = null; touch();
      const res = await call(r, name, typeof data === "function" ? data(r) : data, LOAD_MS);
      ui.busy[r.host] = null;
      ui.results[r.host] = res.ok ? { ok: true, text: label === "loading" ? "loaded" : label === "starting" ? "started" : "unloaded" } : { ok: false, text: res.error };
      if (!res.ok) toast(`${displayName(r)}: ${res.error}`);
      touch();
      return res.ok;
    }));
    // a graph that loaded everywhere needs nothing more here; failures stay open to read
    if (label !== "unloading" && oks.length && oks.every(Boolean) && S.ui.setup === ui) {
      toast(`Loaded ${list.length === 1 ? `on ${displayName(list[0])}` : `on ${list.length} robots`}.`);
      close();
      return;
    }
    refresh();
  };
  const newName = ui.newName.trim();
  const nameOk = /^[A-Za-z0-9_][A-Za-z0-9_\-./]{0,100}$/.test(newName) && !newName.includes("..");
  const newTargets = targets.filter((r) => managed.includes(r));
  const today = new Date();
  const suggested = `lidar/${today.getFullYear()}-${String(today.getMonth() + 1).padStart(2, "0")}-${String(today.getDate()).padStart(2, "0")}`;
  const clash = nameOk && newTargets.find((r) => matchOn(r.host, newName));
  const newProblem = !newName ? "Type a folder name for the new graph."
    : !nameOk ? "Use letters, digits, -, _, . and / (no ..)."
    : clash ? `${displayName(clash)} already has a graph named ${baseName(newName)}. Pick another name, or load it above.`
    : !newTargets.length ? "Tick at least one robot above."
    : Object.values(ui.busy).some(Boolean) ? "Wait for the current load to finish." : null;
  const startNew = () => { if (!newProblem) run(newTargets, "setup/load", { path: newName, new: true }, "starting"); };
  const missing = sel ? targets.filter((r) => managed.includes(r) && !eligible(r)) : [];

  return (
    <div className="modal-back" onMouseDown={(e) => { if (e.target === e.currentTarget) close(); }}>
      <div className="modal" role="dialog" aria-label="Pose graphs" aria-modal="true">
        <div className="modal-head">
          <h2>Pose graphs</h2>
          <span className="meta">{primary ? <>graphs on {displayName(primary)}, matched by name on the others</> : "folders that hold a pose graph"}</span>
          <button className="btn small" style={{ marginLeft: "auto" }} onClick={refresh}>Refresh</button>
          <button className="btn small" onClick={close}>Close</button>
        </div>

        <div className="setup-robots">
          {robots.map((r) => {
            const s = setupOf(r), loaded = loadedGraph(r), on = (ui.robots || managed.map((x) => x.host)).includes(r.host);
            const res = ui.results[r.host];
            return (
              <label key={r.host} className={"setup-robot" + (managed.includes(r) ? "" : " off")} style={{ "--rc": robotColor(r) }}>
                <input type="checkbox" checked={on && managed.includes(r)} disabled={!managed.includes(r)} onChange={() => toggle(r.host)} />
                <b>{displayName(r)}</b>{primary && r.host === primary.host && <span className="tag" title="The map shows this robot's pose graph">SHOWN</span>}
                <span className="meta">
                  {r.conn !== "connected" ? "not connected"
                    : !s.available ? "graph fixed at launch"
                    : ui.busy[r.host] ? `${ui.busy[r.host]}…`
                    : loaded ? <>running <span className="mono">{graphLabel(loaded)}</span></> : "no graph loaded"}
                </span>
                {res && <span className={res.ok ? "ok-text" : "err"}>{res.text}</span>}
              </label>
            );
          })}
        </div>

        <div className="setup-table-wrap">
          <table className="setup-table">
            <thead><tr><th>Graph folder on {primary ? displayName(primary) : "the primary robot"}</th>{robots.map((r) => <th key={r.host} style={{ color: robotColor(r) }}>{displayName(r)}</th>)}</tr></thead>
            <tbody>
              {sorted.length ? sorted.map((row) => (
                <tr key={row.path} className={selected === row.path ? "sel" : ""} onClick={() => set({ selected: row.path })}>
                  <td className="mono">{graphLabel(row.path)}</td>
                  {robots.map((r) => {
                    const m = row.on[r.host];
                    const err = lists[r.host] && lists[r.host].error;
                    return <td key={r.host}>{err ? <span className="meta">—</span> : !m ? <span className="meta">missing</span>
                      : <>{loadedGraph(r) === m.path ? <span className="tag">LOADED</span> : null} <span className="meta">{ago(m.mtime)}</span>
                        {m.path !== row.path && <span className="meta mono" title="Same graph name, different folder"> · {graphLabel(m.path)}</span>}</>}</td>;
                  })}
                </tr>
              )) : <tr><td colSpan={robots.length + 1} className="meta">{!primary ? "No primary robot." : !pList ? `Asking ${displayName(primary)}…` : pList.error ? `${displayName(primary)}: ${pList.error}`
                : hidden ? "No pose graph is on every ticked robot." : `No pose graphs found on ${displayName(primary)}.`}</td></tr>}
            </tbody>
          </table>
        </div>
        {hidden > 0 && <div className="meta setup-hidden">{hidden} graph{hidden === 1 ? " isn't" : "s aren't"} shown: not on every ticked robot. Untick a robot to see more.</div>}

        <div className="modal-foot">
          <button className="btn primary" disabled={!loadTargets.length || Object.values(ui.busy).some(Boolean)}
            onClick={() => run(loadTargets, "setup/load", (r) => ({ path: sel.on[r.host].path }), "loading")}>
            {sel ? `Load ${graphLabel(selected)} on ${loadTargets.length} robot${loadTargets.length === 1 ? "" : "s"}` : "Choose a graph to load"}
          </button>
          <button className="btn" disabled={!targets.some(loadedGraph) || Object.values(ui.busy).some(Boolean)}
            onClick={() => run(targets.filter(loadedGraph), "setup/unload", {}, "unloading")}>Unload</button>
        </div>

        <div className="new-graph">
          <h3>Start a new pose graph</h3>
          <p className="meta">An empty graph in a new folder on the ticked robots. Teach to build it.</p>
          <div className="new-graph-row">
            <label htmlFor="newGraphName">Folder</label>
            <span className="new-graph-path mono">
              <span className="root" title="Each robot's graph root">{(pList && pList.root) || "graph root"}/</span>
              <input id="newGraphName" className="mono" placeholder={suggested} value={ui.newName} autoComplete="off"
                onChange={(e) => set({ newName: e.target.value })}
                onKeyDown={(e) => { if (e.key === "Enter" && !newProblem) startNew(); }} />
            </span>
            {!ui.newName && <button className="btn small" onClick={() => set({ newName: suggested })}>Use {suggested}</button>}
            <button className="btn primary" disabled={!!newProblem} title={newProblem || undefined} onClick={startNew}>
              Start new graph{newTargets.length ? ` on ${newTargets.length} robot${newTargets.length === 1 ? "" : "s"}` : ""}</button>
          </div>
          {ui.newName && newProblem && <div className="err">{newProblem}</div>}
        </div>
        {missing.length > 0 &&
          <div className="setup-warn" role="alert">⚠ No graph named <span className="mono">{baseName(selected)}</span> on {missing.map(displayName).join(", ")}.
            {missing.length === 1 ? " It" : " They"} won't be loaded and will stay greyed out.</div>}
      </div>
    </div>
  );
}
