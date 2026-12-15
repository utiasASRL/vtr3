/**
 * Copyright 2025, Autonomous Space Robotics Lab (ASRL)
 * Licensed under the Apache License, Version 2.0
 *
 * Pose graph on the satellite background map (tiles proxied by each robot's bridge).
 */
import React, { useEffect, useRef } from "react";
import L from "leaflet";
import "leaflet/dist/leaflet.css";

import { S, adgId, currentGoal, onPrimaryGraph, primaryRobot, resolveVertex, robotColor, sharedGraph, touch, vertexWindow, windowGuess, vName } from "./store";
import { UI_SCALE, distance, idText } from "./util";
import MoveGraphTranslationSvg from "../images/move-graph-translation.svg";
import MoveGraphRotationSvg from "../images/move-graph-rotation.svg";
import MoveGraphScaleSvg from "../images/move-graph-scale.svg";

// satellite tiles exist to zoom 20; past that they are scaled up, to look closely at the graph
const MAX_ZOOM = 25;

// waypoint names on the map can be hidden; the choice is remembered in this browser
const NAMES_KEY = "vtr-console-show-names";
let showNames = true;
try { showNames = localStorage.getItem(NAMES_KEY) !== "0"; } catch (_) { /* no storage */ }
function setShowNames(on) {
  showNames = on;
  try { localStorage.setItem(NAMES_KEY, on ? "1" : "0"); } catch (_) { /* no storage */ }
  touch();
}

const ARROW = "M15,0 L-10,10 L-5,0 L-10,-10 Z";   // points along +x (east at theta = 0)

/**
 * Lateral limit either side of the path for a route's terrain type, in metres. Must match
 * Path::terrian_type_corridor_width (vtr_pose_graph/path/path.hpp), which the planners use
 * as both the left and right barrier, so the drawn corridor is twice this wide.
 */
export function corridorHalfWidth(type) {
  return [0.2, 0.5, 1.0, 1.5, 2.0, 2.5][type] ?? 10.0;
}

// The navigator stores a corridor type per vertex; these are the half-widths it maps types
// 0..6 to (as corridorHalfWidth above and vtr_pose_graph's terrian_type_corridor_width).
const CORRIDOR_WIDTHS = [0, 1, 2, 3, 4, 5, 6].map(corridorHalfWidth);

/** The vertices the corridor tool has selected: a window around the clicked vertex, or all. */
export function corridorIds(c) {
  const g = sharedGraph();
  if (!c || !g) return [];
  if (c.whole) return g.vertices.map((v) => v.id);
  if (c.center === null) return [];
  const n = parseInt(c.half, 10);
  return vertexWindow(c.center, Number.isFinite(n) && n >= 0 ? Math.min(n, 1000) : 0);
}

/** A typed half-width: the corridor type nearest it, and that type's width; null if not a width. */
export function corridorType(text) {
  const w = parseFloat(String(text).trim());
  if (!(w > 0)) return null;
  let best = 0;
  CORRIDOR_WIDTHS.forEach((x, i) => { if (Math.abs(x - w) < Math.abs(CORRIDOR_WIDTHS[best] - w)) best = i; });
  return { type: best, width: CORRIDOR_WIDTHS[best] };
}

const M_PER_DEG = 111320;
const HANDLE_R = 70;  // px from the root to the rotate and scale handles at scale 1

/**
 * Robot marker: an arrow in the robot's colour with a thin black outline, so it stands
 * out on imagery and against the red graph even for a red robot.
 *   faded  - unlocalized: the same arrow, see-through
 *   hollow - a proposed pose (merge): outline only, dashed
 *   cross  - link lost or navigator down: an X in the robot's colour instead of an arrow
 */
const ARROW_PX = Math.round(34 * UI_SCALE);
function arrowIcon(color, theta, { hollow = false, faded = false, cross = false, label = "" } = {}) {
  const deg = (-theta * 180) / Math.PI;
  let body;
  if (cross) {
    const x = "M-8,-8 L8,8 M8,-8 L-8,8";
    body = `<path d="${x}" stroke="#000" stroke-width="7" stroke-linecap="round"/><path d="${x}" stroke="${color}" stroke-width="4.2" stroke-linecap="round"/>`;
  } else if (hollow) {
    body = `<path d="${ARROW}" fill="none" stroke="#000" stroke-width="4"/><path d="${ARROW}" fill="none" stroke="${color}" stroke-width="2.4" stroke-dasharray="4 3"/>`;
  } else {
    body = `<path d="${ARROW}" fill="${color}" stroke="#000" stroke-width="1.4" stroke-linejoin="round"/>`;
  }
  const style = `transform: rotate(${cross ? 0 : deg}deg)${faded ? "; opacity: 0.4" : ""}`;
  return L.divIcon({
    className: "pg-robot",
    html: `<svg width="${ARROW_PX}" height="${ARROW_PX}" viewBox="-17 -17 34 34" style="${style}">${body}</svg>` + (label ? `<span class="pg-robot-label" style="color:${color}">${label}</span>` : ""),
    iconSize: [ARROW_PX, ARROW_PX], iconAnchor: [ARROW_PX / 2, ARROW_PX / 2],
  });
}

// the move-graph handles use the previous GUI's icons
const HANDLE_ICONS = { move: MoveGraphTranslationSvg, rotate: MoveGraphRotationSvg, scale: MoveGraphScaleSvg };
const HANDLE_PX = Math.round(28 * UI_SCALE);
const handleIcon = (kind) => L.icon({ iconUrl: HANDLE_ICONS[kind], iconSize: [HANDLE_PX, HANDLE_PX], iconAnchor: [HANDLE_PX / 2, HANDLE_PX / 2], className: "pg-handle" });

/** Root vertex the graph is aligned by: the navigator places it at the map origin. */
export function graphRoot(graph) {
  return graph.byId.get(graph.root_vid) || graph.byId.get(0) || graph.vertices[0];
}

/**
 * Preview of a pending move: rotate (counter-clockwise, about the root) and scale in the
 * local east/north frame, then shift the root, as the navigator does with MoveGraph.
 */
function makeTf(mg) {
  if (!mg) return { ll: (lat, lng) => [lat, lng], dTheta: 0 };
  const { root, dlat, dlng, theta, scale } = mg;
  const c = Math.cos(theta), s = Math.sin(theta), cl = Math.cos((root.lat * Math.PI) / 180);
  return {
    dTheta: theta,
    ll: (lat, lng) => {
      const x = (lng - root.lng) * cl * M_PER_DEG, y = (lat - root.lat) * M_PER_DEG;
      const X = scale * (x * c - y * s), Y = scale * (x * s + y * c);
      return [root.lat + dlat + Y / M_PER_DEG, root.lng + dlng + X / (M_PER_DEG * cl)];
    },
  };
}

function pxPerMetre(m) {
  const c = m.getCenter();
  const a = m.latLngToLayerPoint(c), b = m.latLngToLayerPoint([c.lat + 1 / M_PER_DEG, c.lng]);
  return Math.abs(a.y - b.y);
}

export default function PoseGraph({ store }) {
  const el = useRef(null);
  const map = useRef(null);
  const graphLayer = useRef(null);
  const dynLayer = useRef(null);
  const handles = useRef(null);
  const drawnKey = useRef({ key: "", graph: null });
  const fitted = useRef(null);   // name of the pose graph the view was last fitted to

  useEffect(() => {
    const m = L.map(el.current, { zoomControl: true, maxZoom: MAX_ZOOM, zoomSnap: 0.25, attributionControl: false }).setView([43.7822, -79.4661], 18);
    L.tileLayer("/tile/{s}/{x}/{y}/{z}", { maxZoom: MAX_ZOOM, maxNativeZoom: 20 }).addTo(m);
    // robots and proposals draw above the waypoint labels (tooltip pane is 650)
    m.createPane("robots").style.zIndex = 660;
    m.createPane("handles").style.zIndex = 670;
    graphLayer.current = L.layerGroup().addTo(m);
    dynLayer.current = L.layerGroup().addTo(m);
    m.on("click", (e) => onClick(m, e.latlng));
    m.on("zoomend", () => touch());   // corridor widths are in metres
    map.current = m;
    const ro = new ResizeObserver(() => m.invalidateSize());
    ro.observe(el.current);
    return () => { ro.disconnect(); m.remove(); };
  }, []);

  const graph = sharedGraph();
  const mg = S.ui.moveGraph;
  const tf = makeTf(mg);
  const ll = (v) => tf.ll(v.lat, v.lng);

  // pose graph: redrawn when the graph, its names, the zoom or a pending move change
  useEffect(() => {
    if (!map.current || !graph) return;
    const m = map.current;
    const names = graph.vertices.filter((v) => v.name).map((v) => v.id + v.name).join("|");
    const namesOn = showNames || !!S.ui.naming;   // naming needs to see the names
    // corridor tool: the selected vertices are drawn at the width being set, instead of their own
    const cw = S.ui.corridor;
    const cwSnap = cw ? corridorType(cw.width) : null;
    const cwSel = cw ? new Set(corridorIds(cw)) : null;
    const cwKey = cw ? [cw.whole, cw.center, cw.half, cwSnap ? cwSnap.width : ""].join(",") : "";
    const key = [graph.vertices.length, names, namesOn, m.getZoom(), mg ? [mg.dlat, mg.dlng, mg.theta, mg.scale].join(",") : "", cwKey].join("#");
    if (drawnKey.current.key === key && drawnKey.current.graph === graph) return;
    drawnKey.current = { key, graph };
    const layer = graphLayer.current;
    layer.clearLayers();

    const routes = [...(graph.fixed_routes || []), ...(graph.active_routes || [])].filter((r) => r.ids.length > 1);
    if (routes.length) {
      // translucent corridor, drawn to scale so it shows whether a robot is inside it,
      // under a solid spine along the path
      const ppm = pxPerMetre(m);
      const lines = routes.map((route) => ({ route, pts: route.ids.map((i) => graph.byId.get(i)).filter(Boolean).map(ll) }));
      const corridor = (pts, half) => L.polyline(pts, { className: "pg-corridor", weight: Math.max(2, 2 * half * ppm),
        lineCap: "butt", lineJoin: "round", interactive: false }).addTo(layer);
      for (const { route, pts } of lines) {
        if (!cwSel || !cwSnap) { corridor(pts, corridorHalfWidth(route.type)); continue; }
        // split the route where it enters or leaves the selection
        const ids = route.ids.filter((i) => graph.byId.has(i));
        let from = 0;
        const picked = (k) => cwSel.has(ids[k]) && cwSel.has(ids[k + 1]);
        for (let k = 1; k <= ids.length - 1; k++) {
          if (k === ids.length - 1 || picked(k) !== picked(from)) {
            corridor(pts.slice(from, k + 1), picked(from) ? cwSnap.width : corridorHalfWidth(route.type));
            from = k;
          }
        }
      }
      for (const { pts } of lines) L.polyline(pts, { className: "pg-edge", weight: 2, interactive: false }).addTo(layer);
      if (cwSel) {
        // the path through the selection changes colour; its corridor keeps the corridor's own
        const segs = [];
        for (const id of cwSel) {
          const v = graph.byId.get(id);
          if (v) for (const n of v.neighbors) if (n > id && cwSel.has(n) && graph.byId.has(n)) segs.push([ll(v), ll(graph.byId.get(n))]);
        }
        if (segs.length) L.polyline(segs, { className: "pg-edge-sel", weight: 4, interactive: false }).addTo(layer);
      }
    } else {
      // no routes from this navigator: draw the bare graph
      const segs = [];
      for (const v of graph.vertices) for (const n of v.neighbors) {
        const w = graph.byId.get(n);
        if (w && v.id < n) segs.push([ll(v), ll(w)]);
      }
      L.polyline(segs, { className: "pg-edge", weight: 3, interactive: false }).addTo(layer);
    }
    for (const v of namesOn ? graph.vertices : []) {
      if (!v.name) continue;
      L.circleMarker(ll(v), { radius: 5 * UI_SCALE, className: "pg-wp", interactive: false })
        .bindTooltip(v.name, { permanent: true, direction: "right", className: "pg-wp-label", offset: [6 * UI_SCALE, 0] }).addTo(layer);
    }
  });

  // fit the view once per pose graph. An empty one (about to be taught) is centred on its
  // projection origin, where the first vertex will appear, so the view doesn't jump to it.
  const origin = primaryRobot()?.mapInfo;
  useEffect(() => {
    const m = map.current;
    if (!m || !graph || fitted.current === graph.name || el.current.clientWidth === 0) return;
    if (graph.vertices.length) {
      // the panel may have been laid out after Leaflet measured it
      m.invalidateSize();
      m.fitBounds(L.latLngBounds(graph.vertices.map((v) => [v.lat, v.lng])), { padding: [40, 40], maxZoom: 21 });
    } else if (origin && origin.set) {
      m.invalidateSize();
      m.setView([origin.lat, origin.lng], 20);
    } else return;
    fitted.current = graph.name;
  });

  // move-graph handles: translate at the root, rotate above it, scale to its right
  useEffect(() => {
    const m = map.current;
    if (!m) return;
    if (!mg) {
      if (handles.current) { handles.current.layer.remove(); handles.current = null; }
      return;
    }
    if (!handles.current) handles.current = makeHandles(m);
    handles.current.place(mg);
  });

  // live layer: robots, routes, windows, drafts and merge proposals
  useEffect(() => {
    if (!map.current) return;
    const layer = dynLayer.current;
    layer.clearLayers();
    if (!graph) return;
    const band = (ids, color) => {
      const pts = ids.map((i) => graph.byId.get(i)).filter(Boolean).map(ll);
      // solid, with a dark casing, so it reads over the translucent red corridor
      if (pts.length) {
        L.polyline(pts, { color: "#000", weight: 12, opacity: 0.75, interactive: false, lineCap: "round", lineJoin: "round" }).addTo(layer);
        L.polyline(pts, { color, weight: 8, opacity: 1, interactive: false, lineCap: "round", lineJoin: "round" }).addTo(layer);
      }
    };
    const ring = (id, color) => {
      const v = graph.byId.get(id);
      if (v) L.circleMarker(ll(v), { radius: 10, color, weight: 2, dashArray: "4 3", fill: false, interactive: false }).addTo(layer);
    };

    for (const h of S.hosts) {
      const r = S.robots[h];
      if (!onPrimaryGraph(r)) continue;   // its positions and ids belong to another graph
      const color = robotColor(r);
      const dim = S.ui.hoverRobot && S.ui.hoverRobot !== h;
      const op = dim ? 0.3 : 1;
      const cur = currentGoal(r);

      // following route
      if (r.route && r.route.ids.length > 1 && cur && cur.type === "repeat") {
        const pts = r.route.ids.map((i) => graph.byId.get(i)).filter(Boolean).map(ll);
        L.polyline(pts, { color, weight: 4, opacity: dim ? 0.15 : 0.75, interactive: false, lineCap: "round" }).addTo(layer);
      }
      // localize search window while it runs
      if (cur && cur.type === "localize" && cur.waypoints.length) band(cur.waypoints, color);

      // draft goals in the add-goal form
      const d = S.drafts[h];
      if (d && d.type === "repeat") {
        d.wps.forEach((id, i) => {
          const v = graph.byId.get(id);
          if (v) L.marker(ll(v), { pane: "robots", interactive: false, icon: pinIcon(color, i + 1) }).addTo(layer);
        });
      } else if (d && d.type === "localize") {
        let id = null;
        try { id = resolveVertex(d.vertex); } catch (_) { /* not a vertex yet */ }
        if (id !== null) { band(vertexWindow(id, clampHalf(d.half)), color); ring(id, color); }
      }

      // merge: window, guess, and the live proposal or a guide line towards the window
      const pos = r.robot && r.robot.valid ? { lat: r.robot.lat, lng: r.robot.lng } : null;
      const posLL = pos ? tf.ll(pos.lat, pos.lng) : null;
      if (r.merge) {
        const win = r.merge.stage === "setup" ? (r.merge.guess !== null ? vertexWindow(r.merge.guess, r.merge.half) : []) : r.merge.window;
        if (win.length) { band(win, color); ring(windowGuess(win), color); }
        if (r.merge.stage === "active" && pos) {
          const rs = r.robot;
          if (rs.target_valid && rs.target_localized) {
            const tgt = tf.ll(rs.target_lat, rs.target_lng);
            L.polyline([posLL, tgt], { color, weight: 2.5, dashArray: "8 6", interactive: false }).addTo(layer);
            L.marker(tgt, { pane: "robots", interactive: false, icon: arrowIcon(color, rs.target_theta + tf.dTheta, { hollow: true, label: "proposed closure" }) }).addTo(layer);
          } else {
            const near = nearestOf(win, pos, graph);
            if (near) {
              L.polyline([posLL, ll(near.v)], { color: "#8a96a3", weight: 1.5, dashArray: "2 5", interactive: false })
                .bindTooltip(`${near.d.toFixed(1)} m`, { permanent: true, className: "pg-dist", direction: "center" }).addTo(layer);
            }
          }
        }
      }

      // the robot itself; its colour identifies it, so no name label
      if (pos && r.conn !== "connecting") {
        const lost = r.conn === "lost" || !r.online;
        const loc = r.robot.localized;
        L.marker(posLL, { pane: "robots", interactive: false, opacity: op, icon: arrowIcon(color, r.robot.theta + tf.dTheta, { cross: lost, faded: !lost && !loc }) }).addTo(layer);
      }
    }

    // corridor tool: mark the clicked vertex; the corridor itself is drawn at the new width above
    const cwt = S.ui.corridor;
    if (cwt && cwt.center !== null && !cwt.whole) ring(cwt.center, "#e3261b");
  });

  // Leaflet owns the inner element's classes; React only toggles the wrapper
  return (
    <div className={"pg-host" + (S.ui.picking ? " picking" : "")}>
      <div className="pg-map" ref={el} aria-label="Pose graph on the satellite map" role="img" />
      {graph && graph.vertices.some((v) => v.name) &&
        <button className={"map-toggle" + (showNames ? " on" : "")} aria-pressed={showNames}
          title={S.ui.naming ? "Names are always shown while naming waypoints" : undefined}
          onClick={() => setShowNames(!showNames)}>
          <svg viewBox="0 0 16 16" aria-hidden="true"><circle cx="5" cy="8" r="3" /><rect x="9.5" y="6" width="5.5" height="4" rx="1" /></svg>
          {showNames ? "Hide" : "Show"} Location Names</button>}
    </div>
  );
}

/** Draggable handles for moving the graph; they edit S.ui.moveGraph. */
function makeHandles(m) {
  const layer = L.layerGroup().addTo(m);
  const scaleRing = L.circleMarker([0, 0], { radius: HANDLE_R, className: "pg-move-ring", interactive: false, pane: "handles" }).addTo(layer);
  const mk = (kind, title) => L.marker([0, 0], { draggable: true, pane: "handles", icon: handleIcon(kind), title, keyboard: false, opacity: 0.9 }).addTo(layer);
  const trans = mk("move", "Drag to move the graph");
  const rot = mk("rotate", "Drag to rotate the graph about this point");
  const scale = mk("scale", "Drag to scale the graph");
  let dragging = null;

  const centre = (mg) => m.latLngToLayerPoint([mg.root.lat + mg.dlat, mg.root.lng + mg.dlng]);
  const place = (mg) => {
    const c = centre(mg), t = mg.theta, R = HANDLE_R * mg.scale;
    if (dragging !== trans) trans.setLatLng(m.layerPointToLatLng(c));
    if (dragging !== rot) rot.setLatLng(m.layerPointToLatLng(c.add(L.point(-HANDLE_R * Math.sin(t), -HANDLE_R * Math.cos(t)))));
    if (dragging !== scale) scale.setLatLng(m.layerPointToLatLng(c.add(L.point(R * Math.cos(t), -R * Math.sin(t)))));
    scaleRing.setLatLng(m.layerPointToLatLng(c));
    scaleRing.setRadius(R);
  };
  const offset = (marker) => {
    const mg = S.ui.moveGraph, c = centre(mg), p = m.latLngToLayerPoint(marker.getLatLng());
    return { dx: p.x - c.x, dy: p.y - c.y };
  };
  const on = (marker, update) => {
    marker.on("dragstart", () => { dragging = marker; m.scrollWheelZoom.disable(); });
    marker.on("drag", () => { if (S.ui.moveGraph) { update(); touch(); } });
    marker.on("dragend", () => { dragging = null; m.scrollWheelZoom.enable(); if (S.ui.moveGraph) place(S.ui.moveGraph); touch(); });
  };
  on(trans, () => {
    const mg = S.ui.moveGraph, p = trans.getLatLng();
    mg.dlat = p.lat - mg.root.lat; mg.dlng = p.lng - mg.root.lng;
  });
  on(rot, () => {
    const { dx, dy } = offset(rot);
    if (dx || dy) S.ui.moveGraph.theta = Math.atan2(-dx, -dy);
  });
  on(scale, () => {
    const { dx, dy } = offset(scale);
    S.ui.moveGraph.scale = Math.max(0.2, Math.min(5, Math.hypot(dx, dy) / HANDLE_R));
  });
  const follow = () => { if (S.ui.moveGraph && m.hasLayer(layer)) place(S.ui.moveGraph); };
  m.on("zoomend moveend", follow);
  return { layer: { remove: () => { m.off("zoomend moveend", follow); layer.remove(); } }, place };
}

export const clampHalf = (h) => Math.max(1, Math.min(50, parseInt(h, 10) || 5));

function nearestOf(ids, pos, graph) {
  let best = null;
  for (const id of ids) {
    const v = graph.byId.get(id);
    if (!v) continue;
    const d = distance(pos, v);
    if (!best || d < best.d) best = { v, d };
  }
  return best;
}

/** The previous GUI's teardrop waypoint pin, in the robot's colour, numbered in its head. */
const PIN_W = 52, PIN_H = 52;
function pinIcon(color, n) {
  const html = `<svg viewBox="0 0 24 24" width="${PIN_W}" height="${PIN_H}" aria-hidden="true">
    <path d="M12 2C8.14 2 5 5.14 5 9c0 5.25 7 13 7 13s7-7.75 7-13c0-3.86-3.14-7-7-7z" fill="${color}" stroke="#000" stroke-width="0.9" stroke-linejoin="round"/>
    <text x="12" y="9" text-anchor="middle" dominant-baseline="central" font-size="${n > 9 ? 7 : 8.5}" font-weight="700" fill="#fff" stroke="#000" stroke-width="0.6" paint-order="stroke">${n}</text></svg>`;
  // the tip of the drop (12, 22 in the 24-unit box) sits on the vertex
  return L.divIcon({ className: "pg-pin", html, iconSize: [PIN_W, PIN_H], iconAnchor: [PIN_W / 2, (PIN_H * 22) / 24] });
}

/** Map click while picking: choose the vertex nearest the click, within 24 px. */
function onClick(m, latlng) {
  const pick = S.ui.picking;
  const graph = sharedGraph();
  if (!pick || !graph || S.ui.moveGraph) return;
  const p = m.latLngToContainerPoint(latlng);
  let best = null, bd = 24;
  for (const v of graph.vertices) {
    const q = m.latLngToContainerPoint([v.lat, v.lng]);
    const d = Math.hypot(q.x - p.x, q.y - p.y);
    if (d < bd) { bd = d; best = v; }
  }
  if (best) pick.onPick(best.id);
}

export { idText, vName, adgId };
