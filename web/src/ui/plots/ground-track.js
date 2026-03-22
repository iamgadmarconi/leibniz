import {
  GROUND_TRACK_TEXTURES,
  GROUND_TRACK_NIGHT_TEXTURES,
  BODY_RADIUS_KM,
  PLOT_SC_SELECT_ALL,
} from "./constants.js";
import {
  clampAngleDeg,
  findNearestTimeIndex,
  getGroundTrackFrameMode,
  formatTimeSeconds,
  isPointInSunlight,
  resolveBackdropSource,
} from "./utils.js";
import { blendedBackdropPromiseCache, blendedBackdropSourceCache, buildBlendedBackdropSource } from "./assets.js";

const DEFAULT_GROUND_TRACK_SC_COLOR = "#44ffff";

/** CSS color for Plotly traces from simulation trajectory (matches 3D path). */
function groundTrackColorFromTrajectory(traj) {
  const c = traj?.color;
  if (typeof c !== "string" || !c.trim()) return DEFAULT_GROUND_TRACK_SC_COLOR;
  const s = c.trim();
  if (/^#[0-9a-fA-F]{3}$/.test(s) || /^#[0-9a-fA-F]{6}$/.test(s)) return s;
  return DEFAULT_GROUND_TRACK_SC_COLOR;
}

function buildGroundTrack(states, bodyRadiusKm) {
  const markerLon = [];
  const markerLat = [];
  const markerAlt = [];
  const lineLon = [];
  const lineLat = [];
  const lineIndexMap = [];
  const R = typeof bodyRadiusKm === "number" && bodyRadiusKm > 0 ? bodyRadiusKm : null;

  if (!Array.isArray(states) || states.length === 0) {
    return { markerLon, markerLat, markerAlt, lineLon, lineLat, lineIndexMap };
  }

  let prevLon = null;
  for (const row of states) {
    if (!Array.isArray(row) || row.length < 3) continue;
    const x = row[0];
    const y = row[1];
    const z = row[2];
    const rho = Math.hypot(x, y);
    const lon = clampAngleDeg((Math.atan2(y, x) * 180) / Math.PI);
    const lat = (Math.atan2(z, rho) * 180) / Math.PI;
    const r = Math.hypot(x, y, z);
    if (R != null && r > 0 && r !== R) {
      markerAlt.push(r - R);
    } else if (R != null) {
      markerAlt.push(0);
    }

    markerLon.push(lon);
    markerLat.push(lat);

    if (prevLon != null && Math.abs(lon - prevLon) > 180) {
      lineLon.push(null);
      lineLat.push(null);
    }
    lineLon.push(lon);
    lineLat.push(lat);
    lineIndexMap.push(lineLon.length - 1);
    prevLon = lon;
  }

  return { markerLon, markerLat, markerAlt, lineLon, lineLat, lineIndexMap };
}

/** Build ground track from pre-computed body-fixed lat/lon/r (from backend). */
function buildGroundTrackFromBodyFixed(scLat, scLon, scR, bodyRadiusKm) {
  const markerLon = [];
  const markerLat = [];
  const markerAlt = [];
  const lineLon = [];
  const lineLat = [];
  const lineIndexMap = [];
  const R = typeof bodyRadiusKm === "number" && bodyRadiusKm > 0 ? bodyRadiusKm : null;
  const n = Math.min(scLat.length, scLon.length);

  let prevLon = null;
  for (let i = 0; i < n; i++) {
    const lon = clampAngleDeg(scLon[i]);
    const lat = scLat[i];
    markerLon.push(lon);
    markerLat.push(lat);
    if (R != null && scR.length > i) {
      markerAlt.push(scR[i] - R);
    }
    if (prevLon != null && Math.abs(lon - prevLon) > 180) {
      lineLon.push(null);
      lineLat.push(null);
    }
    lineLon.push(lon);
    lineLat.push(lat);
    lineIndexMap.push(lineLon.length - 1);
    prevLon = lon;
  }
  return { markerLon, markerLat, markerAlt, lineLon, lineLat, lineIndexMap };
}

/** Visible polyline + marker position for one built track at sample index `idx`. */
function segmentAtTimeIndex(track, idx) {
  const { markerLon, markerLat, markerAlt, lineLon, lineLat, lineIndexMap } = track;
  const hasMarker = markerLon.length > 0;
  const markerX = hasMarker ? markerLon[Math.max(0, Math.min(idx, markerLon.length - 1))] : null;
  const markerY = hasMarker ? markerLat[Math.max(0, Math.min(idx, markerLat.length - 1))] : null;
  const lineEnd =
    lineIndexMap.length > 0
      ? lineIndexMap[Math.max(0, Math.min(idx, lineIndexMap.length - 1))] + 1
      : lineLon.length;
  return {
    visibleLineLon: lineLon.slice(0, lineEnd),
    visibleLineLat: lineLat.slice(0, lineEnd),
    markerX,
    markerY,
    markerAltAt: Array.isArray(markerAlt) && idx < markerAlt.length ? markerAlt[idx] : null,
  };
}

function getGroundTrackBackdropImage(referenceBody, overrideSource = null) {
  const key = typeof referenceBody === "string" ? referenceBody.toLowerCase() : "";
  const source = overrideSource || resolveBackdropSource(GROUND_TRACK_TEXTURES[key]);
  if (!source) return [];

  return [
    {
      source,
      xref: "x",
      yref: "y",
      x: -180,
      y: 90,
      sizex: 360,
      sizey: 180,
      xanchor: "left",
      yanchor: "top",
      sizing: "stretch",
      layer: "below",
      opacity: 0.85,
    },
  ];
}

function getTerminatorAtIndex(terminator, idx) {
  const lonSeries = Array.isArray(terminator?.lon) ? terminator.lon : [];
  const latSeries = Array.isArray(terminator?.lat) ? terminator.lat : [];
  if (lonSeries.length === 0 || latSeries.length === 0) {
    return { lon: [], lat: [] };
  }
  const clamped = Math.max(0, Math.min(idx, Math.min(lonSeries.length, latSeries.length) - 1));
  const lon = Array.isArray(lonSeries[clamped]) ? lonSeries[clamped] : [];
  const lat = Array.isArray(latSeries[clamped]) ? latSeries[clamped] : [];
  return { lon, lat };
}

function getSubsolarAtIndex(pctx, idx) {
  const n = Math.min(pctx.latestTrack.subsolarLon.length, pctx.latestTrack.subsolarLat.length);
  if (n === 0) return null;
  const clamped = Math.max(0, Math.min(idx, n - 1));
  const lon = pctx.latestTrack.subsolarLon[clamped];
  const lat = pctx.latestTrack.subsolarLat[clamped];
  if (!Number.isFinite(lon) || !Number.isFinite(lat)) return null;
  return { lon, lat };
}

/** Quantize subsolar so backdrop cache is stable when time index jitters between adjacent samples. */
function subsolarBackdropCacheKey(bodyKey, lon, lat) {
  return `${bodyKey}:ss:${Math.round(lon * 4)}:${Math.round(lat * 4)}`;
}

function subsolarQuant(lon, lat) {
  return { lonQ: Math.round(lon * 4), latQ: Math.round(lat * 4) };
}

function updateGroundTrackBackdrop(pctx, referenceBody, idx, force = false) {
  const bodyKey = typeof referenceBody === "string" ? referenceBody.toLowerCase() : "";
  if (!GROUND_TRACK_NIGHT_TEXTURES[bodyKey]) return;
  const subsolar = getSubsolarAtIndex(pctx, idx);
  if (!subsolar) return;

  const now = typeof performance !== "undefined" ? performance.now() : Date.now();
  if (!force && now - pctx.lastBackdropUpdateMs < 140) return;
  pctx.lastBackdropUpdateMs = now;

  const cacheKey = subsolarBackdropCacheKey(bodyKey, subsolar.lon, subsolar.lat);
  const cachedSource = blendedBackdropSourceCache.get(cacheKey);
  if (cachedSource) {
    pctx.plotly.relayout(pctx.groundTrackPlotEl.id, {
      images: getGroundTrackBackdropImage(bodyKey, cachedSource),
    });
    return;
  }

  if (blendedBackdropPromiseCache.has(cacheKey)) return;
  const { lonQ, latQ } = subsolarQuant(subsolar.lon, subsolar.lat);
  const promise = buildBlendedBackdropSource(bodyKey, cacheKey, subsolar.lon, subsolar.lat)
    .then((source) => {
      blendedBackdropPromiseCache.delete(cacheKey);
      if (!source) return;
      const currentTimes = pctx.latestTrack.times || [];
      if (currentTimes.length === 0) return;
      const activeTime = pctx.latestCurrentTime == null ? currentTimes[0] : pctx.latestCurrentTime;
      const currentIdx = findNearestTimeIndex(currentTimes, activeTime);
      const cur = getSubsolarAtIndex(pctx, currentIdx);
      if (!cur) return;
      const curQ = subsolarQuant(cur.lon, cur.lat);
      if (curQ.lonQ !== lonQ || curQ.latQ !== latQ) return;
      pctx.plotly.relayout(pctx.groundTrackPlotEl.id, {
        images: getGroundTrackBackdropImage(bodyKey, source),
      });
    })
    .catch(() => {
      blendedBackdropPromiseCache.delete(cacheKey);
    });
  blendedBackdropPromiseCache.set(cacheKey, promise);
}

function fillGroundTrackMetaTable(pctx, rows) {
  if (!pctx.groundTrackMetaEl) return;
  if (rows.length === 0) {
    pctx.groundTrackMetaEl.innerHTML = '<div class="workflow-meta-empty">No result.</div>';
    return;
  }
  pctx.groundTrackMetaEl.innerHTML =
    '<div class="workflow-meta-title">Ground Track</div>' +
    '<table class="workflow-meta-table">' +
    rows.map(([l, v]) => `<tr><td class="workflow-meta-label">${l}</td><td class="workflow-meta-value">${v}</td></tr>`).join("") +
    "</table>";
}

export function renderGroundTrack(pctx, result, context) {
  const frameType = context?.frameType || pctx.latestFrameType;
  const referenceBody = context?.referenceBody || pctx.latestReferenceBody;
  const currentTime = context?.currentTime;
  const groundTrack = result?.ground_track;
  const terminator = groundTrack;
  const bodyRadiusKm = BODY_RADIUS_KM[(referenceBody || "").toLowerCase()];
  const trajectories = result?.trajectories ?? [];
  const isOverlay =
    pctx.plotScSelectEl?.value === PLOT_SC_SELECT_ALL && trajectories.length > 1;

  const terminatorLon = Array.isArray(terminator?.lon) ? terminator.lon : [];
  const terminatorLat = Array.isArray(terminator?.lat) ? terminator.lat : [];
  const subsolarLon = Array.isArray(terminator?.subsolar_lon) ? terminator.subsolar_lon : [];
  const subsolarLat = Array.isArray(terminator?.subsolar_lat) ? terminator.subsolar_lat : [];

  const frameMode = getGroundTrackFrameMode(frameType);
  const refLabel = referenceBody || "body";
  const backdropImages = getGroundTrackBackdropImage(referenceBody);
  const annotations = [];
  if (frameMode === "inertial") {
    annotations.push({
      xref: "paper",
      yref: "paper",
      x: 0.01,
      y: 1.08,
      showarrow: false,
      align: "left",
      font: { color: "#8b8fa3", size: 10 },
      text: `Inertial frame selected. Switch to Body-Fixed Rotating (${refLabel}) for true ground track.`,
    });
  } else if (frameMode === "orbital_rotating") {
    annotations.push({
      xref: "paper",
      yref: "paper",
      x: 0.01,
      y: 1.08,
      showarrow: false,
      align: "left",
      font: { color: "#8b8fa3", size: 10 },
      text: `Orbital rotating frame (Sun-locked). Use Body-Fixed Rotating (${refLabel}) for surface-fixed track.`,
    });
  }

  let traces;
  const activeTime = currentTime != null ? currentTime : pctx.latestCurrentTime;
  const baseMargin = pctx.plotLayout.margin || { l: 50, r: 20, t: 10, b: 40 };

  if (isOverlay) {
    const hasBodyFixed = Array.isArray(groundTrack?.sc_lat) && groundTrack.sc_lat.length > 0;
    const overlay = trajectories.map((t, i) => {
      const built = (i === 0 && hasBodyFixed)
        ? buildGroundTrackFromBodyFixed(groundTrack.sc_lat, groundTrack.sc_lon, groundTrack.sc_r || [], bodyRadiusKm)
        : buildGroundTrack(t?.states, bodyRadiusKm);
      return {
        ...built,
        times: Array.isArray(t?.times) ? t.times : [],
        color: groundTrackColorFromTrajectory(t),
        name: t.name || `Spacecraft ${i + 1}`,
      };
    });
    const refTimes = overlay[0]?.times?.length ? overlay[0].times : [];
    const idx =
      refTimes.length === 0 ? 0 : activeTime == null ? 0 : findNearestTimeIndex(refTimes, activeTime);
    const tWall =
      activeTime != null ? activeTime : refTimes.length > 0 ? refTimes[Math.min(idx, refTimes.length - 1)] : 0;

    pctx.latestTrack = {
      mode: "all",
      times: refTimes,
      overlay,
      terminatorLon,
      terminatorLat,
      subsolarLon,
      subsolarLat,
    };

    traces = [];
    for (const o of overlay) {
      const oIdx = o.times.length > 0 ? findNearestTimeIndex(o.times, tWall) : idx;
      const seg = segmentAtTimeIndex(o, oIdx);
      traces.push({
        x: seg.visibleLineLon,
        y: seg.visibleLineLat,
        mode: "lines",
        line: { color: o.color, width: 1.5 },
        name: o.name,
        showlegend: true,
        hovertemplate: `${o.name}<br>Lon: %{x:.3f} deg<br>Lat: %{y:.3f} deg<extra></extra>`,
      });
      traces.push({
        x: seg.markerX == null ? [] : [seg.markerX],
        y: seg.markerY == null ? [] : [seg.markerY],
        mode: "markers",
        marker: { color: o.color, size: 8 },
        showlegend: false,
        hovertemplate: `${o.name}<br>Lon: %{x:.3f} deg<br>Lat: %{y:.3f} deg<extra></extra>`,
      });
    }
    const terminatorNow = getTerminatorAtIndex(terminator, idx);
    traces.push({
      x: terminatorNow.lon,
      y: terminatorNow.lat,
      mode: "lines",
      line: { color: "rgba(255,255,255,0.55)", width: 1.2, dash: "dot" },
      hoverinfo: "skip",
      showlegend: false,
    });

    pctx.plotly.react(
      pctx.groundTrackPlotEl.id,
      traces,
      {
        ...pctx.plotLayout,
        margin: { ...baseMargin, b: Math.max(baseMargin.b ?? 40, 52) },
        xaxis: {
          ...pctx.plotLayout.xaxis,
          title: "Longitude (deg)",
          range: [-180, 180],
          dtick: 30,
          autorange: false,
          scaleanchor: "y",
          scaleratio: 1,
        },
        yaxis: {
          ...pctx.plotLayout.yaxis,
          title: "Latitude (deg)",
          range: [-90, 90],
          dtick: 30,
          autorange: false,
        },
        showlegend: true,
        legend: {
          font: { color: "#8b8fa3", size: 10 },
          orientation: "h",
          yanchor: "top",
          y: -0.12,
          x: 0.5,
          xanchor: "center",
        },
        images: backdropImages,
        annotations,
      },
      pctx.plotConfig,
    );
    updateGroundTrackBackdrop(pctx, referenceBody, idx, true);

    if (pctx.groundTrackMetaEl) {
      const rows = [];
      if (referenceBody) rows.push(["Reference", String(referenceBody)]);
      rows.push(["View", "All spacecraft"]);
      rows.push(["Frame", getGroundTrackFrameMode(frameType)]);
      if (refTimes.length > 0) rows.push(["Point", `${idx + 1} of ${refTimes.length}`]);
      if (tWall != null && Number.isFinite(tWall)) {
        rows.push(["Time", tWall.toFixed(2) + " s"]);
        const fmt = formatTimeSeconds(tWall);
        if (fmt && fmt !== tWall.toFixed(2) + " s") rows.push(["Elapsed", fmt]);
      }
      for (const o of overlay) {
        const oIdx = o.times.length > 0 ? findNearestTimeIndex(o.times, tWall) : idx;
        const seg = segmentAtTimeIndex(o, oIdx);
        if (seg.markerX != null && seg.markerY != null && Number.isFinite(seg.markerX) && Number.isFinite(seg.markerY)) {
          rows.push([o.name, `${seg.markerX.toFixed(3)}\u00B0, ${seg.markerY.toFixed(3)}\u00B0`]);
          if (seg.markerAltAt != null && Number.isFinite(seg.markerAltAt)) {
            rows.push([`${o.name} alt`, seg.markerAltAt.toFixed(1) + " km"]);
          }
        }
      }
      const subsolar = getSubsolarAtIndex(pctx, idx);
      if (subsolar) {
        rows.push(["Subsolar", `${subsolar.lon.toFixed(1)}\u00B0, ${subsolar.lat.toFixed(1)}\u00B0`]);
      }
      fillGroundTrackMetaTable(pctx, rows);
    }
    return;
  }

  const traj = pctx.selectedTrajectory();
  const scColor = groundTrackColorFromTrajectory(traj);
  const states = traj?.states;
  const times = Array.isArray(traj?.times) ? traj.times : [];
  const hasBodyFixed = Array.isArray(groundTrack?.sc_lat) && groundTrack.sc_lat.length > 0;
  const { markerLon, markerLat, markerAlt, lineLon, lineLat, lineIndexMap } = hasBodyFixed
    ? buildGroundTrackFromBodyFixed(groundTrack.sc_lat, groundTrack.sc_lon, groundTrack.sc_r || [], bodyRadiusKm)
    : buildGroundTrack(states, bodyRadiusKm);

  pctx.latestTrack = {
    mode: "single",
    times,
    markerLon,
    markerLat,
    markerAlt,
    lineLon,
    lineLat,
    lineIndexMap,
    terminatorLon,
    terminatorLat,
    subsolarLon,
    subsolarLat,
  };
  const idx = times.length === 0 ? 0 : activeTime == null ? 0 : findNearestTimeIndex(times, activeTime);
  const hasMarker = markerLon.length > 0 && markerLat.length > 0;
  const markerX = hasMarker ? markerLon[Math.max(0, Math.min(idx, markerLon.length - 1))] : null;
  const markerY = hasMarker ? markerLat[Math.max(0, Math.min(idx, markerLat.length - 1))] : null;
  const lineEnd =
    lineIndexMap.length > 0
      ? lineIndexMap[Math.max(0, Math.min(idx, lineIndexMap.length - 1))] + 1
      : lineLon.length;
  const visibleLineLon = lineLon.slice(0, lineEnd);
  const visibleLineLat = lineLat.slice(0, lineEnd);
  const terminatorNow = getTerminatorAtIndex(terminator, idx);

  traces = [
    {
      x: visibleLineLon,
      y: visibleLineLat,
      mode: "lines",
      line: { color: scColor, width: 1.5 },
      hovertemplate: "Lon: %{x:.3f} deg<br>Lat: %{y:.3f} deg<extra></extra>",
    },
    {
      x: markerX == null ? [] : [markerX],
      y: markerY == null ? [] : [markerY],
      mode: "markers",
      marker: { color: scColor, size: 8 },
      hovertemplate: "SC<br>Lon: %{x:.3f} deg<br>Lat: %{y:.3f} deg<extra></extra>",
    },
    {
      x: terminatorNow.lon,
      y: terminatorNow.lat,
      mode: "lines",
      line: { color: "rgba(255,255,255,0.55)", width: 1.2, dash: "dot" },
      hoverinfo: "skip",
    },
  ];

  pctx.plotly.react(
    pctx.groundTrackPlotEl.id,
    traces,
    {
      ...pctx.plotLayout,
      margin: baseMargin,
      xaxis: {
        ...pctx.plotLayout.xaxis,
        title: "Longitude (deg)",
        range: [-180, 180],
        dtick: 30,
        autorange: false,
        scaleanchor: "y",
        scaleratio: 1,
      },
      yaxis: {
        ...pctx.plotLayout.yaxis,
        title: "Latitude (deg)",
        range: [-90, 90],
        dtick: 30,
        autorange: false,
      },
      showlegend: false,
      images: backdropImages,
      annotations,
    },
    pctx.plotConfig,
  );
  updateGroundTrackBackdrop(pctx, referenceBody, idx, true);
  if (pctx.groundTrackMetaEl) {
    const lon = hasMarker ? markerX : null;
    const lat = hasMarker ? markerY : null;
    const t = activeTime != null ? activeTime : (times[idx] ?? null);
    const rows = [];
    if (referenceBody) rows.push(["Reference", String(referenceBody)]);
    rows.push(["Frame", getGroundTrackFrameMode(frameType)]);
    if (times.length > 0) rows.push(["Point", `${idx + 1} of ${times.length}`]);
    if (t != null && Number.isFinite(t)) {
      rows.push(["Time", t.toFixed(2) + " s"]);
      const fmt = formatTimeSeconds(t);
      if (fmt && fmt !== t.toFixed(2) + " s") rows.push(["Elapsed", fmt]);
    }
    if (lon != null && lat != null && Number.isFinite(lon) && Number.isFinite(lat)) {
      rows.push(["Lon", lon.toFixed(3) + "\u00B0"]);
      rows.push(["Lat", lat.toFixed(3) + "\u00B0"]);
    }
    const alt = Array.isArray(markerAlt) && idx < markerAlt.length ? markerAlt[idx] : null;
    if (alt != null && Number.isFinite(alt)) rows.push(["Altitude", alt.toFixed(1) + " km"]);
    const subsolar = getSubsolarAtIndex(pctx, idx);
    if (subsolar) {
      rows.push(["Subsolar", `${subsolar.lon.toFixed(1)}\u00B0, ${subsolar.lat.toFixed(1)}\u00B0`]);
      if (lon != null && lat != null)
        rows.push(["Illumination", isPointInSunlight(lon, lat, subsolar.lon, subsolar.lat) ? "Day" : "Night"]);
    }
    fillGroundTrackMetaTable(pctx, rows);
  }
}

export function updateGroundTrackMarker(pctx, t) {
  if (pctx.latestTrack.mode === "all" && Array.isArray(pctx.latestTrack.overlay)) {
    const refTimes = pctx.latestTrack.times;
    const overlay = pctx.latestTrack.overlay;
    if (!refTimes?.length || overlay.length === 0) return;

    pctx.latestCurrentTime = t;
    const idx = findNearestTimeIndex(refTimes, t);
    const termClamped = Math.max(
      0,
      Math.min(
        idx,
        Math.min(pctx.latestTrack.terminatorLon.length, pctx.latestTrack.terminatorLat.length) - 1,
      ),
    );
    const termLon = Array.isArray(pctx.latestTrack.terminatorLon[termClamped])
      ? pctx.latestTrack.terminatorLon[termClamped]
      : [];
    const termLat = Array.isArray(pctx.latestTrack.terminatorLat[termClamped])
      ? pctx.latestTrack.terminatorLat[termClamped]
      : [];

    const xs = [];
    const ys = [];
    const traceIndices = [];
    let ti = 0;
    for (const o of overlay) {
      const oIdx = o.times.length > 0 ? findNearestTimeIndex(o.times, t) : idx;
      const seg = segmentAtTimeIndex(o, oIdx);
      xs.push(seg.visibleLineLon);
      ys.push(seg.visibleLineLat);
      traceIndices.push(ti++);
      xs.push(seg.markerX == null ? [] : [seg.markerX]);
      ys.push(seg.markerY == null ? [] : [seg.markerY]);
      traceIndices.push(ti++);
    }
    xs.push(termLon);
    ys.push(termLat);
    traceIndices.push(ti);

    pctx.plotly.restyle(pctx.groundTrackPlotEl.id, { x: xs, y: ys }, traceIndices);
    updateGroundTrackBackdrop(pctx, pctx.latestReferenceBody, idx);

    if (pctx.groundTrackMetaEl) {
      const rows = [];
      if (pctx.latestReferenceBody) rows.push(["Reference", String(pctx.latestReferenceBody)]);
      rows.push(["View", "All spacecraft"]);
      rows.push(["Frame", getGroundTrackFrameMode(pctx.latestFrameType)]);
      const n = refTimes.length;
      if (n > 0) rows.push(["Point", `${idx + 1} of ${n}`]);
      const time = refTimes[idx];
      if (time != null && Number.isFinite(time)) {
        rows.push(["Time", time.toFixed(2) + " s"]);
        const fmt = formatTimeSeconds(time);
        if (fmt && fmt !== time.toFixed(2) + " s") rows.push(["Elapsed", fmt]);
      }
      for (const o of overlay) {
        const oIdx = o.times.length > 0 ? findNearestTimeIndex(o.times, t) : idx;
        const seg = segmentAtTimeIndex(o, oIdx);
        if (
          seg.markerX != null &&
          seg.markerY != null &&
          Number.isFinite(seg.markerX) &&
          Number.isFinite(seg.markerY)
        ) {
          rows.push([o.name, `${seg.markerX.toFixed(3)}\u00B0, ${seg.markerY.toFixed(3)}\u00B0`]);
          if (seg.markerAltAt != null && Number.isFinite(seg.markerAltAt)) {
            rows.push([`${o.name} alt`, seg.markerAltAt.toFixed(1) + " km"]);
          }
        }
      }
      const subsolar = getSubsolarAtIndex(pctx, idx);
      if (subsolar) {
        rows.push(["Subsolar", `${subsolar.lon.toFixed(1)}\u00B0, ${subsolar.lat.toFixed(1)}\u00B0`]);
      }
      fillGroundTrackMetaTable(pctx, rows);
    }
    return;
  }

  if (!pctx.latestTrack.times || pctx.latestTrack.times.length === 0) return;
  if (!pctx.latestTrack.markerLon || pctx.latestTrack.markerLon.length === 0) return;
  pctx.latestCurrentTime = t;
  const idx = findNearestTimeIndex(pctx.latestTrack.times, t);
  const clamped = Math.max(0, Math.min(idx, pctx.latestTrack.markerLon.length - 1));
  const lon = pctx.latestTrack.markerLon[clamped];
  const lat = pctx.latestTrack.markerLat[clamped];
  if (!Number.isFinite(lon) || !Number.isFinite(lat)) return;
  const termClamped = Math.max(
    0,
    Math.min(
      idx,
      Math.min(pctx.latestTrack.terminatorLon.length, pctx.latestTrack.terminatorLat.length) - 1,
    ),
  );
  const termLon = Array.isArray(pctx.latestTrack.terminatorLon[termClamped])
    ? pctx.latestTrack.terminatorLon[termClamped]
    : [];
  const termLat = Array.isArray(pctx.latestTrack.terminatorLat[termClamped])
    ? pctx.latestTrack.terminatorLat[termClamped]
    : [];

  const lineEnd =
    pctx.latestTrack.lineIndexMap.length > 0
      ? pctx.latestTrack.lineIndexMap[Math.max(0, Math.min(idx, pctx.latestTrack.lineIndexMap.length - 1))] + 1
      : pctx.latestTrack.lineLon.length;
  const visibleLineLon = pctx.latestTrack.lineLon.slice(0, lineEnd);
  const visibleLineLat = pctx.latestTrack.lineLat.slice(0, lineEnd);

  pctx.plotly.restyle(
    pctx.groundTrackPlotEl.id,
    {
      x: [visibleLineLon],
      y: [visibleLineLat],
    },
    [0],
  );
  pctx.plotly.restyle(
    pctx.groundTrackPlotEl.id,
    {
      x: [[lon]],
      y: [[lat]],
    },
    [1],
  );
  pctx.plotly.restyle(
    pctx.groundTrackPlotEl.id,
    {
      x: [termLon],
      y: [termLat],
    },
    [2],
  );
  updateGroundTrackBackdrop(pctx, pctx.latestReferenceBody, idx);
  if (pctx.groundTrackMetaEl) {
    const time = pctx.latestTrack.times[idx];
    const rows = [];
    if (pctx.latestReferenceBody) rows.push(["Reference", String(pctx.latestReferenceBody)]);
    rows.push(["Frame", getGroundTrackFrameMode(pctx.latestFrameType)]);
    const n = pctx.latestTrack.times?.length ?? 0;
    if (n > 0) rows.push(["Point", `${idx + 1} of ${n}`]);
    if (time != null && Number.isFinite(time)) {
      rows.push(["Time", time.toFixed(2) + " s"]);
      const fmt = formatTimeSeconds(time);
      if (fmt && fmt !== time.toFixed(2) + " s") rows.push(["Elapsed", fmt]);
    }
    rows.push(["Lon", lon.toFixed(3) + "\u00B0"]);
    rows.push(["Lat", lat.toFixed(3) + "\u00B0"]);
    const alt = pctx.latestTrack.markerAlt?.[idx];
    if (alt != null && Number.isFinite(alt)) rows.push(["Altitude", alt.toFixed(1) + " km"]);
    const subsolar = getSubsolarAtIndex(pctx, idx);
    if (subsolar) {
      rows.push(["Subsolar", `${subsolar.lon.toFixed(1)}\u00B0, ${subsolar.lat.toFixed(1)}\u00B0`]);
      rows.push(["Illumination", isPointInSunlight(lon, lat, subsolar.lon, subsolar.lat) ? "Day" : "Night"]);
    }
    fillGroundTrackMetaTable(pctx, rows);
  }
}
