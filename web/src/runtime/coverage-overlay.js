/**
 * coverage-overlay.js
 *
 * Manages coverage overlays in the 3D scene: sensor footprint (animated) and
 * heatmap (static).  The footprint lives in scene space and uses the display-
 * frame basis to orient itself; the heatmap is parented to the body mesh so
 * it rotates with the body automatically.
 *
 * Follows the same factory pattern as overlay-scene.js.
 */

import { SCENE_SCALE } from "./scene-context.js";
import { createFootprintOverlay } from "./scene/coverage-footprint.js";
import { createHeatmapOverlay } from "./scene/coverage-heatmap.js";

export function initCoverageOverlay(sctx, { bodyManager }) {
  let footprint = null;
  let heatmap = null;
  let footprintBodyId = null;
  let heatmapBodyId = null;

  function resolveBody(bodyId) {
    const id = bodyId || "earth";
    const mesh = sctx.bodyMeshes[id];
    if (!mesh) return null;
    const radiusKm = bodyManager.getBodyRadiusKm(id);
    return { id, mesh, radiusKm };
  }

  // ── Footprint ────────────────────────────────────────────────────────

  function setCoverageFootprintData(bodyId, series) {
    const body = resolveBody(bodyId);
    if (!body) return;

    // Dispose previous if different body
    if (footprint && footprintBodyId !== body.id) {
      footprint.dispose();
      footprint = null;
    }

    if (!footprint) {
      footprint = createFootprintOverlay(sctx.scene, body.mesh, sctx);
      footprintBodyId = body.id;
    }

    footprint.setData(series);
  }

  function setCoverageFootprintVisible(visible) {
    if (footprint) footprint.setVisible(visible);
  }

  function updateFootprintTime(t) {
    if (footprint) footprint.setTime(t);
  }

  // ── Heatmap ──────────────────────────────────────────────────────────

  function setCoverageHeatmapData(bodyId, gridResult, metric) {
    const body = resolveBody(bodyId);
    if (!body) return;

    if (heatmap && heatmapBodyId !== body.id) {
      heatmap.dispose();
      heatmap = null;
    }

    if (!heatmap) {
      heatmap = createHeatmapOverlay(body.mesh, body.radiusKm, SCENE_SCALE);
      heatmapBodyId = body.id;
    }

    heatmap.setData(gridResult, metric);
  }

  function setCoverageHeatmapMetric(metric) {
    if (heatmap) heatmap.setMetric(metric);
  }

  function setCoverageHeatmapVisible(visible) {
    if (heatmap) heatmap.setVisible(visible);
  }

  function getCoverageHeatmapLegend() {
    return heatmap ? heatmap.getLegend() : null;
  }

  // ── Cleanup ──────────────────────────────────────────────────────────

  function dispose() {
    if (footprint) { footprint.dispose(); footprint = null; }
    if (heatmap) { heatmap.dispose(); heatmap = null; }
    footprintBodyId = null;
    heatmapBodyId = null;
  }

  return {
    setCoverageFootprintData,
    setCoverageFootprintVisible,
    updateFootprintTime,
    setCoverageHeatmapData,
    setCoverageHeatmapMetric,
    setCoverageHeatmapVisible,
    getCoverageHeatmapLegend,
    dispose,
  };
}
