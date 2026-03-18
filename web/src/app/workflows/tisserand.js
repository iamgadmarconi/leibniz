/**
 * Tisserand graph workflow: body selection, parameter reading, computation,
 * and contour plot rendering.
 */

import { createBodySelector } from "../../ui/body-selector.js";
import { swallow } from "../errors.js";
import { TISSERAND_COLORS, bodyEntriesFromCatalog } from "./flyby-shared.js";

/**
 * Creates a self-contained Tisserand graph workflow.
 *
 * @param {object} ctx
 * @param {object} ctx.els          — DOM element references
 * @param {object} ctx.api          — { fetchTisserandGraph }
 * @param {object} ctx.plot         — plot controller (renderWorkflowPanel, activateWorkflowTab)
 * @param {object} ctx.logger       — { append }
 * @returns {{ actions: { computeTisserandGraph: Function }, setBodyCatalog: Function }}
 */
export function createTisserandWorkflow(ctx) {
  let tisserandData = null;
  let tisserandSelectedIds = new Set(["venus", "earth", "mars", "jupiter"]);

  function setStatus(text, type = "") {
    const el = ctx.els.workflowTisserandStatusEl;
    if (!el) return;
    el.textContent = text;
    el.className = "mini-status" + (type ? ` mini-status--${type}` : "");
  }

  function getBodyEntries() {
    return bodyEntriesFromCatalog(_bodyCatalog);
  }

  let _bodyCatalog = [];

  const tisserandBodySelector = ctx.els.workflowTisserandBodiesEl
    ? createBodySelector({
        container: ctx.els.workflowTisserandBodiesEl,
        bodyEntries: getBodyEntries(),
        selectedIds: tisserandSelectedIds,
        onSelectionChange: (next) => {
          tisserandSelectedIds = next;
          tisserandBodySelector?.update({ selectedIds: next });
        },
        groupLabel: "Bodies",
      })
    : null;

  function syncBodyControls() {
    const entries = getBodyEntries();
    const validIds = new Set(entries.map((entry) => entry.id));

    tisserandSelectedIds = new Set(
      Array.from(tisserandSelectedIds).filter((id) => validIds.has(id)),
    );
    tisserandBodySelector?.update({
      bodyEntries: entries,
      selectedIds: tisserandSelectedIds,
    });
  }

  function readTisserandParams() {
    const bodies = Array.from(tisserandSelectedIds);
    return {
      bodies: bodies.length > 0 ? bodies : ["venus", "earth", "mars", "jupiter"],
      v_inf_min: parseFloat(ctx.els.workflowTisserandVinfMinEl?.value) || 1.0,
      v_inf_max: parseFloat(ctx.els.workflowTisserandVinfMaxEl?.value) || 15.0,
      n_contours: parseInt(ctx.els.workflowTisserandNContoursEl?.value, 10) || 10,
    };
  }

  async function computeTisserandGraph() {
    const params = readTisserandParams();
    setStatus("Computing...");
    ctx.logger.append(`Computing Tisserand graph for ${params.bodies.join(", ")}...`);

    try {
      const data = await ctx.api.fetchTisserandGraph({
        bodies: params.bodies,
        v_inf_min: params.v_inf_min,
        v_inf_max: params.v_inf_max,
        n_contours: params.n_contours,
        n_points: 100,
      });

      tisserandData = data;
      renderTisserandPlot(data);
      const bodyCount = data.grids?.length || 0;
      setStatus(`Done (${bodyCount} bodies)`, "ok");
      ctx.logger.append(`Tisserand graph ready (${bodyCount} bodies).`);
      return data;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(`Error: ${msg}`, "error");
      ctx.logger.append(`Tisserand graph failed: ${msg}`);
      throw error;
    }
  }

  function renderTisserandPlot(data) {
    if (!ctx.plot || !data?.grids?.length) return;

    const traces = [];

    for (const grid of data.grids) {
      const bodyColor = grid.color || TISSERAND_COLORS[grid.body_id] || "#888888";

      for (let i = 0; i < (grid.contours || []).length; i++) {
        const contour = grid.contours[i];
        if (!contour.r_p_au?.length) continue;

        traces.push({
          x: contour.r_p_au,
          y: contour.r_a_au,
          type: "scatter",
          mode: "lines",
          name: `${grid.body_id} v∞=${contour.v_inf.toFixed(1)}`,
          line: {
            color: bodyColor,
            width: i === 0 ? 2 : 1,
            dash: i % 3 === 0 ? "solid" : "dash",
          },
          showlegend: i === 0,
          legendgroup: grid.body_id,
          hovertemplate:
            `${grid.body_id} v∞=${contour.v_inf.toFixed(1)} km/s<br>` +
            `r_p: %{x:.2f} AU<br>r_a: %{y:.2f} AU<extra></extra>`,
        });
      }
    }

    ctx.plot.renderWorkflowPanel({
      traces,
      title: "Tisserand Graph",
      xLabel: "Periapsis Distance (AU)",
      yLabel: "Apoapsis Distance (AU)",
      showLegend: true,
      layout: {
        xaxis: { range: [0, 6] },
        yaxis: { range: [0, 12] },
      },
    });
    ctx.plot.activateWorkflowTab();
  }

  // ---- Bind events ----

  ctx.els.workflowTisserandComputeBtnEl?.addEventListener("click", () => {
    computeTisserandGraph().catch(swallow);
  });

  // ---- Initial sync ----

  syncBodyControls();

  // ---- Public API ----

  function setBodyCatalog(catalog) {
    _bodyCatalog = Array.isArray(catalog) ? [...catalog] : [];
    syncBodyControls();
  }

  return {
    actions: {
      computeTisserandGraph,
    },
    setBodyCatalog,
  };
}
