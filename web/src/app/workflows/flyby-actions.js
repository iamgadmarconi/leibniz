/**
 * Flyby workflow actions: Tisserand graph rendering, MGA sequence enumeration,
 * global optimization, and ranked result display.
 */

import flatpickr from "flatpickr";
import { createBodySelector } from "../../ui/body-selector.js";
import { getBodyDisplayName } from "../../features/simulation-form/body-systems.js";
import { bodyColors } from "../constants.js";

const TISSERAND_COLORS = {
  mercury: "#8C7E6C",
  venus: "#E8CDA0",
  earth: "#2B65EC",
  mars: "#C1440E",
  jupiter: "#C88B3A",
  saturn: "#F4D03F",
};

function escapeHtml(value) {
  return String(value ?? "")
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");
}

const TISSERAND_BODY_IDS = ["venus", "earth", "mars", "jupiter", "saturn"];
const FLYBY_BODY_IDS = ["venus", "earth", "mars", "jupiter"];

function bodyEntriesFromIds(ids, colors = bodyColors) {
  return ids.map((id) => ({
    id,
    label: getBodyDisplayName(id),
    color: colors[id] || "#808080",
  }));
}

export function createFlybyActions({
  appendWorkflowLog,
  setMiniStatus,
  plotController,
  fetchTisserandGraph,
  fetchMGAEnumerate,
  fetchMGAOptimize,
  els,
}) {
  let tisserandData = null;
  let mgaResult = null;
  let optimizeResult = null;
  let enumeratedSequences = [];
  let selectedSequence = null;

  let tisserandSelectedIds = new Set(["venus", "earth", "mars", "jupiter"]);
  let flybySelectedIds = new Set(["venus", "earth", "mars"]);

  const tisserandBodySelector = els.workflowTisserandBodiesEl
    ? createBodySelector({
        container: els.workflowTisserandBodiesEl,
        bodyEntries: bodyEntriesFromIds(TISSERAND_BODY_IDS, TISSERAND_COLORS),
        selectedIds: tisserandSelectedIds,
        onSelectionChange: (next) => {
          tisserandSelectedIds = next;
          tisserandBodySelector?.update({ selectedIds: next });
        },
        groupLabel: "Bodies",
      })
    : null;

  const flybyBodySelector = els.workflowMgaFlybyCandidatesEl
    ? createBodySelector({
        container: els.workflowMgaFlybyCandidatesEl,
        bodyEntries: bodyEntriesFromIds(FLYBY_BODY_IDS, TISSERAND_COLORS),
        selectedIds: flybySelectedIds,
        onSelectionChange: (next) => {
          flybySelectedIds = next;
          flybyBodySelector?.update({ selectedIds: next });
        },
        groupLabel: "Flyby candidates",
      })
    : null;

  const launchRangePicker = els.workflowMgaLaunchRangeEl
    ? flatpickr(els.workflowMgaLaunchRangeEl, {
        mode: "range",
        dateFormat: "Y-m-d",
        allowInput: false,
        clickOpens: true,
        disableMobile: true,
        defaultDate: (() => {
          const y = new Date().getUTCFullYear();
          return [`${y}-01-01`, `${y}-12-31`];
        })(),
      })
    : null;

  function readLaunchRange() {
    const picker = launchRangePicker;
    const selectedDates = Array.isArray(picker?.selectedDates) ? picker.selectedDates : [];
    if (selectedDates.length >= 2 && typeof picker?.formatDate === "function") {
      return {
        start: picker.formatDate(selectedDates[0], "Y-m-d"),
        end: picker.formatDate(selectedDates[1], "Y-m-d"),
      };
    }
    const raw = String(els.workflowMgaLaunchRangeEl?.value || "").trim();
    const parts = raw.split(" to ").map((p) => p.trim()).filter(Boolean);
    return { start: parts[0] || "", end: parts[1] || "" };
  }

  function readTisserandParams() {
    const bodies = Array.from(tisserandSelectedIds);
    return {
      bodies: bodies.length > 0 ? bodies : ["venus", "earth", "mars", "jupiter"],
      v_inf_min: parseFloat(els.workflowTisserandVinfMinEl?.value) || 1.0,
      v_inf_max: parseFloat(els.workflowTisserandVinfMaxEl?.value) || 15.0,
      n_contours: parseInt(els.workflowTisserandNContoursEl?.value, 10) || 10,
    };
  }

  function readMgaParams() {
    const flybyCandidates = Array.from(flybySelectedIds);

    const maxTotalTofRaw = els.workflowMgaMaxTotalTofEl?.value;
    const maxC3Raw = els.workflowMgaMaxC3El?.value;
    const maxArrVinfRaw = els.workflowMgaMaxArrVinfEl?.value;

    return {
      departure_body: els.workflowMgaDepartureBodyEl?.value || "earth",
      arrival_body: els.workflowMgaArrivalBodyEl?.value || "mars",
      flyby_candidates: flybyCandidates.length > 0 ? flybyCandidates : ["venus", "earth", "mars"],
      max_flybys: parseInt(els.workflowMgaMaxFlybysEl?.value, 10) || 2,
      allow_resonant: els.workflowMgaAllowResonantEl?.checked || false,
      ...(function () {
        const r = readLaunchRange();
        return { launch_start: r.start, launch_end: r.end };
      })(),
      tof_min: parseFloat(els.workflowMgaTofMinEl?.value) || 60,
      tof_max: parseFloat(els.workflowMgaTofMaxEl?.value) || 500,
      max_total_tof_days: maxTotalTofRaw ? parseFloat(maxTotalTofRaw) : null,
      max_c3: maxC3Raw ? parseFloat(maxC3Raw) : null,
      max_arrival_vinf: maxArrVinfRaw ? parseFloat(maxArrVinfRaw) : null,
      departure_altitude_km: parseFloat(els.workflowMgaDepartureAltitudeEl?.value) || 200,
      arrival_altitude_km: parseFloat(els.workflowMgaArrivalAltitudeEl?.value) || 300,
      population_size: parseInt(els.workflowMgaPopSizeEl?.value, 10) || 0,
      generations: parseInt(els.workflowMgaGenerationsEl?.value, 10) || 500,
    };
  }

  function setStatus(el, text, type = "") {
    if (!el) return;
    el.textContent = text;
    el.className = "mini-status" + (type ? ` mini-status--${type}` : "");
  }

  // ---- Tisserand ----

  async function computeTisserandGraph() {
    const params = readTisserandParams();
    setStatus(els.workflowTisserandStatusEl, "Computing...");
    appendWorkflowLog(`Computing Tisserand graph for ${params.bodies.join(", ")}...`);

    try {
      const data = await fetchTisserandGraph({
        bodies: params.bodies,
        v_inf_min: params.v_inf_min,
        v_inf_max: params.v_inf_max,
        n_contours: params.n_contours,
        n_points: 100,
      });

      tisserandData = data;
      renderTisserandPlot(data);
      const bodyCount = data.grids?.length || 0;
      setStatus(els.workflowTisserandStatusEl, `Done (${bodyCount} bodies)`, "ok");
      appendWorkflowLog(`Tisserand graph ready (${bodyCount} bodies).`);
      return data;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(els.workflowTisserandStatusEl, `Error: ${msg}`, "error");
      appendWorkflowLog(`Tisserand graph failed: ${msg}`);
      throw error;
    }
  }

  function renderTisserandPlot(data) {
    if (!plotController || !data?.grids?.length) return;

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

    plotController.renderWorkflowPanel({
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
    plotController.activateWorkflowTab();
  }

  // ---- Enumerate ----

  async function enumerateMGASequences() {
    const params = readMgaParams();
    setStatus(els.workflowMgaStatusEl, "Enumerating...");
    appendWorkflowLog(
      `Enumerating sequences: ${params.departure_body} → ${params.arrival_body}, ` +
      `candidates: ${params.flyby_candidates.join(", ")}, max flybys: ${params.max_flybys}...`,
    );

    try {
      const result = await fetchMGAEnumerate({
        departure_body: params.departure_body,
        arrival_body: params.arrival_body,
        flyby_candidates: params.flyby_candidates,
        max_flybys: params.max_flybys,
        allow_resonant: params.allow_resonant,
      });

      enumeratedSequences = result.sequences || [];
      const count = enumeratedSequences.length;

      setStatus(els.workflowMgaStatusEl, `Found ${count} sequence(s)`, "ok");
      appendWorkflowLog(`Found ${count} candidate sequence(s).`);
      renderSequenceList(enumeratedSequences);
      return result;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(els.workflowMgaStatusEl, `Error: ${msg}`, "error");
      appendWorkflowLog(`Sequence enumeration failed: ${msg}`);
      throw error;
    }
  }

  function renderSequenceList(sequences) {
    if (!els.workflowMgaSequenceListEl) return;
    if (!sequences || sequences.length === 0) {
      els.workflowMgaSequenceListEl.innerHTML =
        '<div class="workflow-meta-empty">No sequences enumerated.</div>';
      return;
    }

    const rows = sequences.slice(0, 50).map((seq, idx) => {
      const label = escapeHtml(Array.isArray(seq) ? seq.join(" → ") : String(seq));
      return `<div class="workflow-sequence-card" data-seq-idx="${idx}">${label}</div>`;
    });

    const suffix = sequences.length > 50 ? `<div class="workflow-meta-empty">… and ${sequences.length - 50} more</div>` : "";

    els.workflowMgaSequenceListEl.innerHTML =
      `<div class="workflow-meta-title">Candidate Sequences (click to optimize)</div>` +
      `<div class="workflow-sequence-list">${rows.join("")}</div>` + suffix;

    els.workflowMgaSequenceListEl.querySelectorAll(".workflow-sequence-card").forEach((row) => {
      row.addEventListener("click", () => {
        const idx = parseInt(row.dataset.seqIdx, 10);
        if (Number.isFinite(idx) && sequences[idx]) {
          selectedSequence = sequences[idx];
          appendWorkflowLog(`Selected sequence: ${sequences[idx].join(" → ")}`);
          row.parentElement?.querySelectorAll(".workflow-sequence-card").forEach((c) =>
            c.classList.remove("workflow-sequence-card--selected"));
          row.classList.add("workflow-sequence-card--selected");
        }
      });
    });
  }

  // ---- Optimize ----

  async function optimizeMGASequence() {
    const params = readMgaParams();

    if (!params.launch_start || !params.launch_end) {
      setStatus(els.workflowMgaStatusEl, "Launch window start/end required", "error");
      return;
    }

    const sequence = selectedSequence || [params.departure_body, params.arrival_body];

    setStatus(els.workflowMgaStatusEl, "Optimizing (this may take a while)...");
    appendWorkflowLog(
      `Optimizing sequence: ${sequence.join(" → ")} ` +
      `(window: ${params.launch_start} to ${params.launch_end}, ` +
      `TOF: ${params.tof_min}–${params.tof_max} d, ` +
      `pop=${params.population_size || "auto"}, gen=${params.generations})...`,
    );

    try {
      const body = {
        sequence,
        launch_window: [params.launch_start, params.launch_end],
        tof_bounds_days: [params.tof_min, params.tof_max],
        departure_altitude_km: params.departure_altitude_km,
        arrival_altitude_km: params.arrival_altitude_km,
        population_size: params.population_size,
        generations: params.generations,
      };
      if (params.max_total_tof_days != null) body.max_total_tof_days = params.max_total_tof_days;
      if (params.max_c3 != null) body.max_c3 = params.max_c3;
      if (params.max_arrival_vinf != null) body.max_arrival_vinf = params.max_arrival_vinf;

      const result = await fetchMGAOptimize(body);
      optimizeResult = result;

      const nSolutions = result.solutions?.length || 0;
      if (nSolutions > 0) {
        setStatus(
          els.workflowMgaStatusEl,
          `Best ΔV = ${result.best_dv.toFixed(3)} km/s (${nSolutions} solutions, ${result.f_evals} evals)`,
          "ok",
        );
        appendWorkflowLog(
          `Optimization complete: best ΔV = ${result.best_dv.toFixed(3)} km/s, ` +
          `${nSolutions} solution(s), ${result.f_evals} evaluations.`,
        );
        renderOptimizeResults(result);
      } else {
        setStatus(els.workflowMgaStatusEl, "No feasible solutions found", "error");
        appendWorkflowLog("Optimization found no feasible solutions.");
      }

      return result;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(els.workflowMgaStatusEl, `Error: ${msg}`, "error");
      appendWorkflowLog(`MGA optimization failed: ${msg}`);
      throw error;
    }
  }

  function renderOptimizeResults(result) {
    if (!els.workflowMgaResultEl) return;
    const solutions = result.solutions || [];
    if (solutions.length === 0) {
      els.workflowMgaResultEl.innerHTML =
        '<div class="workflow-meta-empty">No feasible solutions.</div>';
      return;
    }

    const rows = solutions.slice(0, 15).map((sol, idx) => {
      const launchStr = sol.launch_epoch_utc || sol.launch_epoch_et?.toFixed(0) || "—";
      const tofStr = sol.total_tof_days?.toFixed(0) || "—";
      return `<div class="workflow-sequence-card workflow-solution-card" data-sol-idx="${idx}">
        <strong>#${idx + 1}</strong> ΔV = ${sol.total_dv.toFixed(3)} km/s &middot;
        Launch: ${escapeHtml(launchStr)} &middot; TOF: ${tofStr} d
      </div>`;
    });

    els.workflowMgaResultEl.innerHTML =
      `<div class="workflow-meta-title">Ranked Solutions (click to inspect)</div>` +
      `<div class="workflow-sequence-list">${rows.join("")}</div>`;

    els.workflowMgaResultEl.querySelectorAll(".workflow-solution-card").forEach((row) => {
      row.addEventListener("click", () => {
        const idx = parseInt(row.dataset.solIdx, 10);
        if (Number.isFinite(idx) && solutions[idx]) {
          renderSolutionDetail(solutions[idx]);
          row.parentElement?.querySelectorAll(".workflow-solution-card").forEach((c) =>
            c.classList.remove("workflow-sequence-card--selected"));
          row.classList.add("workflow-sequence-card--selected");
        }
      });
    });

    // Auto-select the best solution
    if (solutions.length > 0) {
      renderSolutionDetail(solutions[0]);
    }
  }

  function renderSolutionDetail(sol) {
    mgaResult = sol;
    renderMgaDvBarChart(sol);
  }

  // ---- Result rendering ----

  function buildMgaResultHtml(result) {
    if (!result) {
      return '<div class="workflow-meta-empty">No result.</div>';
    }

    const legRows = (result.legs || []).map((leg, i) => {
      const dsmCell = leg.dsm_dv > 0.001 ? leg.dsm_dv.toFixed(3) : "—";
      return `<tr>
        <td>${i + 1}</td>
        <td>${escapeHtml(leg.departure_body)} → ${escapeHtml(leg.arrival_body)}</td>
        <td>${leg.tof_days?.toFixed(1) ?? "—"}</td>
        <td>${leg.v_inf_dep_mag?.toFixed(3) ?? "—"}</td>
        <td>${leg.v_inf_arr_mag?.toFixed(3) ?? "—"}</td>
        <td>${dsmCell}</td>
      </tr>`;
    }).join("");

    const launchStr = result.launch_epoch_utc || "—";

    return `
      <div class="workflow-meta-title">ΔV Budget</div>
      <table class="workflow-coeff-table" style="width:100%;font-size:0.82em;">
        <tbody>
          <tr><td>Launch</td><td>${escapeHtml(launchStr)}</td></tr>
          <tr><td>Departure ΔV</td><td>${result.departure_dv.toFixed(3)} km/s</td></tr>
          <tr><td>C3 (departure)</td><td>${result.c3_departure.toFixed(2)} km²/s²</td></tr>
          <tr><td>Arrival ΔV</td><td>${result.arrival_dv.toFixed(3)} km/s</td></tr>
          <tr><td>Total ΔV</td><td><strong>${result.total_dv.toFixed(3)} km/s</strong></td></tr>
          <tr><td>Total TOF</td><td>${result.total_tof_days.toFixed(1)} days</td></tr>
        </tbody>
      </table>
      ${legRows ? `
      <div class="workflow-meta-title" style="margin-top:6px;">Leg Details</div>
      <table class="workflow-coeff-table" style="width:100%;font-size:0.78em;">
        <thead><tr><th>#</th><th>Leg</th><th>TOF (d)</th><th>v∞,dep</th><th>v∞,arr</th><th>DSM ΔV</th></tr></thead>
        <tbody>${legRows}</tbody>
      </table>` : ""}
    `;
  }

  function renderMgaDvBarChart(result) {
    if (!plotController) return;

    const labels = [];
    const values = [];

    labels.push("Departure");
    values.push(result.departure_dv);

    for (let i = 0; i < (result.legs || []).length; i++) {
      const leg = result.legs[i];
      if (leg.dsm_dv > 0.001) {
        labels.push(`DSM ${i + 1}`);
        values.push(leg.dsm_dv);
      }
    }

    labels.push("Arrival");
    values.push(result.arrival_dv);

    const traces = [{
      x: labels,
      y: values,
      type: "bar",
      marker: { color: labels.map((_, i) => i === 0 ? "#2B65EC" : i === labels.length - 1 ? "#C1440E" : "#C88B3A") },
      hovertemplate: "%{x}: %{y:.3f} km/s<extra></extra>",
    }];

    plotController.renderWorkflowPanel({
      traces,
      title: `MGA ΔV Budget — Total: ${result.total_dv.toFixed(3)} km/s`,
      xLabel: "Maneuver",
      yLabel: "ΔV (km/s)",
      showLegend: false,
      metaHtml: buildMgaResultHtml(result),
    });
    plotController.activateWorkflowTab();
  }

  // ---- Bind events ----

  function bindEvents() {
    els.workflowTisserandComputeBtnEl?.addEventListener("click", () => {
      computeTisserandGraph().catch(() => {});
    });
    els.workflowMgaEnumerateBtnEl?.addEventListener("click", () => {
      enumerateMGASequences().catch(() => {});
    });
    els.workflowMgaOptimizeBtnEl?.addEventListener("click", () => {
      optimizeMGASequence().catch(() => {});
    });
  }

  bindEvents();

  return {
    computeTisserandGraph,
    optimizeMGASequence,
    enumerateMGASequences,
    getTisserandData() { return tisserandData; },
    getMgaResult() { return mgaResult; },
    getOptimizeResult() { return optimizeResult; },
  };
}
