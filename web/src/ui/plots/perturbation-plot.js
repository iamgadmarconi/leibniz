import { vecComponent, componentAxisLabel } from "./utils.js";

function parseAccelerationDiagnostics(pctx) {
  const diag = pctx.selectedTrajectory()?.acceleration_diagnostics;
  if (!diag) return null;
  if (!Array.isArray(diag.sample_times) || !Array.isArray(diag.term_ids)) return null;
  if (!diag.values_by_term || typeof diag.values_by_term !== "object") return null;
  return diag;
}

function populatePerturbationTermSelect(pctx, diag) {
  if (!pctx.hasPerturbationsPanel) return;
  const nextTermIds = Array.isArray(diag?.term_ids) ? diag.term_ids : [];
  const previous = new Set(
    Array.from(pctx.pertTermSelectEl.selectedOptions || []).map((opt) => opt.value),
  );

  pctx.pertTermSelectEl.innerHTML = "";
  for (const termId of nextTermIds) {
    const option = pctx.root.createElement("option");
    option.value = termId;
    option.textContent = termId;
    option.selected = previous.has(termId);
    pctx.pertTermSelectEl.appendChild(option);
  }

  if (pctx.pertTermSelectEl.selectedOptions.length === 0 && pctx.pertTermSelectEl.options.length > 0) {
    pctx.pertTermSelectEl.options[0].selected = true;
  }
}

function selectedPerturbationTerms(pctx, diag) {
  if (!pctx.hasPerturbationsPanel) return [];
  const selected = Array.from(pctx.pertTermSelectEl.selectedOptions || []).map((opt) => opt.value);
  if (selected.length > 0) return selected;
  const termIds = Array.isArray(diag?.term_ids) ? diag.term_ids : [];
  return termIds.slice(0, 1);
}

export function renderPerturbationPlot(pctx) {
  if (!pctx.hasPerturbationsPanel) return;
  const diag = parseAccelerationDiagnostics(pctx);
  if (!diag) {
    pctx.pertTermSelectEl.innerHTML = "";
    pctx.plotly.react(
      pctx.perturbationsPlotEl.id,
      [],
      {
        ...pctx.plotLayout,
        xaxis: { ...pctx.plotLayout.xaxis, title: "Time (s)" },
        yaxis: { ...pctx.plotLayout.yaxis, title: "Acceleration" },
        annotations: [
          {
            xref: "paper",
            yref: "paper",
            x: 0.5,
            y: 0.5,
            showarrow: false,
            font: { color: "#8b8fa3", size: 12 },
            text: "Enable acceleration diagnostics to view per-term traces.",
          },
        ],
      },
      pctx.plotConfig,
    );
    return;
  }

  populatePerturbationTermSelect(pctx, diag);
  const terms = selectedPerturbationTerms(pctx, diag);
  const component = pctx.pertComponentSelectEl.value || "norm";
  const sampleTimes = diag.sample_times;
  const traces = [];

  for (const termId of terms) {
    const samples = Array.isArray(diag.values_by_term?.[termId]) ? diag.values_by_term[termId] : [];
    traces.push({
      x: sampleTimes,
      y: samples.map((sample) => vecComponent(sample, component)),
      name: termId,
      mode: "lines",
    });
  }

  pctx.plotly.react(
    pctx.perturbationsPlotEl.id,
    traces,
    {
      ...pctx.plotLayout,
      margin: { ...pctx.plotLayout.margin, l: 70 },
      xaxis: { ...pctx.plotLayout.xaxis, title: "Time (s)" },
      yaxis: {
        ...pctx.plotLayout.yaxis,
        title: {
          text: `${componentAxisLabel(component)} (${diag.units || "model units"})`,
          standoff: 16,
        },
        automargin: true,
      },
      legend: { font: { color: "#8b8fa3" } },
      showlegend: true,
    },
    pctx.plotConfig,
  );
}
