import { getStateLabels, getDefaultPhaseYIndex, parseAxisIndex } from "./utils.js";

export function populatePhaseAxisSelectors(pctx, dim) {
  const labels = getStateLabels(dim, pctx.baseStateNames);
  const prevX = parseAxisIndex(pctx.phaseXSelectEl.value, 0, Math.max(1, dim));
  const prevY = parseAxisIndex(pctx.phaseYSelectEl.value, getDefaultPhaseYIndex(dim), Math.max(1, dim));

  pctx.phaseXSelectEl.innerHTML = "";
  pctx.phaseYSelectEl.innerHTML = "";

  for (const [idx, label] of labels.entries()) {
    const xOpt = pctx.root.createElement("option");
    xOpt.value = String(idx);
    xOpt.textContent = label;
    pctx.phaseXSelectEl.appendChild(xOpt);

    const yOpt = pctx.root.createElement("option");
    yOpt.value = String(idx);
    yOpt.textContent = label;
    pctx.phaseYSelectEl.appendChild(yOpt);
  }

  if (dim === 0) {
    pctx.phaseXSelectEl.disabled = true;
    pctx.phaseYSelectEl.disabled = true;
    return;
  }

  pctx.phaseXSelectEl.disabled = false;
  pctx.phaseYSelectEl.disabled = dim < 2;
  pctx.phaseXSelectEl.value = String(Math.min(prevX, dim - 1));
  pctx.phaseYSelectEl.value = String(Math.min(prevY, dim - 1));
}

export function renderPhasePlot(pctx) {
  const states = pctx.selectedTrajectory()?.states;
  if (!states || states.length === 0 || !states[0] || states[0].length === 0) return;

  const dim = states[0].length;
  const labels = getStateLabels(dim, pctx.baseStateNames);
  const cols = (idx) => states.map((row) => row[idx]);
  const xIdx = parseAxisIndex(pctx.phaseXSelectEl.value, 0, dim);
  const yIdx = parseAxisIndex(pctx.phaseYSelectEl.value, getDefaultPhaseYIndex(dim), dim);

  pctx.plotly.react(
    pctx.phaseEl.id,
    [
      {
        x: cols(xIdx),
        y: cols(yIdx),
        mode: "lines",
        line: { color: "#4cdf8b", width: 1.5 },
        hovertemplate: `${labels[xIdx]}: %{x}<br>${labels[yIdx]}: %{y}<extra></extra>`,
      },
    ],
    {
      ...pctx.plotLayout,
      xaxis: { ...pctx.plotLayout.xaxis, title: labels[xIdx] },
      yaxis: { ...pctx.plotLayout.yaxis, title: labels[yIdx] },
    },
    pctx.plotConfig,
  );
}
