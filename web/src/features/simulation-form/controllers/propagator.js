/**
 * PropagatorController — owns time span, integrator config, and diagnostics.
 * Maps to PropagatorSpec on the server.
 */

export function createPropagatorController({ root }) {
  const el = (id) => root.getElementById(id) || root.querySelector(`[data-role="${id}"]`);

  const elements = {
    t0: () => el("t0"),
    tf: () => el("tf"),
    npts: () => el("npts"),
    method: () => el("method"),
    rtol: () => el("rtol"),
    atol: () => el("atol"),
    accelEnabled: () => el("accelDiagnosticsEnabled"),
    accelMaxPoints: () => el("accelDiagnosticsMaxPoints"),
    accelParams: () => el("accelDiagnosticsParams"),
  };

  function bindEvents() {
    const enabled = elements.accelEnabled();
    const params = elements.accelParams();
    if (enabled && params) {
      const sync = () => { params.style.display = enabled.checked ? "block" : "none"; };
      enabled.onchange = sync;
      sync();
    }
  }

  function getIntegratorConfig() {
    return {
      method: elements.method()?.value || "dop853",
      rtol: parseFloat(elements.rtol()?.value) || 1e-12,
      atol: parseFloat(elements.atol()?.value) || 1e-12,
    };
  }

  function getTimeSpan() {
    return [parseFloat(elements.t0()?.value) || 0, parseFloat(elements.tf()?.value) || 5400];
  }

  function getNumPoints() {
    return parseInt(elements.npts()?.value, 10) || 2000;
  }

  function toPayload() {
    const result = { integrator: getIntegratorConfig() };
    const enabled = elements.accelEnabled();
    if (enabled?.checked) {
      result.diagnostics = {
        enabled: true,
        max_points: Math.max(1, parseInt(elements.accelMaxPoints()?.value ?? "4000", 10) || 4000),
      };
    }
    return result;
  }

  function getState() {
    return { ...getIntegratorConfig(), timeSpan: getTimeSpan(), numPoints: getNumPoints() };
  }

  return {
    bindEvents,
    getIntegratorConfig,
    getTimeSpan,
    getNumPoints,
    toPayload,
    getState,
  };
}
