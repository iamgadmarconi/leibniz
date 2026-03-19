/**
 * Inbound response normalizers.
 *
 * Transform raw API response shapes into canonical internal forms so that
 * downstream code never has to know about transport-level field layouts.
 */

/**
 * Normalize body_ephemeris from MGA/MGADSM propagation responses
 * into position-only arrays: { name: [[x,y,z], ...] }
 */
export function normalizeBodyEphemeris(bodyEphemeris) {
  if (!bodyEphemeris) return null;
  return Object.fromEntries(
    Object.entries(bodyEphemeris).map(([k, v]) => [k, (v?.states ?? v)?.map?.((row) => row.slice(0, 3)) ?? v]),
  );
}

/**
 * Merge resolved event-trigger epochs back into the maneuver array so that
 * downstream renderers see concrete epoch values for event-based burns.
 */
export function mergeResolvedEpochs(maneuvers, resolvedEpochs) {
  if (!resolvedEpochs) return maneuvers;
  return maneuvers.map((m, i) => {
    if (m.trigger_type === "event" && resolvedEpochs[i] != null && isFinite(resolvedEpochs[i])) {
      return { ...m, epoch: resolvedEpochs[i] };
    }
    return m;
  });
}

/**
 * Safely extract diagnostics from a simulation result,
 * providing defaults for missing fields.
 */
export function normalizeDiagnostics(result) {
  const d = result?.diagnostics || {};
  return {
    accepted_steps: d.accepted_steps ?? 0,
    rejected_steps: d.rejected_steps ?? 0,
    wall_time_ms: d.wall_time_ms ?? 0,
  };
}
