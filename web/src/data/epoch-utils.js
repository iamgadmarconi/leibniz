/**
 * Utilities for handling Epoch objects from the new API.
 *
 * The server now returns epochs as { value: number, unit: string } objects
 * instead of plain ISO strings.  These helpers convert them to display-ready
 * strings or extract the raw numeric value.
 */

// J2000 epoch: 2000-01-01T11:58:55.816Z in Unix milliseconds
const J2000_UNIX_MS = 946727935816;

/**
 * Convert ET seconds to a JavaScript Date.
 * Approximate: ignores the ~70 s TDB-UTC offset (negligible for plots).
 */
export function etToDate(etSeconds) {
  return new Date(J2000_UNIX_MS + etSeconds * 1000);
}

/**
 * Format an Epoch value to an ISO-like UTC string for display.
 *
 * Accepts:
 *  - { value, unit } Epoch object  -> converts ET seconds to ISO string
 *  - plain string                   -> returned as-is
 *  - number                         -> treated as ET seconds
 *  - null/undefined                 -> returns fallback
 */
export function formatEpoch(epoch, fallback = "") {
  if (epoch == null) return fallback;
  if (typeof epoch === "string") return epoch;
  if (typeof epoch === "number") {
    return Number.isFinite(epoch) ? etToDate(epoch).toISOString().slice(0, 19) : fallback;
  }
  if (typeof epoch === "object" && "value" in epoch) {
    const val = Number(epoch.value);
    return Number.isFinite(val) ? etToDate(val).toISOString().slice(0, 19) : fallback;
  }
  return fallback;
}

/**
 * Extract the raw numeric value from an Epoch (ET seconds).
 */
export function epochValue(epoch) {
  if (epoch == null) return NaN;
  if (typeof epoch === "number") return epoch;
  if (typeof epoch === "object" && "value" in epoch) return Number(epoch.value);
  return NaN;
}

/**
 * Map an array of Epoch objects to ISO date strings (for Plotly axes).
 */
export function formatEpochArray(epochs) {
  return Array.isArray(epochs) ? epochs.map((e) => formatEpoch(e)) : [];
}
