/**
 * Shared error handling utilities.
 */

/** Extract a human-readable message from an error value. */
export function errorMessage(error) {
  if (error instanceof Error) return error.message;
  if (typeof error === "string") return error;
  return String(error);
}

/**
 * Create a `.catch()` handler that writes the error message to a status element.
 * @param {HTMLElement} statusEl - The element to write the error to.
 * @param {object} [opts]
 * @param {string} [opts.label] - Optional log prefix.
 * @param {function} [opts.log] - Optional logger (receives the full message).
 */
export function catchToStatus(statusEl, opts = {}) {
  const { label, log } = opts;
  return (error) => {
    const msg = errorMessage(error);
    if (label && log) log(`${label} error: ${msg}`);
    if (statusEl) {
      statusEl.textContent = `✗  ${msg}`;
      statusEl.className = "mini-status mini-status--error";
    }
  };
}

/** Explicit no-op for fire-and-forget `.catch(swallow)`. */
export function swallow() {}
