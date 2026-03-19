const PLOTLY_CDN_URL = "https://cdn.plot.ly/plotly-2.35.2.min.js";

/** @type {Promise<typeof globalThis.Plotly> | null} */
let cached = null;

/**
 * Lazily load Plotly from the CDN.  Returns the same promise on every call so
 * the script is only injected once.
 *
 * @returns {Promise<typeof globalThis.Plotly>}
 */
export function loadPlotly() {
  if (cached) return cached;

  if (globalThis.Plotly) {
    cached = Promise.resolve(globalThis.Plotly);
    return cached;
  }

  cached = new Promise((resolve, reject) => {
    const script = document.createElement("script");
    script.src = PLOTLY_CDN_URL;
    script.async = true;
    script.onload = () => {
      if (globalThis.Plotly) {
        resolve(globalThis.Plotly);
      } else {
        reject(new Error("Plotly script loaded but globalThis.Plotly is not defined"));
      }
    };
    script.onerror = () => {
      cached = null; // allow retry on failure
      reject(new Error(`Failed to load Plotly from ${PLOTLY_CDN_URL}`));
    };
    document.head.appendChild(script);
  });

  return cached;
}
