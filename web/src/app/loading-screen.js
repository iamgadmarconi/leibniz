const DEFAULT_STATUS = "Initializing runtime";
const DEFAULT_DETAIL = "Loading scene assets and warming startup caches.";

function wait(ms) {
  return new Promise((resolve) => {
    setTimeout(resolve, ms);
  });
}

export function createLoadingScreenController(root = document) {
  const overlayEl = root.getElementById("appLoadingOverlay");
  const statusEl = root.getElementById("appLoadingStatus");
  const detailEl = root.getElementById("appLoadingDetail");
  const startedAt = Date.now();

  if (!overlayEl || !statusEl || !detailEl) {
    const noop = () => {};
    return {
      setState: noop,
      fail: noop,
      finish: async () => {},
    };
  }

  function setState({ status = DEFAULT_STATUS, detail = DEFAULT_DETAIL } = {}) {
    statusEl.textContent = status;
    detailEl.textContent = detail;
  }

  function fail(status, detail) {
    overlayEl.classList.add("is-error");
    setState({
      status: status || "Startup failed",
      detail: detail || "Check the console for more details.",
    });
  }

  async function finish({ minVisibleMs = 900 } = {}) {
    const elapsed = Date.now() - startedAt;
    if (elapsed < minVisibleMs) {
      await wait(minVisibleMs - elapsed);
    }
    overlayEl.classList.add("is-hidden");
    overlayEl.setAttribute("aria-hidden", "true");
    overlayEl.setAttribute("aria-busy", "false");
    await wait(420);
    overlayEl.remove();
  }

  setState();

  return {
    setState,
    fail,
    finish,
  };
}
