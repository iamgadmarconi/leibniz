function getRequiredElement(root, id) {
  const el = root.getElementById(id);
  if (!el) throw new Error(`Missing required element #${id}`);
  return el;
}

function findNearestTimeIndex(times, t) {
  if (!times || times.length === 0) return 0;
  const lastIdx = times.length - 1;
  if (t <= times[0]) return 0;
  if (t >= times[lastIdx]) return lastIdx;

  let lo = 0;
  let hi = lastIdx;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid;
  }
  return Math.abs(times[lo] - t) <= Math.abs(times[hi] - t) ? lo : hi;
}

function clampIndex(rawIndex, maxIndex) {
  const idx = parseInt(rawIndex, 10);
  if (Number.isNaN(idx)) return 0;
  return Math.max(0, Math.min(maxIndex, idx));
}

export function setupPlayback(times, deps) {
  if (!Array.isArray(times) || times.length === 0) {
    throw new Error("setupPlayback requires non-empty times");
  }

  const {
    root = typeof document !== "undefined" ? document : null,
    setAnimationTime,
    setScrubberCallback,
    onTimeUpdate = null,
  } = deps || {};

  if (!root) throw new Error("setupPlayback requires a root document");
  if (typeof setAnimationTime !== "function") {
    throw new Error("setupPlayback requires setAnimationTime");
  }
  if (typeof setScrubberCallback !== "function") {
    throw new Error("setupPlayback requires setScrubberCallback");
  }

  const scrubberEl = getRequiredElement(root, "timeScrubber");
  const pointReadoutEl = getRequiredElement(root, "pointReadout");
  const timeReadoutEl = getRequiredElement(root, "timeReadout");

  const updateReadouts = (idx, t) => {
    pointReadoutEl.textContent = `pt ${idx + 1}/${times.length}`;
    timeReadoutEl.textContent = `${t.toFixed(1)} s`;
  };

  scrubberEl.min = 0;
  scrubberEl.max = times.length - 1;
  scrubberEl.step = 1;
  scrubberEl.value = 0;
  updateReadouts(0, times[0]);

  const SCRUB_PLOT_THROTTLE_MS = 50;
  let lastPlotUpdateMs = 0;
  let pendingPlotT = null;
  let plotThrottleId = null;

  const flushPendingPlotUpdate = () => {
    if (pendingPlotT == null || typeof onTimeUpdate !== "function") return;
    const t = pendingPlotT;
    pendingPlotT = null;
    onTimeUpdate(t);
  };

  const maybeSchedulePlotUpdate = (t) => {
    if (typeof onTimeUpdate !== "function") return;
    const now = typeof performance !== "undefined" ? performance.now() : Date.now();
    if (now - lastPlotUpdateMs >= SCRUB_PLOT_THROTTLE_MS) {
      lastPlotUpdateMs = now;
      if (plotThrottleId != null) {
        clearTimeout(plotThrottleId);
        plotThrottleId = null;
      }
      onTimeUpdate(t);
    } else {
      pendingPlotT = t;
      if (plotThrottleId == null) {
        plotThrottleId = setTimeout(() => {
          plotThrottleId = null;
          lastPlotUpdateMs = typeof performance !== "undefined" ? performance.now() : Date.now();
          flushPendingPlotUpdate();
        }, SCRUB_PLOT_THROTTLE_MS);
      }
    }
  };

  scrubberEl.oninput = () => {
    const idx = clampIndex(scrubberEl.value, times.length - 1);
    const t = times[idx];
    updateReadouts(idx, t);
    setAnimationTime(t);
    maybeSchedulePlotUpdate(t);
  };

  setScrubberCallback((t) => {
    const bestIdx = findNearestTimeIndex(times, t);
    scrubberEl.value = bestIdx;
    updateReadouts(bestIdx, t);
    maybeSchedulePlotUpdate(t);
  });
}

export function bindPlaybackControls(deps) {
  const {
    root = typeof document !== "undefined" ? document : null,
    setAnimationPlaying,
    setAnimationSpeed,
  } = deps || {};

  if (!root) throw new Error("bindPlaybackControls requires a root document");
  if (typeof setAnimationPlaying !== "function") {
    throw new Error("bindPlaybackControls requires setAnimationPlaying");
  }
  if (typeof setAnimationSpeed !== "function") {
    throw new Error("bindPlaybackControls requires setAnimationSpeed");
  }

  const playPauseBtnEl = getRequiredElement(root, "playPauseBtn");
  const speedSelectEl = getRequiredElement(root, "speedSelect");

  playPauseBtnEl.onclick = () => {
    if (playPauseBtnEl.textContent === "\u25B6") {
      playPauseBtnEl.textContent = "\u23F8";
      setAnimationPlaying(true);
    } else {
      playPauseBtnEl.textContent = "\u25B6";
      setAnimationPlaying(false);
    }
  };

  speedSelectEl.onchange = (event) => {
    const nextSpeed = parseFloat(event.target.value);
    setAnimationSpeed(nextSpeed);
  };
}
