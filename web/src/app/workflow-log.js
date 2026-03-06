export function createWorkflowLogger(logStreamEl) {
  function append(message) {
    if (!logStreamEl) return;
    const timestamp = new Date().toISOString().slice(11, 19);
    const line = document.createElement("div");
    line.className = "workflow-log-line";
    line.textContent = `[${timestamp}] ${message}`;
    logStreamEl.appendChild(line);
    while (logStreamEl.children.length > 200) {
      logStreamEl.removeChild(logStreamEl.firstChild);
    }
    logStreamEl.scrollTop = logStreamEl.scrollHeight;
  }

  function appendMany(logs) {
    if (!Array.isArray(logs)) return;
    for (const msg of logs) {
      if (typeof msg === "string" && msg.trim()) append(msg.trim());
    }
  }

  return { append, appendMany };
}
