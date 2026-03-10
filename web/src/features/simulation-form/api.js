async function readErrorBody(response) {
  try {
    return await response.json();
  } catch {
    return {};
  }
}

function getErrorMessage(payload) {
  if (payload == null) return "Unknown request error";
  if (typeof payload === "string") return payload;
  if (typeof payload.detail === "string") return payload.detail;
  try {
    return JSON.stringify(payload);
  } catch {
    return "Unknown request error";
  }
}

export function createSimulationFormApi({ fetchImpl, apiBaseUrl }) {
  if (typeof fetchImpl !== "function") {
    throw new Error("createSimulationFormApi requires fetchImpl");
  }

  async function request(path, payload) {
    const response = await fetchImpl(`${apiBaseUrl}${path}`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });

    if (!response.ok) {
      const errBody = await readErrorBody(response);
      throw new Error(getErrorMessage(errBody));
    }
    return response.json();
  }

  return {
    simulateRequest(payload) {
      return request("/simulate", payload);
    },
    ephemerisRequest(payload) {
      return request("/ephemeris", payload);
    },
    cr3bpInitialConditionRequest(payload) {
      return request("/cr3bp/initial-conditions", payload);
    },
  };
}
