import { getBodyMu } from "./body-systems.js";
import { parseOptionalJson } from "./parsers.js";

// ── Payload validation ──────────────────────────────────────────────────

class PayloadValidationError extends Error {
  constructor(field, message) {
    super(message);
    this.name = "PayloadValidationError";
    this.field = field;
  }
}

function validatePayload(payload) {
  const errors = [];

  for (let i = 0; i < payload.spacecraft.length; i++) {
    const sc = payload.spacecraft[i];
    if (sc?.state != null) {
      const state = sc.state;
      if (!Array.isArray(state) || state.length < 6) {
        errors.push(new PayloadValidationError(`spacecraft[${i}].state`, "Initial state must have at least 6 elements."));
      } else if (state.some((v) => !Number.isFinite(v))) {
        errors.push(new PayloadValidationError(`spacecraft[${i}].state`, "Initial state contains non-finite values."));
      }
    }
  }

  const dynamics = payload.scenario?.dynamics;
  if (!dynamics || !dynamics.type) {
    errors.push(new PayloadValidationError("scenario.dynamics", "Dynamics model is required."));
  }

  if (dynamics?.type === "two_body" && dynamics?.mu != null) {
    const mu = dynamics.mu;
    if (!Number.isFinite(mu) || mu <= 0) {
      errors.push(new PayloadValidationError("scenario.dynamics.mu", `Gravitational parameter mu must be positive (got ${mu}).`));
    }
  }

  if (Array.isArray(payload.time_span) && payload.time_span.length === 2) {
    const [t0, tf] = payload.time_span;
    if (!Number.isFinite(t0) || !Number.isFinite(tf)) {
      errors.push(new PayloadValidationError("time_span", "Time span values must be finite numbers."));
    }
    if (tf <= t0) {
      errors.push(new PayloadValidationError("time_span", `Final time (${tf}) must be greater than initial time (${t0}).`));
    }
  }

  if (payload.num_points != null && (!Number.isFinite(payload.num_points) || payload.num_points < 2)) {
    errors.push(new PayloadValidationError("num_points", "Number of output points must be at least 2."));
  }

  if (errors.length > 0) {
    const combined = errors.map((e) => e.message).join(" ");
    const err = new PayloadValidationError("payload", combined);
    err.errors = errors;
    throw err;
  }
}

// ── Dynamics resolution (scenario-specific, needs ctx strategy functions) ──

function resolveDynamics(ctx) {
  const { elements, state } = ctx;
  const dynType = elements.required.dynType.value;
  const centralBody = elements.required.centralBody.value;
  const selectedBodies = ctx.getSelectedBodies();

  let dynamics;
  let selectedModel = null;

  if (dynType === "builtin") {
    const modelId = elements.required.modelSelect.value;
    selectedModel = state.models.find((model) => model.id === modelId);
    if (!selectedModel) throw new Error(`Unknown built-in model "${modelId}"`);

    if (selectedModel.id === "nbody") {
      if (centralBody && !selectedBodies.includes(centralBody) && !ctx.isCr3bpMode()) {
        selectedBodies.push(centralBody);
      }
      if (!selectedBodies.includes("sun")) selectedBodies.push("sun");
      dynamics = {
        type: "nbody",
        bodies: [...new Set(selectedBodies)],
        epoch: elements.required.epochInput.value,
      };
    } else if (selectedModel.id === "cr3bp") {
      const mu = ctx.computeCr3bpMu(centralBody);
      ctx.updateCr3bpMuDisplay();
      dynamics = { type: "cr3bp", system: centralBody, mu };
    } else {
      const params = {};
      for (const name of selectedModel.params || []) {
        if (name === "mu" && selectedModel.id === "two_body") {
          const mu = getBodyMu(centralBody, state.bodyCatalog, ctx.bodyMuFallback);
          params.mu = Number.isFinite(mu) ? mu : getBodyMu("earth", state.bodyCatalog, ctx.bodyMuFallback);
          continue;
        }
        const valueEl = ctx.root.getElementById(`param_${name}`);
        params[name] = parseFloat(valueEl ? valueEl.value : "0");
      }
      dynamics = { type: selectedModel.id, ...params };
    }
  } else if (dynType === "custom") {
    const equations = elements.required.eqInput.value.split("\n").map((l) => l.trim()).filter(Boolean);
    dynamics = { type: "custom", equations, constants: parseOptionalJson(elements.required.constInput.value) };
  } else {
    throw new Error(`Unknown dynamics source "${dynType}"`);
  }

  return { dynamics, selectedModel, selectedBodies };
}

// ── Composed payload builder (delegates to controllers) ─────────────────

export function buildSimulationPayload(ctx) {
  const { controllers } = ctx;
  const { dynamics, selectedModel, selectedBodies } = resolveDynamics(ctx);
  const isNbodyNoObject = ctx.isNbodyMode?.() && !ctx.hasObjectAdded?.();
  const isCr3bp = ctx.isCr3bpMode();

  // Scenario: dynamics + epoch + central body + perturbations (via controller)
  const centralBody = ctx.elements.required.centralBody.value;
  const perturbPayload = isCr3bp ? null : controllers.scenario.perturbations.toPayload();
  const scenario = {
    dynamics,
    epoch: ctx.elements.required.epochInput.value,
    central_body: isNbodyNoObject ? "sun" : centralBody,
    ...(perturbPayload ? { perturbations: perturbPayload } : {}),
  };

  // Spacecraft, propagator, planner, scene — all via controllers
  const spacecraft = controllers.spacecraft.toPayloadAll(isCr3bp, !isNbodyNoObject);
  const propagator = controllers.propagator.toPayload();
  const planner = controllers.planner.toPayloadBySpacecraft();
  const { render, scene } = controllers.scene.toPayload(ctx.isNbodyMode?.());

  const payload = {
    scenario,
    spacecraft,
    propagator,
    ...(planner ? { planner } : {}),
    time_span: controllers.propagator.getTimeSpan(),
    num_points: controllers.propagator.getNumPoints(),
    render,
    scene,
  };

  // For two-body sun orbits, include render_bodies hint
  if (
    selectedModel?.id === "two_body"
    && String(scenario.central_body || "").trim().toLowerCase() === "sun"
  ) {
    const renderBodies = [...new Set([...selectedBodies, scenario.central_body, "sun"].filter(Boolean))];
    if (renderBodies.length > 0) payload.render.bodies = renderBodies;
  }

  validatePayload(payload);

  return {
    payload,
    context: {
      dynType: ctx.elements.required.dynType.value,
      stateType: ctx.elements.required.stateType.value,
      centralBody,
      selectedModel,
      cr3bpMode: isCr3bp,
    },
  };
}
