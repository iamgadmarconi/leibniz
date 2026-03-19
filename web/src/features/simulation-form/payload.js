import { getBodyMu } from "./body-systems.js";
import {
  parseCsvNumbers,
  parseOptionalCsvNumbers,
  parseOptionalJson,
} from "./parsers.js";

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

  if (payload.initial_state != null) {
    if (!Array.isArray(payload.initial_state) || payload.initial_state.length < 6) {
      errors.push(new PayloadValidationError("initial_state", "Initial state must have at least 6 elements."));
    } else if (payload.initial_state.some((v) => !Number.isFinite(v))) {
      errors.push(new PayloadValidationError("initial_state", "Initial state contains non-finite values."));
    }
  }

  if (!payload.dynamics || !payload.dynamics.type) {
    errors.push(new PayloadValidationError("dynamics", "Dynamics model is required."));
  }

  if (payload.dynamics?.type === "builtin" && payload.dynamics?.params?.mu != null) {
    const mu = payload.dynamics.params.mu;
    if (!Number.isFinite(mu) || mu <= 0) {
      errors.push(new PayloadValidationError("dynamics.params.mu", `Gravitational parameter mu must be positive (got ${mu}).`));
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

// ── Payload builder ─────────────────────────────────────────────────────

export function buildSimulationPayload(ctx) {
  const { elements, state } = ctx;
  const dynType = elements.required.dynType.value;
  const stateType = elements.required.stateType.value;
  const centralBody = elements.required.centralBody.value;
  const selectedBodies = ctx.getSelectedBodies();
  const isNbodyNoObject = ctx.isNbodyMode?.() && !ctx.hasObjectAdded?.();
  let dynamics;
  let selectedModel = null;
  const asteroidOptionsEnabled = ctx.isNbodyMode?.();
  const renderAsteroids = asteroidOptionsEnabled && !!elements.optional.renderAsteroids?.checked;
  const renderComets = asteroidOptionsEnabled && !!elements.optional.renderComets?.checked;
  const includeAsteroidPhysics =
    asteroidOptionsEnabled && !!elements.optional.includeAsteroidPhysics?.checked;
  const includeCometPhysics =
    asteroidOptionsEnabled && !!elements.optional.includeCometPhysics?.checked;

  if (dynType === "builtin") {
    const modelId = elements.required.modelSelect.value;
    selectedModel = state.models.find((model) => model.id === modelId);
    if (!selectedModel) {
      throw new Error(`Unknown built-in model "${modelId}"`);
    }

    if (selectedModel.id === "nbody") {
      if (centralBody && !selectedBodies.includes(centralBody) && !ctx.isCr3bpMode()) {
        selectedBodies.push(centralBody);
      }
      if (!selectedBodies.includes("sun")) {
        selectedBodies.push("sun");
      }
      dynamics = {
        type: "nbody",
        bodies: [...new Set(selectedBodies)],
        epoch: elements.required.epochInput.value,
      };
    } else if (selectedModel.id === "cr3bp") {
      const mu = ctx.computeCr3bpMu(centralBody);
      ctx.updateCr3bpMuDisplay();
      dynamics = {
        type: "builtin",
        model_id: modelId,
        params: { mu },
        system: centralBody,
      };
    } else {
      const params = {};
      for (const name of selectedModel.params || []) {
        if (name === "mu" && selectedModel.id === "two_body") {
          const mu = getBodyMu(centralBody, state.bodyCatalog, ctx.bodyMuFallback);
          params.mu = Number.isFinite(mu)
            ? mu
            : getBodyMu("earth", state.bodyCatalog, ctx.bodyMuFallback);
          continue;
        }
        const valueEl = ctx.root.getElementById(`param_${name}`);
        params[name] = parseFloat(valueEl ? valueEl.value : "0");
      }
      dynamics = { type: "builtin", model_id: modelId, params };
    }
  } else if (dynType === "custom") {
    const equations = elements.required.eqInput.value
      .split("\n")
      .map((line) => line.trim())
      .filter(Boolean);
    dynamics = {
      type: "custom",
      equations,
      constants: parseOptionalJson(elements.required.constInput.value),
    };
  } else {
    throw new Error(`Unknown dynamics source "${dynType}"`);
  }

  let initialState = null;
  if (!isNbodyNoObject) {
    if (ctx.isCr3bpMode() || stateType === "cartesian") {
      initialState = parseCsvNumbers(elements.required.y0Input.value);
    } else {
      initialState = [
        parseFloat(elements.required.coe_a.value),
        parseFloat(elements.required.coe_e.value),
        parseFloat(elements.required.coe_i.value),
        parseFloat(elements.required.coe_raan.value),
        parseFloat(elements.required.coe_aop.value),
        parseFloat(elements.required.coe_ta.value),
      ];
    }
  }

  const payload = {
    dynamics,
    ...(initialState != null ? { initial_state: initialState } : {}),
    time_span: [parseFloat(elements.required.t0.value), parseFloat(elements.required.tf.value)],
    num_points: parseInt(elements.required.npts.value, 10),
    integrator: {
      method: elements.required.method.value,
      rtol: parseFloat(elements.required.rtol.value),
      atol: parseFloat(elements.required.atol.value),
    },
    central_body: isNbodyNoObject ? "sun" : centralBody,
    state_type: stateType,
    epoch: elements.required.epochInput.value,
    render_asteroids: renderAsteroids,
    render_comets: renderComets,
    include_asteroid_physics: includeAsteroidPhysics,
    include_comet_physics: includeCometPhysics,
  };

  if (
    dynType === "builtin"
    && selectedModel
    && selectedModel.id === "two_body"
    && String(centralBody || "").trim().toLowerCase() === "sun"
  ) {
    const renderBodies = [...new Set([...selectedBodies, centralBody, "sun"].filter(Boolean))];
    if (renderBodies.length > 0) {
      payload.render_bodies = renderBodies;
    }
  }

  if (elements.optional.accelDiagnosticsEnabled?.checked) {
    payload.acceleration_diagnostics = {
      enabled: true,
      max_points: Math.max(
        1,
        parseInt(elements.optional.accelDiagnosticsMaxPoints?.value ?? "4000", 10) || 4000,
      ),
    };
  }

  if (!ctx.isCr3bpMode()) {
    const perturbations = {};
    const optional = elements.optional;

    if (optional.gravityEnabled && optional.gravityEnabled.checked) {
      const gravityOrderRaw = optional.gravityOrder ? optional.gravityOrder.value.trim() : "";
      perturbations.gravity = {
        enabled: true,
        model: optional.gravityModel ? optional.gravityModel.value : "zonal",
        degree: parseInt(optional.gravityDegree.value, 10) || 2,
        ...(gravityOrderRaw ? { order: parseInt(gravityOrderRaw, 10) || undefined } : {}),
        ...(optional.gravityCoeffFile && optional.gravityCoeffFile.value.trim()
          ? { coeff_file: optional.gravityCoeffFile.value.trim() }
          : {}),
      };
    }

    if (optional.dragEnabled && optional.dragEnabled.checked) {
      const atmosphere = optional.dragAtmosphere ? optional.dragAtmosphere.value : "exponential";
      const apHistory = optional.dragApHistory ? parseOptionalCsvNumbers(optional.dragApHistory.value) : null;
      const weatherSampleTimes = optional.dragWeatherTimes
        ? parseOptionalCsvNumbers(optional.dragWeatherTimes.value)
        : null;
      const f107Series = optional.dragF107Series ? parseOptionalCsvNumbers(optional.dragF107Series.value) : null;
      const f107aSeries = optional.dragF107aSeries ? parseOptionalCsvNumbers(optional.dragF107aSeries.value) : null;
      const apSeriesFlat = optional.dragApSeriesFlat ? parseOptionalCsvNumbers(optional.dragApSeriesFlat.value) : null;

      perturbations.drag = {
        enabled: true,
        atmosphere,
        cd: parseFloat(optional.dragCd.value) || 2.2,
        area_m2: parseFloat(optional.dragArea.value) || 10,
        mass_kg: parseFloat(optional.dragMass.value) || 1000,
        ...(atmosphere === "nrlmsis21"
          ? {
              f107: parseFloat(optional.dragF107?.value ?? "150") || 150,
              f107a: parseFloat(optional.dragF107a?.value ?? "150") || 150,
              ap: parseFloat(optional.dragAp?.value ?? "4") || 4,
              ...(optional.dragAllowFallback ? { allow_fallback: !!optional.dragAllowFallback.checked } : {}),
              ...(apHistory ? { ap_history: apHistory } : {}),
              ...(weatherSampleTimes ? { weather_sample_times: weatherSampleTimes } : {}),
              ...(f107Series ? { f107_series: f107Series } : {}),
              ...(f107aSeries ? { f107a_series: f107aSeries } : {}),
              ...(apSeriesFlat ? { ap_series_flat: apSeriesFlat } : {}),
            }
          : {}),
      };
    }

    if (optional.srpEnabled && optional.srpEnabled.checked) {
      perturbations.srp = {
        enabled: true,
        cr: parseFloat(optional.srpCr.value) || 1.2,
        area_m2: parseFloat(optional.srpArea.value) || 10,
        mass_kg: parseFloat(optional.srpMass.value) || 1000,
        eclipse_model: optional.srpEclipseModel?.value || "conical",
      };
    }

  if (Object.keys(perturbations).length > 0) {
    payload.perturbations = perturbations;
  }
  }

  const maneuverList = ctx.getManeuvers?.() ?? [];
  if (maneuverList.length > 0) {
    const frameToRef = { lvlh: "LVLH", rsw: "LVLH", vnb: "VNB", inertial: "J2000" };
    payload.maneuvers = maneuverList.map((m) => {
      const dv = Array.isArray(m.delta_v) ? m.delta_v : [0, 0, 0];
      const frameRaw = (m.frame || "inertial").toLowerCase();
      const burn = {
        delta_v: {
          dvx: Number(dv[0]) || 0,
          dvy: Number(dv[1]) || 0,
          dvz: Number(dv[2]) || 0,
          frame: frameToRef[frameRaw] || "J2000",
        },
      };
      if (m.trigger_type === "event") {
        burn.trigger = {
          condition: m.event_condition || "periapsis",
          occurrence: m.event_occurrence || 1,
          offset: m.event_offset || 0,
        };
        if (m.event_threshold != null) burn.trigger.threshold = m.event_threshold;
        if (m.event_direction && m.event_direction !== "either") burn.trigger.direction = m.event_direction;
        if (m.event_body) burn.trigger.body = m.event_body;
        if (m.event_soi_radius != null) burn.trigger.soi_radius_km = m.event_soi_radius;
      } else {
        burn.epoch_with_frame = { epoch: Number(m.epoch) || 0 };
      }
      return burn;
    });
  }

  validatePayload(payload);

  return {
    payload,
    context: {
      dynType,
      stateType,
      centralBody,
      selectedModel,
      cr3bpMode: ctx.isCr3bpMode(),
    },
  };
}
