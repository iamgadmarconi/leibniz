/**
 * ScenarioController — owns dynamics, epoch, central body, body list, perturbations.
 * Maps to ScenarioSpec on the server.
 *
 * This controller delegates to the existing modes.js, nbody-ui.js, and cr3bp.js
 * strategy functions via the parent ctx object. It formalizes the domain boundary
 * without rewriting existing logic.
 */

import { createPerturbationsController } from "./scenario/perturbations.js";

export function createScenarioController({ root, ctx, bodyColors = {} }) {
  const perturbations = createPerturbationsController({ root, bodyColors });

  /**
   * Build the ScenarioSpec payload from current form state.
   * Delegates dynamics construction to the parent ctx (which uses modes.js etc.).
   */
  function toPayload(dynamics, centralBody, isNbodyNoObject, isCr3bp) {
    const epoch = root.getElementById("epochInput")?.value || "";
    const perturbPayload = isCr3bp ? null : perturbations.toPayload();

    return {
      dynamics,
      epoch,
      central_body: isNbodyNoObject ? "sun" : centralBody,
      ...(perturbPayload ? { perturbations: perturbPayload } : {}),
    };
  }

  return {
    toPayload,
    perturbations,
  };
}
