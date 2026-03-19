import { setMiniStatus } from "./artifact-ui-state.js";

function artifactOverlayKey(type, id) {
  return `${type}:${id}`;
}

/**
 * Build the callback handlers passed to createArtifactLibraryController.
 * Takes ctx (WorkflowContext) plus deferred action/IC references.
 */
export function buildArtifactLibraryCallbacks(ctx) {
  const { getActions, getRunIcGeneration, getOpenWorkflowArtifactPanel } = ctx;
  function syncLibrationArtifactContext(systemId) {
    const normalized = String(systemId || "").trim();
    if (!normalized) return;
    if (ctx.els.centralBodyEl.querySelector(`option[value="${normalized}"]`) && ctx.els.centralBodyEl.value !== normalized) {
      ctx.els.centralBodyEl.value = normalized;
      ctx.els.centralBodyEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    const simulationController = ctx.getSimulationController();
    const systemSpec = simulationController?.getCr3bpSystemSpec?.(normalized);
    const primary = typeof systemSpec?.primary === "string" ? systemSpec.primary : "";
    if (primary && ctx.els.frameBodyEl.querySelector(`option[value="${primary}"]`)) {
      ctx.els.frameBodyEl.value = primary;
      ctx.state.currentReferenceBody = primary;
    }
  }

  function refreshOverlayFlagsFromLibrary() {
    ctx.overlays.refreshFlagsFromLibrary();
    ctx.librationController.setVisible(ctx.artifacts.isAnyVisible("libration_points"));
  }

  function syncOrbitSeedToWorkflow(seedRequest) {
    if (!seedRequest || typeof seedRequest !== "object") return;
    if (ctx.els.workflowOrbitFamilyEl && typeof seedRequest.family === "string") {
      ctx.els.workflowOrbitFamilyEl.value = String(seedRequest.family).toLowerCase();
    }
    if (ctx.els.workflowOrbitLibrationPointEl && seedRequest.libration_point != null) {
      ctx.els.workflowOrbitLibrationPointEl.value = String(seedRequest.libration_point);
    }
    if (ctx.els.workflowOrbitZenithEl && typeof seedRequest.zenith === "string") {
      ctx.els.workflowOrbitZenithEl.value = String(seedRequest.zenith).toLowerCase();
    }
    if (ctx.els.workflowOrbitAmplitudeXEl && Number.isFinite(Number(seedRequest.amplitude_x))) {
      ctx.els.workflowOrbitAmplitudeXEl.value = String(Number(seedRequest.amplitude_x));
    }
    if (ctx.els.workflowOrbitAmplitudeYEl && Number.isFinite(Number(seedRequest.amplitude_y))) {
      ctx.els.workflowOrbitAmplitudeYEl.value = String(Number(seedRequest.amplitude_y));
    }
    if (ctx.els.workflowOrbitAmplitudeZEl && Number.isFinite(Number(seedRequest.amplitude_z))) {
      ctx.els.workflowOrbitAmplitudeZEl.value = String(Number(seedRequest.amplitude_z));
    }
    if (ctx.els.workflowOrbitTargetJacobiEl && Number.isFinite(Number(seedRequest.target_jacobi))) {
      ctx.els.workflowOrbitTargetJacobiEl.value = String(Number(seedRequest.target_jacobi));
    }
    if (ctx.els.workflowOrbitPhiEl && Number.isFinite(Number(seedRequest.phi))) {
      ctx.els.workflowOrbitPhiEl.value = String(Number(seedRequest.phi));
    }
    if (ctx.els.workflowOrbitPsiEl && Number.isFinite(Number(seedRequest.psi))) {
      ctx.els.workflowOrbitPsiEl.value = String(Number(seedRequest.psi));
    }
    ctx.els.workflowOrbitFamilyEl?.dispatchEvent(new Event("change", { bubbles: true }));
  }

  const callbacks = {
    onShowArtifact: async ({ item, payload }) => {
      const frameController = ctx.getFrameController();

      if (item.type === "orbit_family") {
        ctx.scene.setCr3bpOrbitFamily(payload.trajectories || [], artifactOverlayKey("family", item.id));
        return null;
      }
      if (item.type === "orbit") {
        ctx.scene.setCr3bpOrbit(payload.states || [], artifactOverlayKey("orbit", item.id));
        return null;
      }
      if (item.type === "manifold") {
        ctx.scene.setCr3bpManifold(payload.trajectories || [], artifactOverlayKey("manifold", item.id));
        return null;
      }
      if (item.type === "transfer_arc") {
        if (payload?.body_ephemeris && Array.isArray(payload?.times)) {
          await ctx.scene.previewBodyEphemeris(payload.body_ephemeris, payload.times, payload.departure_epoch || "");
        }
        ctx.scene.setTransferArc(payload?.states || [], artifactOverlayKey("transfer", item.id));
        return null;
      }
      if (item.type === "mgadsm_trajectory") {
        if (payload?.body_ephemeris && Array.isArray(payload?.times)) {
          await ctx.scene.previewBodyEphemeris(payload.body_ephemeris, payload.times, payload.launch_epoch_utc || "");
        }
        ctx.scene.setMgadsmTrajectoryArc(payload, artifactOverlayKey("transfer", item.id));
        return { exclusiveType: "mgadsm_trajectory" };
      }
      if (item.type === "mgadsm_solution") {
        const actions = getActions();
        await actions.restoreMgadsmSolutionArtifact?.(payload);
        return null;
      }
      if (item.type === "libration_points") {
        const systemId = String(item.params?.system || item.label || "").trim();
        syncLibrationArtifactContext(systemId);
        if (ctx.els.modelSelectEl.value !== "cr3bp") {
          ctx.librationController.setStatus("Libration points are available only for CR3BP.", true);
          ctx.updateArtifactStates();
          return null;
        }
        if (ctx.state.currentFrameType !== "cr3bp_rotating") {
          ctx.els.frameSelectEl.value = "cr3bp_rotating";
          if (frameController) {
            await frameController.handleFrameSelectChange();
          }
        }
        const points = Array.isArray(payload.points) ? payload.points : [];
        if (points.length === 0) {
          await ctx.artifacts.refreshArtifactById(item.id);
          return null;
        }
        ctx.scene.setLibrationPoints(points);
        ctx.librationController.setVisible(true);
        ctx.librationController.setStatus(`Displayed ${systemId || item.label} L1-L5 overlay.`);
        return { exclusiveType: "libration_points" };
      }
      if (item.type === "poincare_map") {
        ctx.overlays.setPoincareData(payload);
        ctx.overlays.showPoincareMapPanel();
        ctx.overlays.setVisiblePoincareArtifactId(item.id);
        return { exclusiveType: "poincare_map" };
      }
      if (item.type === "heteroclinic_map") {
        ctx.overlays.setHeteroclinicData(payload);
        ctx.overlays.showHeteroclinicMapPanel();
        return { exclusiveType: "heteroclinic_map" };
      }
      if (item.type === "center_manifold") {
        const cm = payload?.center_manifold || payload;
        ctx.overlays.setCenterData(payload);
        ctx.plot.renderWorkflowPanel({
          title: `Center manifold coefficients (L${cm.libration_point})`,
          xLabel: "x",
          yLabel: "y",
          points: [],
          coefficients: cm?.coefficients || [],
        });
        ctx.plot.activateWorkflowTab();
        return null;
      }
      if (item.type === "initial_condition" && Array.isArray(payload.seed_state)) {
        ctx.form.setInitialState(payload.seed_state.map((v) => Number(v).toPrecision(16)).join(", "));
        ctx.state.icGenerated = true;
        ctx.setIcStatus("Artifact seed state loaded into initial conditions.");
      }
      return null;
    },

    onHideArtifact: ({ item }) => {
      if (item.type === "orbit_family") {
        ctx.scene.clearCr3bpOrbitFamilyOverlay(artifactOverlayKey("family", item.id));
      } else if (item.type === "orbit") {
        ctx.scene.clearCr3bpOrbitOverlay(artifactOverlayKey("orbit", item.id));
      } else if (item.type === "manifold") {
        ctx.scene.clearCr3bpManifoldOverlay(artifactOverlayKey("manifold", item.id));
      } else if (item.type === "transfer_arc") {
        ctx.scene.clearTransferArcOverlay(artifactOverlayKey("transfer", item.id));
      } else if (item.type === "mgadsm_trajectory") {
        ctx.scene.clearTransferArcOverlay(artifactOverlayKey("transfer", item.id));
      } else if (item.type === "libration_points") {
        ctx.librationController.clearOverlay();
      } else if (item.type === "poincare_map") {
        if (ctx.overlays.getVisiblePoincareArtifactId() === item.id) {
          ctx.overlays.hidePoincareMapPanel();
          ctx.overlays.setVisiblePoincareArtifactId(null);
        }
      } else if (item.type === "heteroclinic_map") {
        ctx.overlays.hideHeteroclinicMapPanel();
      } else if (item.type === "center_manifold") {
        ctx.plot.renderWorkflowPanel({
          title: "Workflow plot",
          xLabel: "x",
          yLabel: "y",
          points: [],
        });
      }
    },

    onRefreshArtifact: async ({ item }) => {
      const actions = getActions();
      if (item.type === "orbit_family") {
        await actions.generateOrbitFamilyArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "orbit") {
        await actions.computeOrbitArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "transfer_arc") {
        await actions.computeLambertTransferArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "mgadsm_solution") {
        await actions.restoreMgadsmSolutionArtifact?.(ctx.artifacts.getPayloadById(item.id));
      } else if (item.type === "mgadsm_trajectory") {
        const payload = ctx.artifacts.getPayloadById(item.id);
        await actions.propagateAndRenderMgadsmSolution?.({
          requestOverride: item.params,
          artifactId: item.id,
          solutionOverride: payload?.solution,
          sequenceOverride: item.params?.sequence,
        });
      } else if (item.type === "manifold") {
        await actions.computeManifoldArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "center_manifold") {
        await actions.computeCenterManifoldArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "poincare_map") {
        await actions.computePoincareMapArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "heteroclinic_map") {
        await actions.computeHeteroclinicWorkflow({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "libration_points") {
        await ctx.librationController.showOverlay({ systemOverride: item.params.system, artifactId: item.id });
      } else if (item.type === "initial_condition") {
        await getRunIcGeneration()({ requestOverride: item.params, artifactId: item.id });
      }
    },

    onLibraryChanged: () => {
      refreshOverlayFlagsFromLibrary();
      ctx.updateArtifactStates();
    },
  };

  function getArtifactActionSpecs(item, payload) {
    if (item?.type === "mgadsm_solution") {
      return [
        {
          action: "seed-mgadsm-solution",
          label: "Seed Simulation",
          disabled: !(payload?.solution && Array.isArray(payload?.sequence)),
        },
        {
          action: "run-mgadsm-solution",
          label: "Render Trajectory",
          disabled: !(payload?.solution && Array.isArray(payload?.sequence)),
        },
      ];
    }
    if (item?.type !== "orbit") return [];
    const hasSeedRequest =
      (item?.params?.seed_request && typeof item.params.seed_request === "object")
      || (payload?.seed_request && typeof payload.seed_request === "object");
    return [
      {
        action: "create-manifold",
        label: "Configure manifold",
        disabled: !hasSeedRequest,
      },
    ];
  }

  async function onArtifactAction({ action, item, payload }) {
    const actions = getActions();
    if (action === "seed-mgadsm-solution" && item?.type === "mgadsm_solution") {
      await actions.restoreMgadsmSolutionArtifact?.(payload);
      await actions.seedMgadsmSolutionToSimulation?.({
        solutionOverride: payload?.solution,
        sequenceOverride: payload?.sequence,
      });
      return;
    }
    if (action === "run-mgadsm-solution" && item?.type === "mgadsm_solution") {
      await actions.restoreMgadsmSolutionArtifact?.(payload);
      await actions.propagateAndRenderMgadsmSolution?.({
        solutionOverride: payload?.solution,
        sequenceOverride: payload?.sequence,
      });
      return;
    }
    if (action !== "create-manifold" || item?.type !== "orbit") return;
    const seedRequest = item?.params?.seed_request && typeof item.params.seed_request === "object"
      ? item.params.seed_request
      : payload?.seed_request;
    if (!seedRequest || typeof seedRequest !== "object") {
      throw new Error("Orbit artifact is missing its seed request.");
    }
    syncLibrationArtifactContext(seedRequest.system);
    syncOrbitSeedToWorkflow(seedRequest);
    ctx.overlays.setOrbitData({
      ...(payload && typeof payload === "object" ? payload : {}),
      seed_request: seedRequest,
    });
    setMiniStatus(ctx.els.workflowArtifactOrbitStatusEl, `Loaded orbit artifact ${item.label} into workflow.`);
    setMiniStatus(ctx.els.workflowArtifactManifoldStatusEl, "Adjust manifold options, then click Compute.");
    ctx.updateArtifactStates();
    getOpenWorkflowArtifactPanel?.()?.({ menuGroup: "orbit", tabId: "manifold" });
  }

  return { callbacks, refreshOverlayFlagsFromLibrary, getArtifactActionSpecs, onArtifactAction };
}
