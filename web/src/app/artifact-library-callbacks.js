import { getRequiredElement } from "./dom.js";
import { setMiniStatus } from "./artifact-ui-state.js";

function artifactOverlayKey(type, id) {
  return `${type}:${id}`;
}

/**
 * Build the callback handlers passed to createArtifactLibraryController.
 *
 * Deferred references (getSimulationController, getFrameController,
 * getArtifactLibraryController, getActions, getRunIcGeneration) are
 * resolved lazily because the controllers they return are created after
 * the artifact library controller.
 */
export function buildArtifactLibraryCallbacks(config) {
  const {
    els,
    state,
    overlays,
    librationController,
    plotController,
    setIcStatus,
    updateArtifactStates,
    getSimulationController,
    getFrameController,
    getArtifactLibraryController,
    getActions,
    getRunIcGeneration,
    openWorkflowArtifactPanel,
    scene,
  } = config;

  const {
    setCr3bpOrbitFamily, setCr3bpOrbit, setCr3bpManifold,
    clearCr3bpOrbitFamilyOverlay, clearCr3bpOrbitOverlay, clearCr3bpManifoldOverlay,
    setLibrationPoints, setTransferArc, setMgadsmTrajectoryArc, clearTransferArcOverlay, previewBodyEphemeris,
  } = scene;

  function syncLibrationArtifactContext(systemId) {
    const normalized = String(systemId || "").trim();
    if (!normalized) return;
    if (els.centralBodyEl.querySelector(`option[value="${normalized}"]`) && els.centralBodyEl.value !== normalized) {
      els.centralBodyEl.value = normalized;
      els.centralBodyEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    const simulationController = getSimulationController();
    const systemSpec = simulationController?.getCr3bpSystemSpec?.(normalized);
    const primary = typeof systemSpec?.primary === "string" ? systemSpec.primary : "";
    if (primary && els.frameBodyEl.querySelector(`option[value="${primary}"]`)) {
      els.frameBodyEl.value = primary;
      state.currentReferenceBody = primary;
    }
  }

  function refreshOverlayFlagsFromLibrary() {
    const artLib = getArtifactLibraryController();
    overlays.refreshFlagsFromLibrary();
    librationController.setVisible(artLib.isAnyVisible("libration_points"));
  }

  function syncOrbitSeedToWorkflow(seedRequest) {
    if (!seedRequest || typeof seedRequest !== "object") return;
    if (els.workflowOrbitFamilyEl && typeof seedRequest.family === "string") {
      els.workflowOrbitFamilyEl.value = String(seedRequest.family).toLowerCase();
    }
    if (els.workflowOrbitLibrationPointEl && seedRequest.libration_point != null) {
      els.workflowOrbitLibrationPointEl.value = String(seedRequest.libration_point);
    }
    if (els.workflowOrbitZenithEl && typeof seedRequest.zenith === "string") {
      els.workflowOrbitZenithEl.value = String(seedRequest.zenith).toLowerCase();
    }
    if (els.workflowOrbitAmplitudeXEl && Number.isFinite(Number(seedRequest.amplitude_x))) {
      els.workflowOrbitAmplitudeXEl.value = String(Number(seedRequest.amplitude_x));
    }
    if (els.workflowOrbitAmplitudeYEl && Number.isFinite(Number(seedRequest.amplitude_y))) {
      els.workflowOrbitAmplitudeYEl.value = String(Number(seedRequest.amplitude_y));
    }
    if (els.workflowOrbitAmplitudeZEl && Number.isFinite(Number(seedRequest.amplitude_z))) {
      els.workflowOrbitAmplitudeZEl.value = String(Number(seedRequest.amplitude_z));
    }
    if (els.workflowOrbitTargetJacobiEl && Number.isFinite(Number(seedRequest.target_jacobi))) {
      els.workflowOrbitTargetJacobiEl.value = String(Number(seedRequest.target_jacobi));
    }
    if (els.workflowOrbitPhiEl && Number.isFinite(Number(seedRequest.phi))) {
      els.workflowOrbitPhiEl.value = String(Number(seedRequest.phi));
    }
    if (els.workflowOrbitPsiEl && Number.isFinite(Number(seedRequest.psi))) {
      els.workflowOrbitPsiEl.value = String(Number(seedRequest.psi));
    }
    els.workflowOrbitFamilyEl?.dispatchEvent(new Event("change", { bubbles: true }));
  }

  const callbacks = {
    onShowArtifact: async ({ item, payload }) => {
      const frameController = getFrameController();
      const artLib = getArtifactLibraryController();

      if (item.type === "orbit_family") {
        setCr3bpOrbitFamily(payload.trajectories || [], artifactOverlayKey("family", item.id));
        return null;
      }
      if (item.type === "orbit") {
        setCr3bpOrbit(payload.states || [], artifactOverlayKey("orbit", item.id));
        return null;
      }
      if (item.type === "manifold") {
        setCr3bpManifold(payload.trajectories || [], artifactOverlayKey("manifold", item.id));
        return null;
      }
      if (item.type === "transfer_arc") {
        if (payload?.body_ephemeris && Array.isArray(payload?.times)) {
          await previewBodyEphemeris(payload.body_ephemeris, payload.times, payload.departure_epoch || "");
        }
        setTransferArc(payload?.states || [], artifactOverlayKey("transfer", item.id));
        return null;
      }
      if (item.type === "mgadsm_trajectory") {
        if (payload?.body_ephemeris && Array.isArray(payload?.times)) {
          await previewBodyEphemeris(payload.body_ephemeris, payload.times, payload.launch_epoch_utc || "");
        }
        setMgadsmTrajectoryArc(payload, artifactOverlayKey("transfer", item.id));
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
        if (els.modelSelectEl.value !== "cr3bp") {
          librationController.setStatus("Libration points are available only for CR3BP.", true);
          updateArtifactStates();
          return null;
        }
        if (state.currentFrameType !== "cr3bp_rotating") {
          els.frameSelectEl.value = "cr3bp_rotating";
          if (frameController) {
            await frameController.handleFrameSelectChange();
          }
        }
        const points = Array.isArray(payload.points) ? payload.points : [];
        if (points.length === 0) {
          await artLib.refreshArtifactById(item.id);
          return null;
        }
        setLibrationPoints(points);
        librationController.setVisible(true);
        librationController.setStatus(`Displayed ${systemId || item.label} L1-L5 overlay.`);
        return { exclusiveType: "libration_points" };
      }
      if (item.type === "poincare_map") {
        overlays.setPoincareData(payload);
        overlays.showPoincareMapPanel();
        overlays.setVisiblePoincareArtifactId(item.id);
        return { exclusiveType: "poincare_map" };
      }
      if (item.type === "heteroclinic_map") {
        overlays.setHeteroclinicData(payload);
        overlays.showHeteroclinicMapPanel();
        return { exclusiveType: "heteroclinic_map" };
      }
      if (item.type === "center_manifold") {
        overlays.setCenterData(payload);
        plotController.renderWorkflowPanel({
          title: `Center manifold coefficients (L${payload.libration_point})`,
          xLabel: "x",
          yLabel: "y",
          points: [],
          coefficients: payload?.coefficients || [],
        });
        plotController.activateWorkflowTab();
        return null;
      }
      if (item.type === "initial_condition" && Array.isArray(payload.seed_state)) {
        const y0 = getRequiredElement("y0Input");
        y0.value = payload.seed_state.map((v) => Number(v).toPrecision(16)).join(", ");
        state.icGenerated = true;
        setIcStatus("Artifact seed state loaded into initial conditions.");
      }
      return null;
    },

    onHideArtifact: ({ item }) => {
      if (item.type === "orbit_family") {
        clearCr3bpOrbitFamilyOverlay(artifactOverlayKey("family", item.id));
      } else if (item.type === "orbit") {
        clearCr3bpOrbitOverlay(artifactOverlayKey("orbit", item.id));
      } else if (item.type === "manifold") {
        clearCr3bpManifoldOverlay(artifactOverlayKey("manifold", item.id));
      } else if (item.type === "transfer_arc") {
        clearTransferArcOverlay(artifactOverlayKey("transfer", item.id));
      } else if (item.type === "mgadsm_trajectory") {
        clearTransferArcOverlay(artifactOverlayKey("transfer", item.id));
      } else if (item.type === "libration_points") {
        librationController.clearOverlay();
      } else if (item.type === "poincare_map") {
        if (overlays.getVisiblePoincareArtifactId() === item.id) {
          overlays.hidePoincareMapPanel();
          overlays.setVisiblePoincareArtifactId(null);
        }
      } else if (item.type === "heteroclinic_map") {
        overlays.hideHeteroclinicMapPanel();
      } else if (item.type === "center_manifold") {
        plotController.renderWorkflowPanel({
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
        await actions.restoreMgadsmSolutionArtifact?.(getArtifactLibraryController()?.getPayloadById(item.id));
      } else if (item.type === "mgadsm_trajectory") {
        const payload = getArtifactLibraryController()?.getPayloadById(item.id);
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
        await librationController.showOverlay({ systemOverride: item.params.system, artifactId: item.id });
      } else if (item.type === "initial_condition") {
        await getRunIcGeneration()({ requestOverride: item.params, artifactId: item.id });
      }
    },

    onLibraryChanged: () => {
      refreshOverlayFlagsFromLibrary();
      updateArtifactStates();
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
    overlays.setOrbitData({
      ...(payload && typeof payload === "object" ? payload : {}),
      seed_request: seedRequest,
    });
    setMiniStatus(els.workflowArtifactOrbitStatusEl, `Loaded orbit artifact ${item.label} into workflow.`);
    setMiniStatus(els.workflowArtifactManifoldStatusEl, "Adjust manifold options, then click Compute.");
    updateArtifactStates();
    openWorkflowArtifactPanel?.({ menuGroup: "orbit", tabId: "manifold" });
  }

  return { callbacks, refreshOverlayFlagsFromLibrary, getArtifactActionSpecs, onArtifactAction };
}
