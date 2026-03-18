import { createArtifactStore } from "./artifact-store.js";
import { swallow } from "./errors.js";

function typeLabel(type) {
  const map = {
    initial_condition: "Initial Condition",
    orbit: "Orbit",
    transfer_arc: "Transfer Arc",
    mgadsm_solution: "MGADSM Solution",
    mgadsm_trajectory: "MGADSM Trajectory",
    libration_points: "Libration Points",
    orbit_family: "Orbit Family",
    manifold: "Manifold",
    center_manifold: "Center Manifold",
    poincare_map: "Poincare Map",
    heteroclinic_map: "Heteroclinic Map",
  };
  return map[type] || type;
}

function typeSortOrder(type) {
  const map = {
    initial_condition: 1,
    orbit: 2,
    transfer_arc: 3,
    mgadsm_trajectory: 4,
    mgadsm_solution: 5,
    libration_points: 4,
    orbit_family: 5,
    manifold: 6,
    center_manifold: 7,
    poincare_map: 8,
    heteroclinic_map: 9,
  };
  return map[type] || 99;
}

function categoryMeta(type) {
  const map = {
    initial_condition: { id: "seeds", label: "Seeds", order: 1 },
    libration_points: { id: "geometry", label: "Geometry", order: 2 },
    orbit: { id: "trajectories", label: "Trajectories", order: 3 },
    transfer_arc: { id: "trajectories", label: "Trajectories", order: 3 },
    mgadsm_trajectory: { id: "trajectories", label: "Trajectories", order: 3 },
    orbit_family: { id: "families", label: "Families", order: 4 },
    manifold: { id: "manifolds", label: "Manifolds", order: 5 },
    center_manifold: { id: "analysis", label: "Analysis", order: 6 },
    mgadsm_solution: { id: "analysis", label: "Analysis", order: 6 },
    poincare_map: { id: "maps", label: "Maps", order: 7 },
    heteroclinic_map: { id: "maps", label: "Maps", order: 7 },
  };
  return map[type] || { id: "other", label: "Other", order: 99 };
}

export function createArtifactLibraryController(config) {
  const {
    storageKey,
    systemSpecs = [],
    sessionId,
    elements = {},
    appendWorkflowLog = () => {},
    preloadLibrationArtifact,
    onShowArtifact,
    onHideArtifact,
    onRefreshArtifact,
    getArtifactActionSpecs = () => [],
    onArtifactAction = null,
    onLibraryChanged = () => {},
  } = config || {};

  if (!storageKey) {
    throw new Error("createArtifactLibraryController requires storageKey");
  }
  if (typeof preloadLibrationArtifact !== "function") {
    throw new Error("createArtifactLibraryController requires preloadLibrationArtifact");
  }
  if (typeof onShowArtifact !== "function") {
    throw new Error("createArtifactLibraryController requires onShowArtifact");
  }
  if (typeof onHideArtifact !== "function") {
    throw new Error("createArtifactLibraryController requires onHideArtifact");
  }
  if (typeof onRefreshArtifact !== "function") {
    throw new Error("createArtifactLibraryController requires onRefreshArtifact");
  }

  const {
    artifactLibraryListEl = null,
    artifactShowAllBtn = null,
    artifactHideAllBtn = null,
    artifactClearAllBtn = null,
    workflowHeteroclinicSourceArtifactEl = null,
    workflowHeteroclinicTargetArtifactEl = null,
  } = elements;

  const artifactLibrary = [];
  const artifactPayloadById = new Map();
  const artifactCategoryOpenState = new Map();
  const artifactStore = createArtifactStore({ storageKey });
  let persistChain = Promise.resolve();

  function librationArtifactId(systemId) {
    return `libration:${String(systemId || "").toLowerCase()}`;
  }

  function getArtifacts() {
    return artifactLibrary;
  }

  function getArtifactById(id) {
    return artifactLibrary.find((entry) => entry.id === id) || null;
  }

  function getPayloadById(id) {
    return artifactPayloadById.get(id);
  }

  function queuePersist(task) {
    persistChain = persistChain
      .catch(swallow)
      .then(async () => {
        await task();
      });
    return persistChain;
  }

  function isAnyVisible(type) {
    return artifactLibrary.some((item) => item.type === type && item.visible);
  }

  function manifoldArtifactOptions() {
    return artifactLibrary
      .filter((item) => item.type === "manifold")
      .sort((a, b) => Number(b.createdAt || 0) - Number(a.createdAt || 0));
  }

  function getActionSpecsForArtifact(item) {
    const payload = getPayloadById(item.id);
    const requestedActionSpecs = getArtifactActionSpecs?.(item, payload);
    const extraActionSpecs = Array.isArray(requestedActionSpecs) ? requestedActionSpecs : [];
    return [
      ...extraActionSpecs,
      { action: "show", label: "Show", disabled: item.visible },
      { action: "hide", label: "Hide", disabled: !item.visible },
      { action: "refresh", label: "Refresh", disabled: false },
      { action: "delete", label: "Delete", disabled: false },
    ];
  }

  function notifyChange() {
    onLibraryChanged();
  }

  function persistArtifactLibrary() {
    const records = artifactLibrary
      .map((item) => artifactStore.metadataFromArtifact(item, item.hasPayload || artifactPayloadById.has(item.id)))
      .filter(Boolean);
    return queuePersist(() => artifactStore.saveArtifactIndex(records));
  }

  async function ensurePayloadLoaded(id) {
    if (artifactPayloadById.has(id)) return artifactPayloadById.get(id);
    const item = getArtifactById(id);
    if (!item?.hasPayload) return null;
    try {
      const payload = await artifactStore.loadArtifactPayload(id);
      if (payload != null && typeof payload === "object") {
        artifactPayloadById.set(id, payload);
        return payload;
      }
    } catch {
      // ignore payload hydration failures and fall back to refresh paths
    }
    return null;
  }

  async function loadArtifactLibrary() {
    try {
      const parsed = await artifactStore.loadArtifactRecords();
      if (!Array.isArray(parsed)) return;
      artifactLibrary.splice(0, artifactLibrary.length);
      artifactPayloadById.clear();
      const dedupById = new Map();
      const visibleArtifactIds = [];
      for (const item of parsed) {
        if (!item || typeof item !== "object") continue;
        if (!item.id || !item.type || !item.label) continue;
        let normalizedId = String(item.id);
        const type = String(item.type);
        const params = item.params && typeof item.params === "object" ? item.params : {};
        if (type === "libration_points") {
          const systemId = String(params.system || item.label || "").toLowerCase();
          if (!systemId) continue;
          normalizedId = librationArtifactId(systemId);
        }
        dedupById.set(normalizedId, {
          id: normalizedId,
          type,
          label: String(item.label),
          summary: typeof item.summary === "string" ? item.summary : "",
          params,
          visible: false,
          createdAt: Number(item.createdAt) || Date.now(),
          hasPayload: Boolean(item.hasPayload),
        });
        if (item.visible) visibleArtifactIds.push(normalizedId);
      }
      artifactLibrary.push(...dedupById.values());
      renderArtifactLibrary();
      for (const artifactId of visibleArtifactIds) {
        await showArtifactById(artifactId, { allowRefreshFallback: false, persist: false });
      }
      renderArtifactLibrary();
      notifyChange();
    } catch {
      // ignore invalid persisted state
    }
  }

  async function ensureLibrationArtifactsOnLoad() {
    const systemIds = systemSpecs.map((spec) => String(spec?.id || "").trim()).filter(Boolean);
    if (systemIds.length === 0) return;
    for (const systemId of systemIds) {
      const artifactId = librationArtifactId(systemId);
      registerArtifact({
        id: artifactId,
        type: "libration_points",
        label: systemId,
        params: { system: systemId },
        summary: "Prefetched on app load",
        visible: false,
      });
    }
    for (const systemId of systemIds) {
      const artifactId = librationArtifactId(systemId);
      try {
        const data = await preloadLibrationArtifact({
          systemId,
          artifactId,
          sessionId,
        });
        const points = Array.isArray(data?.points) ? data.points : [];
        registerArtifact({
          id: artifactId,
          type: "libration_points",
          label: systemId,
          params: { system: systemId },
          payload: data,
          summary: `${points.length} points`,
          visible: false,
        });
      } catch (error) {
        const msg = error instanceof Error ? error.message : String(error);
        appendWorkflowLog(`Libration preload failed for ${systemId}: ${msg}`);
      }
    }
  }

  function syncHeteroclinicArtifactSelectors() {
    if (!workflowHeteroclinicSourceArtifactEl || !workflowHeteroclinicTargetArtifactEl) return;
    const options = manifoldArtifactOptions();
    const prevSource = workflowHeteroclinicSourceArtifactEl.value;
    const prevTarget = workflowHeteroclinicTargetArtifactEl.value;

    const fill = (selectEl, fallbackLabel) => {
      selectEl.innerHTML = "";
      if (options.length === 0) {
        const option = document.createElement("option");
        option.value = "";
        option.textContent = fallbackLabel;
        selectEl.appendChild(option);
        selectEl.disabled = true;
        return;
      }
      for (const item of options) {
        const option = document.createElement("option");
        option.value = item.id;
        option.textContent = `${item.label} (${item.summary || "manifold"})`;
        selectEl.appendChild(option);
      }
      selectEl.disabled = false;
    };

    fill(workflowHeteroclinicSourceArtifactEl, "No manifold artifacts available");
    fill(workflowHeteroclinicTargetArtifactEl, "No manifold artifacts available");
    if (options.length === 0) return;

    workflowHeteroclinicSourceArtifactEl.value = options.some((item) => item.id === prevSource)
      ? prevSource
      : options[0].id;
    const preferredTarget = options.some((item) => item.id === prevTarget) ? prevTarget : (options[1]?.id || options[0].id);
    workflowHeteroclinicTargetArtifactEl.value = preferredTarget;
    if (workflowHeteroclinicTargetArtifactEl.value === workflowHeteroclinicSourceArtifactEl.value && options.length > 1) {
      const alt = options.find((item) => item.id !== workflowHeteroclinicSourceArtifactEl.value);
      workflowHeteroclinicTargetArtifactEl.value = alt ? alt.id : workflowHeteroclinicTargetArtifactEl.value;
    }
  }

  function ensureDistinctHeteroclinicArtifacts(changed = "source") {
    if (!workflowHeteroclinicSourceArtifactEl || !workflowHeteroclinicTargetArtifactEl) return;
    if (workflowHeteroclinicSourceArtifactEl.value !== workflowHeteroclinicTargetArtifactEl.value) return;
    const options = manifoldArtifactOptions();
    if (options.length < 2) return;
    if (changed === "source") {
      const altTarget = options.find((item) => item.id !== workflowHeteroclinicSourceArtifactEl.value);
      if (altTarget) workflowHeteroclinicTargetArtifactEl.value = altTarget.id;
      return;
    }
    const altSource = options.find((item) => item.id !== workflowHeteroclinicTargetArtifactEl.value);
    if (altSource) workflowHeteroclinicSourceArtifactEl.value = altSource.id;
  }

  async function showArtifactById(id, { allowRefreshFallback = true, persist = true } = {}) {
    const item = getArtifactById(id);
    if (!item) return;
    let payload = getPayloadById(id);
    if (!payload) {
      payload = await ensurePayloadLoaded(id);
    }
    if (!payload) {
      if (allowRefreshFallback) {
        await refreshArtifactById(id);
      }
      return;
    }

    const result = await onShowArtifact({ item, payload });
    if (result?.exclusiveType) {
      for (const other of artifactLibrary) {
        if (other.type === result.exclusiveType && other.id !== item.id) {
          other.visible = false;
        }
      }
    }
    item.visible = true;
    if (persist) persistArtifactLibrary();
    renderArtifactLibrary();
    notifyChange();
  }

  function hideArtifactById(id) {
    const item = getArtifactById(id);
    if (!item) return;
    onHideArtifact({ item });
    item.visible = false;
    persistArtifactLibrary();
    renderArtifactLibrary();
    notifyChange();
  }

  async function refreshArtifactById(id) {
    const item = getArtifactById(id);
    if (!item) return;
    try {
      await onRefreshArtifact({ item });
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      appendWorkflowLog(`Artifact refresh failed (${item.label}): ${msg}`);
    }
  }

  function deleteArtifactById(id) {
    hideArtifactById(id);
    const index = artifactLibrary.findIndex((entry) => entry.id === id);
    if (index >= 0) artifactLibrary.splice(index, 1);
    artifactPayloadById.delete(id);
    queuePersist(() => artifactStore.deleteArtifactPayload(id));
    persistArtifactLibrary();
    renderArtifactLibrary();
    notifyChange();
  }

  function registerArtifact({ id = null, type, label, params = {}, payload = null, summary = "", visible = true }) {
    const artifactId = id || (globalThis.crypto?.randomUUID?.() || `artifact-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`);
    let item = getArtifactById(artifactId);
    if (!item) {
      item = {
        id: artifactId,
        type,
        label,
        params,
        summary,
        visible: false,
        createdAt: Date.now(),
        hasPayload: false,
      };
      artifactLibrary.push(item);
    } else {
      item.type = type;
      item.label = label;
      item.params = params;
      item.summary = summary;
    }
    if (payload) {
      item.hasPayload = true;
      artifactPayloadById.set(artifactId, payload);
      queuePersist(() => artifactStore.saveArtifactPayload(artifactId, payload));
    }
    if (visible) {
      void showArtifactById(artifactId);
    } else {
      persistArtifactLibrary();
      renderArtifactLibrary();
      notifyChange();
    }
    return artifactId;
  }

  function renderArtifactLibrary() {
    if (!artifactLibraryListEl) {
      syncHeteroclinicArtifactSelectors();
      return;
    }
    const sorted = [...artifactLibrary].sort((a, b) => {
      const typeDelta = typeSortOrder(a.type) - typeSortOrder(b.type);
      if (typeDelta !== 0) return typeDelta;
      return (b.createdAt || 0) - (a.createdAt || 0);
    });
    artifactLibraryListEl.innerHTML = "";
    if (sorted.length === 0) {
      const empty = document.createElement("div");
      empty.className = "workflow-empty";
      empty.textContent = "No artifacts yet. Generate from Workflow to populate this list.";
      artifactLibraryListEl.appendChild(empty);
      syncHeteroclinicArtifactSelectors();
      return;
    }
    const categories = new Map();
    for (const item of sorted) {
      const meta = categoryMeta(item.type);
      if (!categories.has(meta.id)) {
        categories.set(meta.id, { ...meta, items: [] });
      }
      categories.get(meta.id).items.push(item);
    }
    const orderedCategories = [...categories.values()].sort((a, b) => a.order - b.order || a.label.localeCompare(b.label));
    for (const category of orderedCategories) {
      const section = document.createElement("details");
      section.className = "artifact-library-category";
      section.dataset.category = category.id;
      const defaultOpen = category.id !== "geometry";
      section.open = artifactCategoryOpenState.has(category.id) ? artifactCategoryOpenState.get(category.id) : defaultOpen;
      section.addEventListener("toggle", () => {
        artifactCategoryOpenState.set(category.id, section.open);
      });

      const header = document.createElement("summary");
      header.className = "artifact-library-category-header";
      const title = document.createElement("span");
      title.className = "artifact-library-category-title";
      title.textContent = category.label;
      const count = document.createElement("span");
      count.className = "artifact-library-category-count";
      count.textContent = `${category.items.length}`;
      header.append(title, count);

      const list = document.createElement("div");
      list.className = "artifact-library-category-list";
      for (const item of category.items) {
        const row = document.createElement("div");
        row.className = "artifact-library-row";

        const meta = document.createElement("div");
        meta.className = "artifact-library-meta";
        const name = document.createElement("div");
        name.className = "artifact-library-name";
        name.textContent = `${typeLabel(item.type)} - ${item.label}`;
        const state = document.createElement("div");
        state.className = `workflow-artifact-state${item.visible ? " active" : ""}`;
        state.textContent = item.visible ? "Visible" : "Hidden";
        meta.append(name, state);

        const sub = document.createElement("div");
        sub.className = "artifact-library-sub";
        sub.textContent = item.summary || "No summary";

        const actions = document.createElement("div");
        actions.className = "workflow-artifact-actions";
        const actionSpecs = getActionSpecsForArtifact(item);
        for (const spec of actionSpecs) {
          const button = document.createElement("button");
          button.type = "button";
          button.className = "subtle-btn";
          button.dataset.artifactAction = spec.action;
          button.dataset.artifactId = item.id;
          button.textContent = spec.label;
          button.disabled = spec.disabled;
          actions.appendChild(button);
        }

        row.append(meta, sub, actions);
        list.appendChild(row);
      }

      section.append(header, list);
      artifactLibraryListEl.appendChild(section);
    }
    syncHeteroclinicArtifactSelectors();
  }

  function bindEvents({ onClearAll = null } = {}) {
    if (artifactLibraryListEl) {
      artifactLibraryListEl.addEventListener("click", (event) => {
        const target = event.target instanceof Element ? event.target.closest("button[data-artifact-action]") : null;
        if (!target) return;
        const action = target.getAttribute("data-artifact-action");
        const artifactId = target.getAttribute("data-artifact-id");
        if (!action || !artifactId) return;
        if (action === "show") {
          void showArtifactById(artifactId);
        } else if (action === "hide") {
          hideArtifactById(artifactId);
        } else if (action === "refresh") {
          void refreshArtifactById(artifactId);
        } else if (action === "delete") {
          deleteArtifactById(artifactId);
        } else if (typeof onArtifactAction === "function") {
          const item = getArtifactById(artifactId);
          if (!item) return;
          const payload = getPayloadById(artifactId);
          void Promise.resolve(onArtifactAction({ action, item, payload })).catch((error) => {
            const msg = error instanceof Error ? error.message : String(error);
            appendWorkflowLog(`Artifact action failed (${item.label}): ${msg}`);
          });
        }
      });
    }
    if (artifactShowAllBtn) {
      artifactShowAllBtn.addEventListener("click", () => {
        for (const item of artifactLibrary) void showArtifactById(item.id);
      });
    }
    if (artifactHideAllBtn) {
      artifactHideAllBtn.addEventListener("click", () => {
        for (const item of artifactLibrary) hideArtifactById(item.id);
      });
    }
    if (artifactClearAllBtn) {
      artifactClearAllBtn.addEventListener("click", () => {
        const ids = artifactLibrary.map((item) => item.id);
        for (const id of ids) deleteArtifactById(id);
        onClearAll?.();
      });
    }
    if (workflowHeteroclinicSourceArtifactEl) {
      workflowHeteroclinicSourceArtifactEl.addEventListener("change", () => ensureDistinctHeteroclinicArtifacts("source"));
    }
    if (workflowHeteroclinicTargetArtifactEl) {
      workflowHeteroclinicTargetArtifactEl.addEventListener("change", () => ensureDistinctHeteroclinicArtifacts("target"));
    }
  }

  return {
    bindEvents,
    deleteArtifactById,
    ensureDistinctHeteroclinicArtifacts,
    ensureLibrationArtifactsOnLoad,
    getArtifactById,
    getArtifacts,
    getManifoldArtifactOptions: manifoldArtifactOptions,
    getPayloadById,
    isAnyVisible,
    librationArtifactId,
    loadArtifactLibrary,
    refreshArtifactById,
    registerArtifact,
    renderArtifactLibrary,
    showArtifactById,
    hideArtifactById,
    syncHeteroclinicArtifactSelectors,
  };
}
