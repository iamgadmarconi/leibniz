import { getBodyDisplayName, getBodyName, isAsteroidBodyId } from "./body-systems.js";

function setFocusDefault(focusSelectEl) {
  if (focusSelectEl.querySelector('option[value="earth"]')) {
    focusSelectEl.value = "earth";
  } else if (focusSelectEl.options.length > 0) {
    focusSelectEl.selectedIndex = 0;
  }
}

const SMART_DEFAULT_BODY_IDS = [
  "sun",
  "mercury",
  "venus",
  "earth",
  "moon",
  "mars",
  "jupiter",
  "saturn",
  "uranus",
  "neptune",
  "pluto",
];

const GROUP_SPECS = [
  {
    id: "star",
    label: "Star",
    defaultOpen: true,
    bodyIds: ["sun"],
  },
  {
    id: "inner",
    label: "Inner System",
    defaultOpen: true,
    bodyIds: ["mercury", "venus", "earth", "moon", "mars", "phobos", "deimos"],
  },
  {
    id: "jupiter",
    label: "Jupiter System",
    defaultOpen: false,
    bodyIds: ["jupiter", "io", "europa", "ganymede", "callisto", "amalthea", "himalia", "thebe", "adrastea", "metis"],
  },
  {
    id: "saturn",
    label: "Saturn System",
    defaultOpen: false,
    bodyIds: ["saturn", "mimas", "enceladus", "tethys", "dione", "rhea", "titan", "hyperion", "iapetus", "phoebe", "pan", "helene"],
  },
  {
    id: "uranus",
    label: "Uranus System",
    defaultOpen: false,
    bodyIds: ["uranus", "ariel", "umbriel", "titania", "oberon", "miranda", "puck"],
  },
  {
    id: "neptune",
    label: "Neptune System",
    defaultOpen: false,
    bodyIds: ["neptune", "triton", "nereid", "proteus", "larissa"],
  },
  {
    id: "other",
    label: "Other Bodies",
    defaultOpen: false,
    bodyIds: ["pluto"],
  },
  {
    id: "asteroids",
    label: "Asteroids",
    defaultOpen: false,
    bodyIds: [],
  },
];

const GROUP_INDEX = new Map(
  GROUP_SPECS.flatMap((group) => group.bodyIds.map((bodyId) => [bodyId, group.id])),
);

const PRESET_BODY_IDS = {
  major: SMART_DEFAULT_BODY_IDS,
  inner: ["sun", "mercury", "venus", "earth", "moon", "mars", "phobos", "deimos"],
  outer: [
    "sun",
    "jupiter",
    "io",
    "europa",
    "ganymede",
    "callisto",
    "saturn",
    "titan",
    "enceladus",
    "uranus",
    "titania",
    "neptune",
    "triton",
    "pluto",
  ],
  solar: [
    "sun",
    "mercury",
    "venus",
    "earth",
    "moon",
    "mars",
    "phobos",
    "deimos",
    "jupiter",
    "io",
    "europa",
    "ganymede",
    "callisto",
    "amalthea",
    "himalia",
    "thebe",
    "adrastea",
    "metis",
    "saturn",
    "mimas",
    "enceladus",
    "tethys",
    "dione",
    "rhea",
    "titan",
    "hyperion",
    "iapetus",
    "phoebe",
    "pan",
    "helene",
    "uranus",
    "ariel",
    "umbriel",
    "titania",
    "oberon",
    "miranda",
    "puck",
    "neptune",
    "triton",
    "nereid",
    "proteus",
    "larissa",
    "pluto",
  ],
};

function compareBodyEntries(a, b) {
  return a.label.localeCompare(b.label, undefined, { sensitivity: "base" });
}

function getBodyEntriesFromCatalog(ctx) {
  const { state, bodyColors } = ctx;
  if (Array.isArray(state.bodyCatalog) && state.bodyCatalog.length > 0) {
    return state.bodyCatalog
      .map((body) => {
        const id = getBodyName(body);
        if (!id) return null;
        return {
          id,
          label: getBodyDisplayName(body, state.bodyCatalog),
          color: body.color || bodyColors[id] || "#808080",
          isAsteroid: isAsteroidBodyId(id),
        };
      })
      .filter(Boolean);
  }

  return Object.entries(bodyColors || {}).map(([id, color]) => ({
    id,
    label: getBodyDisplayName(id),
    color: color || "#808080",
    isAsteroid: isAsteroidBodyId(id),
  }));
}

function ensureSelectionSet(ctx) {
  if (!(ctx.state.nbodySelectedBodyIds instanceof Set)) {
    ctx.state.nbodySelectedBodyIds = new Set();
  }
  return ctx.state.nbodySelectedBodyIds;
}

function ensureOpenGroupSet(ctx) {
  if (!(ctx.state.nbodyOpenGroups instanceof Set)) {
    ctx.state.nbodyOpenGroups = new Set(
      GROUP_SPECS.filter((group) => group.defaultOpen).map((group) => group.id),
    );
  }
  return ctx.state.nbodyOpenGroups;
}

function initializeSelectionState(ctx, bodyEntries) {
  const selectedBodyIds = ensureSelectionSet(ctx);
  const validIds = new Set(bodyEntries.map((entry) => entry.id));
  const previousSize = selectedBodyIds.size;

  for (const bodyId of Array.from(selectedBodyIds)) {
    if (!validIds.has(bodyId)) selectedBodyIds.delete(bodyId);
  }

  const needsDefaultSelection = !ctx.state.nbodySelectionInitialized
    || (previousSize > 0 && selectedBodyIds.size === 0);

  if (needsDefaultSelection && selectedBodyIds.size === 0) {
    for (const bodyId of SMART_DEFAULT_BODY_IDS) {
      if (validIds.has(bodyId)) selectedBodyIds.add(bodyId);
    }
    if (selectedBodyIds.size === 0 && bodyEntries[0]) {
      selectedBodyIds.add(bodyEntries[0].id);
    }
  }

  ctx.state.nbodySelectionInitialized = true;
}

function getFilterText(ctx) {
  return String(ctx.state.nbodyFilter || "").trim().toLowerCase();
}

function getGroupForEntry(entry) {
  if (entry.isAsteroid) return "asteroids";
  return GROUP_INDEX.get(entry.id) || "other";
}

function getGroupedEntries(entries) {
  const grouped = new Map(GROUP_SPECS.map((group) => [group.id, []]));
  for (const entry of entries) {
    grouped.get(getGroupForEntry(entry))?.push(entry);
  }
  for (const list of grouped.values()) {
    list.sort(compareBodyEntries);
  }
  return grouped;
}

function updateSelectionSummary(ctx, visibleEntries, allEntries) {
  const summaryEl = ctx.elements.optional.nbodySelectionSummary;
  if (!summaryEl) return;

  const selectedBodyIds = ensureSelectionSet(ctx);
  const selectedCount = allEntries.filter((entry) => selectedBodyIds.has(entry.id)).length;
  const visibleCount = visibleEntries.length;
  const totalCount = allEntries.length;

  let text = `${selectedCount} selected`;
  if (getFilterText(ctx)) {
    text += `, ${visibleCount} shown`;
  } else {
    text += ` of ${totalCount}`;
  }
  summaryEl.textContent = text;
}

function syncFocusOptions(ctx, bodyEntries) {
  const { root, elements } = ctx;
  const focusSelectEl = elements.required.focusSelect;
  const previousValue = focusSelectEl.value;

  focusSelectEl.innerHTML = "";
  for (const entry of bodyEntries) {
    const option = root.createElement("option");
    option.value = entry.id;
    option.textContent = entry.label;
    focusSelectEl.appendChild(option);
  }

  if (previousValue && focusSelectEl.querySelector(`option[value="${previousValue}"]`)) {
    focusSelectEl.value = previousValue;
    return;
  }
  setFocusDefault(focusSelectEl);
}

function renderBodyChip(ctx, entry) {
  const chip = ctx.root.createElement("button");
  chip.type = "button";
  chip.className = "body-chip";
  chip.dataset.body = entry.id;
  chip.setAttribute("aria-pressed", ensureSelectionSet(ctx).has(entry.id) ? "true" : "false");
  if (ensureSelectionSet(ctx).has(entry.id)) chip.classList.add("selected");

  const dot = ctx.root.createElement("span");
  dot.className = "dot";
  dot.style.background = entry.color;
  dot.setAttribute("aria-hidden", "true");

  const label = ctx.root.createElement("span");
  label.className = "body-chip-label";
  label.textContent = entry.label;

  chip.append(dot, label);
  chip.onclick = () => toggleBodySelection(ctx, entry.id);
  return chip;
}

function renderGroupedBodyList(ctx, bodyEntries) {
  const { elements } = ctx;
  const bodyGridEl = elements.required.bodyGrid;
  const groupedEntries = getGroupedEntries(bodyEntries);
  const filterText = getFilterText(ctx);
  const openGroupIds = ensureOpenGroupSet(ctx);

  bodyGridEl.innerHTML = "";

  if (bodyEntries.length === 0) {
    const emptyState = ctx.root.createElement("p");
    emptyState.className = "nbody-empty-state";
    emptyState.textContent = "No bodies match the current filter.";
    bodyGridEl.appendChild(emptyState);
    return;
  }

  for (const group of GROUP_SPECS) {
    const entries = groupedEntries.get(group.id) || [];
    if (entries.length === 0) continue;

    const details = ctx.root.createElement("details");
    details.className = "body-group";
    details.open = Boolean(filterText) || openGroupIds.has(group.id);
    details.ontoggle = () => {
      if (details.open) {
        openGroupIds.add(group.id);
      } else {
        openGroupIds.delete(group.id);
      }
    };

    const summary = ctx.root.createElement("summary");
    summary.className = "body-group-summary";

    const title = ctx.root.createElement("span");
    title.className = "body-group-title";
    title.textContent = group.label;

    const counts = ctx.root.createElement("span");
    counts.className = "body-group-count";
    const selectedInGroup = entries.filter((entry) => ensureSelectionSet(ctx).has(entry.id)).length;
    counts.textContent = `${selectedInGroup}/${entries.length}`;

    summary.append(title, counts);
    details.appendChild(summary);

    const grid = ctx.root.createElement("div");
    grid.className = "body-group-grid";
    for (const entry of entries) {
      grid.appendChild(renderBodyChip(ctx, entry));
    }
    details.appendChild(grid);
    bodyGridEl.appendChild(details);
  }
}

function renderBodySelector(ctx, bodyEntries) {
  initializeSelectionState(ctx, bodyEntries);
  syncFocusOptions(ctx, bodyEntries);
  if (ctx.elements.optional.nbodySearchInput) {
    ctx.elements.optional.nbodySearchInput.value = ctx.state.nbodyFilter || "";
  }

  const filterText = getFilterText(ctx);
  const visibleEntries = filterText
    ? bodyEntries.filter((entry) => {
      const haystack = `${entry.label} ${entry.id}`.toLowerCase();
      return haystack.includes(filterText);
    })
    : bodyEntries;

  renderGroupedBodyList(ctx, visibleEntries);
  updateSelectionSummary(ctx, visibleEntries, bodyEntries);
}

function rerenderBodySelector(ctx) {
  renderBodySelector(ctx, getBodyEntriesFromCatalog(ctx));
}

function toggleBodySelection(ctx, bodyId) {
  const selectedBodyIds = ensureSelectionSet(ctx);
  if (selectedBodyIds.has(bodyId)) {
    selectedBodyIds.delete(bodyId);
  } else {
    selectedBodyIds.add(bodyId);
  }
  rerenderBodySelector(ctx);
  ctx.onSelectedBodiesChange?.();
}

export function buildBodyGrid(ctx) {
  rerenderBodySelector(ctx);
}

export function buildBodyGridFallback(ctx) {
  rerenderBodySelector(ctx);
}

export function getSelectedBodies(ctx) {
  return Array.from(ensureSelectionSet(ctx));
}

export function ensureBodyChipSelected(ctx, bodyId) {
  if (!bodyId) return;
  const selectedBodyIds = ensureSelectionSet(ctx);
  if (!selectedBodyIds.has(bodyId)) {
    selectedBodyIds.add(bodyId);
    rerenderBodySelector(ctx);
    ctx.onSelectedBodiesChange?.();
  }
}

export function setNbodyFilter(ctx, value) {
  ctx.state.nbodyFilter = String(value || "");
  rerenderBodySelector(ctx);
}

export function selectAllBodies(ctx) {
  const selectedBodyIds = ensureSelectionSet(ctx);
  for (const entry of getBodyEntriesFromCatalog(ctx)) {
    selectedBodyIds.add(entry.id);
  }
  rerenderBodySelector(ctx);
  ctx.onSelectedBodiesChange?.();
}

export function deselectAllBodies(ctx) {
  ctx.state.nbodySelectedBodyIds = new Set();
  ctx.state.nbodySelectionInitialized = true;
  rerenderBodySelector(ctx);
  ctx.onSelectedBodiesChange?.();
}

export function applyNbodyPreset(ctx, presetId) {
  const allEntries = getBodyEntriesFromCatalog(ctx);
  const validIds = new Set(allEntries.map((entry) => entry.id));
  const selectedBodyIds = ensureSelectionSet(ctx);

  if (presetId === "addAsteroids") {
    for (const entry of allEntries) {
      if (entry.isAsteroid) selectedBodyIds.add(entry.id);
    }
  } else {
    const presetIds = PRESET_BODY_IDS[presetId] || [];
    ctx.state.nbodySelectedBodyIds = new Set(presetIds.filter((bodyId) => validIds.has(bodyId)));
  }

  rerenderBodySelector(ctx);
  ctx.onSelectedBodiesChange?.();
}
