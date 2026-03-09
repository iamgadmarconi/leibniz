import { getBodyName } from "./body-systems.js";

function setFocusDefault(focusSelectEl) {
  if (focusSelectEl.querySelector('option[value="earth"]')) {
    focusSelectEl.value = "earth";
  } else if (focusSelectEl.options.length > 0) {
    focusSelectEl.selectedIndex = 0;
  }
}

export function buildBodyGrid(ctx) {
  const { root, elements, state, bodyColors } = ctx;
  const bodyGridEl = elements.required.bodyGrid;
  const focusSelectEl = elements.required.focusSelect;

  bodyGridEl.innerHTML = "";
  focusSelectEl.innerHTML = "";

  for (const body of state.bodyCatalog) {
    const id = getBodyName(body);
    if (!id) continue;

    const chip = root.createElement("div");
    chip.className = "body-chip selected";
    chip.dataset.body = id;
    const color = body.color || bodyColors[id] || "#808080";
    chip.innerHTML = `<span class="dot" style="background:${color}"></span>${id}`;
    chip.onclick = () => {
      chip.classList.toggle("selected");
      ctx.onSelectedBodiesChange?.();
    };
    bodyGridEl.appendChild(chip);

    const option = root.createElement("option");
    option.value = id;
    option.textContent = id;
    focusSelectEl.appendChild(option);
  }

  setFocusDefault(focusSelectEl);
}

export function buildBodyGridFallback(ctx) {
  const { root, elements, bodyColors } = ctx;
  const bodyGridEl = elements.required.bodyGrid;
  const focusSelectEl = elements.required.focusSelect;

  bodyGridEl.innerHTML = "";
  focusSelectEl.innerHTML = "";

  for (const [id, color] of Object.entries(bodyColors)) {
    const chip = root.createElement("div");
    chip.className = "body-chip selected";
    chip.dataset.body = id;
    chip.innerHTML = `<span class="dot" style="background:${color}"></span>${id}`;
    chip.onclick = () => {
      chip.classList.toggle("selected");
      ctx.onSelectedBodiesChange?.();
    };
    bodyGridEl.appendChild(chip);

    const option = root.createElement("option");
    option.value = id;
    option.textContent = id;
    focusSelectEl.appendChild(option);
  }

  setFocusDefault(focusSelectEl);
}

export function getSelectedBodies(ctx) {
  const bodyGridEl = ctx.elements.required.bodyGrid;
  return Array.from(bodyGridEl.querySelectorAll(".body-chip.selected"))
    .map((chip) => chip.dataset.body)
    .filter(Boolean);
}

export function ensureBodyChipSelected(ctx, bodyId) {
  const bodyGridEl = ctx.elements.required.bodyGrid;
  const chip = bodyGridEl.querySelector(`.body-chip[data-body="${bodyId}"]`);
  if (chip) {
    chip.classList.add("selected");
    ctx.onSelectedBodiesChange?.();
  }
}
