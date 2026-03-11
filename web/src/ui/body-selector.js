/**
 * Reusable body-group card selector component.
 * Renders a collapsible group of body chips for multi-select.
 *
 * @param {Object} options
 * @param {HTMLElement} options.container - Container element to render into
 * @param {Array<{id: string, label: string, color?: string}>} options.bodyEntries - Bodies to display
 * @param {Set<string>} options.selectedIds - Currently selected body IDs
 * @param {function(Set<string>): void} options.onSelectionChange - Called when selection changes
 * @param {string} [options.groupLabel='Bodies'] - Label for the group summary
 * @param {boolean} [options.defaultOpen=true] - Whether the details is open by default
 */
export function createBodySelector({
  container,
  bodyEntries = [],
  selectedIds = new Set(),
  onSelectionChange = () => {},
  groupLabel = "Bodies",
  defaultOpen = true,
}) {
  if (!container) return null;

  const root = container.ownerDocument || document;

  function render() {
    container.innerHTML = "";

    if (bodyEntries.length === 0) {
      const empty = root.createElement("p");
      empty.className = "workflow-meta-empty";
      empty.textContent = "No bodies available.";
      container.appendChild(empty);
      return;
    }

    const details = root.createElement("details");
    details.className = "body-group";
    details.open = defaultOpen;

    const summary = root.createElement("summary");
    summary.className = "body-group-summary";

    const title = root.createElement("span");
    title.className = "body-group-title";
    title.textContent = groupLabel;

    const counts = root.createElement("span");
    counts.className = "body-group-count";
    const selectedCount = bodyEntries.filter((e) => selectedIds.has(e.id)).length;
    counts.textContent = `${selectedCount}/${bodyEntries.length}`;

    summary.append(title, counts);
    details.appendChild(summary);

    const grid = root.createElement("div");
    grid.className = "body-group-grid";

    for (const entry of bodyEntries) {
      const chip = root.createElement("button");
      chip.type = "button";
      chip.className = "body-chip" + (selectedIds.has(entry.id) ? " selected" : "");
      chip.dataset.body = entry.id;
      chip.setAttribute("aria-pressed", selectedIds.has(entry.id) ? "true" : "false");

      const dot = root.createElement("span");
      dot.className = "dot";
      dot.style.background = entry.color || "#808080";
      dot.setAttribute("aria-hidden", "true");

      const label = root.createElement("span");
      label.className = "body-chip-label";
      label.textContent = entry.label;

      chip.append(dot, label);
      chip.addEventListener("click", () => {
        const next = new Set(selectedIds);
        if (next.has(entry.id)) {
          next.delete(entry.id);
        } else {
          next.add(entry.id);
        }
        onSelectionChange(next);
      });

      grid.appendChild(chip);
    }

    details.appendChild(grid);
    container.appendChild(details);
  }

  function update({ bodyEntries: nextEntries, selectedIds: nextSelected }) {
    if (nextEntries !== undefined) bodyEntries = nextEntries;
    if (nextSelected !== undefined) selectedIds = nextSelected;
    render();
  }

  render();

  return {
    update,
    getSelectedIds: () => new Set(selectedIds),
  };
}
