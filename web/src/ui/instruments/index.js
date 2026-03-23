/**
 * Instruments drawer controller.
 *
 * Subscribes to spacecraft state, reconciles instrument cards in the drawer,
 * handles add/remove/edit. All mutations go through spacecraft-state.js.
 */

import { createInstrument } from "../../app/instruments.js";
import {
  getSpacecraft,
  addInstrument,
  removeInstrument,
  updateInstrument,
  subscribe,
} from "../../app/spacecraft-state.js";
import {
  bindDrawerElement,
  openInstrumentsDrawer,
  closeInstrumentsDrawer,
  isDrawerOpen,
  getDrawerSpacecraftId,
} from "./drawer.js";
import {
  createInstrumentCardElement,
  readInstrumentFromCard,
  onTypeChange,
} from "./instrument-card.js";

/**
 * Initialize the instruments drawer system.
 * Call once after the drawer HTML is mounted in the DOM.
 *
 * @param {Document} root
 * @returns {{ openForSpacecraft: (scId: string) => void, close: () => void }}
 */
export function initInstrumentsDrawer(root) {
  bindDrawerElement(root);

  const listEl = root.getElementById("instrumentsList");
  const addBtn = root.getElementById("instrumentAddBtn");
  const closeBtn = root.getElementById("instrumentsDrawerClose");

  // Close button
  if (closeBtn) {
    closeBtn.addEventListener("click", () => closeInstrumentsDrawer());
  }

  // Add instrument button
  if (addBtn) {
    addBtn.addEventListener("click", () => {
      const scId = getDrawerSpacecraftId();
      if (!scId) return;
      const instr = createInstrument("sensor");
      addInstrument(scId, instr);
    });
  }

  // Subscribe to state changes — reconcile cards when instruments change
  subscribe(() => {
    if (isDrawerOpen() && listEl) {
      const scId = getDrawerSpacecraftId();
      if (scId) patchInstrumentList(root, listEl, scId);
    }
  });

  function openForSpacecraft(scId) {
    const sc = getSpacecraft().find((s) => s.id === scId);
    if (!sc) return;
    openInstrumentsDrawer(scId, sc.name);
    if (listEl) patchInstrumentList(root, listEl, scId);
  }

  return {
    openForSpacecraft,
    close: closeInstrumentsDrawer,
  };
}

// ---------------------------------------------------------------------------
// DOM reconciliation (mirrors spacecraft controller's patchCardList pattern)
// ---------------------------------------------------------------------------

/** Track mounted card elements by instrument ID. */
const mountedCards = new Map();

function patchInstrumentList(root, listEl, spacecraftId) {
  const sc = getSpacecraft().find((s) => s.id === spacecraftId);
  const instruments = sc?.instruments || [];

  const targetIds = new Set(instruments.map((i) => i.id));

  // Remove cards no longer in state
  for (const [id, cardEl] of mountedCards) {
    if (!targetIds.has(id)) {
      cardEl.remove();
      mountedCards.delete(id);
    }
  }

  // Add cards for new instruments
  for (const instr of instruments) {
    if (!mountedCards.has(instr.id)) {
      const cardEl = createInstrumentCardElement(document, instr);
      listEl.appendChild(cardEl);
      mountedCards.set(instr.id, cardEl);
      bindInstrumentCardEvents(cardEl, spacecraftId, instr.id);
    }
  }

  // Ensure DOM order matches state order
  for (const instr of instruments) {
    const cardEl = mountedCards.get(instr.id);
    if (cardEl) listEl.appendChild(cardEl);
  }

  // Empty state message
  if (instruments.length === 0 && listEl.children.length === 0) {
    if (!listEl.querySelector(".instr-empty")) {
      const empty = document.createElement("div");
      empty.className = "instr-empty";
      empty.textContent = "No instruments configured. Click below to add one.";
      listEl.appendChild(empty);
    }
  } else {
    const empty = listEl.querySelector(".instr-empty");
    if (empty) empty.remove();
  }
}

function bindInstrumentCardEvents(cardEl, spacecraftId, instrumentId) {
  // Remove button
  const removeBtn = cardEl.querySelector(".instr-card-remove");
  if (removeBtn) {
    removeBtn.addEventListener("click", (e) => {
      e.stopPropagation();
      removeInstrument(spacecraftId, instrumentId);
      mountedCards.delete(instrumentId);
    });
  }

  // Name change
  const nameInput = cardEl.querySelector(".instr-card-name");
  if (nameInput) {
    nameInput.addEventListener("blur", () => {
      const data = readInstrumentFromCard(cardEl);
      updateInstrument(spacecraftId, instrumentId, {
        name: data.name,
      });
    });
  }

  // Type change → re-render fields + save
  const typeSelect = cardEl.querySelector('[data-role="instrType"]');
  if (typeSelect) {
    typeSelect.addEventListener("change", () => {
      onTypeChange(cardEl);
      saveCardState(cardEl, spacecraftId, instrumentId);
    });
  }

  // Debounced save on any input change within the card body
  const body = cardEl.querySelector(".instr-card-body");
  if (body) {
    body.addEventListener("change", () => {
      saveCardState(cardEl, spacecraftId, instrumentId);
    });
  }
}

function saveCardState(cardEl, spacecraftId, instrumentId) {
  const data = readInstrumentFromCard(cardEl);
  updateInstrument(spacecraftId, instrumentId, {
    name: data.name,
    type: data.type,
    config: data.config,
  });
}
