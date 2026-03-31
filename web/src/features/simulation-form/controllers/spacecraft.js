/**
 * SpacecraftController — manages a list of spacecraft cards with accordion behavior.
 * Subscribes to spacecraft-state store and reconciles DOM on state changes.
 */

import {
  getSpacecraft,
  getActiveSpacecraftId,
  getResolvedActiveSpacecraftId,
  setActiveSpacecraft,
  addSpacecraft as storeAdd,
  removeSpacecraft as storeRemove,
  updateSpacecraft,
  subscribe,
} from "../../../app/spacecraft-state.js";
import { createInstrument } from "../../../app/instruments.js";
import { createSpacecraftCard, createSpacecraftCardElement } from "./spacecraft-card.js";
import { assembleWalkerConstellation, assembleCGTConstellation } from "../../../data/api-client.js";

export function createSpacecraftController({ root }) {
  const cards = new Map(); // id → SpacecraftCard controller
  let listEl = null;
  let addBtnEl = null;
  let _onInstrumentsBadgeClick = null;

  function getListEl() {
    if (!listEl) listEl = root.getElementById("spacecraftCardList") || root.querySelector('[data-role="spacecraftCardList"]');
    return listEl;
  }

  function getAddBtn() {
    if (!addBtnEl) addBtnEl = root.getElementById("scAddBtn") || root.querySelector('[data-role="scAddBtn"]');
    return addBtnEl;
  }

  // ── Card list reconciliation ──────────────────────────────────

  function patchCardList() {
    const container = getListEl();
    if (!container) return;

    const scList = getSpacecraft();
    const activeId = getActiveSpacecraftId();
    const existingIds = new Set(cards.keys());
    const targetIds = new Set(scList.map((sc) => sc.id));

    // Remove cards no longer in state
    for (const id of existingIds) {
      if (!targetIds.has(id)) {
        const card = cards.get(id);
        card.container.remove();
        cards.delete(id);
      }
    }

    // Add/update cards
    for (let i = 0; i < scList.length; i++) {
      const sc = scList[i];
      const isExpanded = sc.id === activeId;
      const isPrimary = i === 0;

      if (cards.has(sc.id)) {
        // Update existing card
        const card = cards.get(sc.id);
        card.container.dataset.expanded = String(isExpanded);
        const summary = card.container.querySelector(".sc-card-summary");
        if (summary) summary.textContent = card.getSummaryText();
        // Update instruments badge count
        const instrCount = card.container.querySelector('[data-role="instrCount"]');
        if (instrCount) instrCount.textContent = String((sc.instruments || []).length);
      } else {
        // Create new card
        const el = createSpacecraftCardElement(root, sc, isPrimary, isExpanded);
        container.appendChild(el);
        const cardCtrl = createSpacecraftCard({ container: el, id: sc.id });
        cards.set(sc.id, cardCtrl);
        bindCardEvents(el, sc.id);
      }
    }

    // Ensure correct DOM order
    const children = [...container.children];
    for (let i = 0; i < scList.length; i++) {
      const card = cards.get(scList[i].id);
      if (card && children[i] !== card.container) {
        container.insertBefore(card.container, children[i] || null);
      }
    }
  }

  function bindCardEvents(el, scId) {
    const header = el.querySelector(".sc-card-header");
    const removeBtn = el.querySelector(".sc-card-remove");
    const nameInput = el.querySelector(".sc-card-name");
    const instrBadge = el.querySelector(".sc-card-instruments-badge");

    // Accordion: click header to expand; click again on the open card to collapse all
    if (header) {
      header.addEventListener("click", (e) => {
        if (e.target === nameInput || e.target === removeBtn) return;
        if (instrBadge && (e.target === instrBadge || instrBadge.contains(e.target))) return;
        if (getActiveSpacecraftId() === scId) setActiveSpacecraft(null);
        else setActiveSpacecraft(scId);
      });
    }

    // Instruments badge → open drawer
    if (instrBadge) {
      instrBadge.addEventListener("click", (e) => {
        e.stopPropagation();
        if (_onInstrumentsBadgeClick) _onInstrumentsBadgeClick(scId);
      });
    }

    // Remove
    if (removeBtn) {
      removeBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        storeRemove(scId);
      });
    }

    // Name edit
    if (nameInput) {
      nameInput.addEventListener("blur", () => {
        updateSpacecraft(scId, { name: nameInput.value });
      });
      nameInput.addEventListener("click", (e) => e.stopPropagation());
    }
  }

  // ── Public API ────────────────────────────────────────────────

  function getActive() {
    return cards.get(getActiveSpacecraftId()) || cards.values().next().value;
  }

  function addSpacecraftUI() {
    storeAdd();
  }

  function setInitialState(values) {
    getActive()?.setInitialState(values);
  }

  function toPayload(isCr3bp, hasObject) {
    return getActive()?.toPayload(isCr3bp, hasObject !== false);
  }

  /** Return payload array for all spacecraft cards. */
  function toPayloadAll(isCr3bp) {
    const scList = getSpacecraft();
    return scList.map((sc) => {
      const card = cards.get(sc.id);
      const payload = card
        ? card.toPayload(isCr3bp, true)
        : { state_type: "cartesian", mass_kg: 1000, area_m2: 10, cd: 2.2, cr: 1.2 };
      return { name: sc.name, color: sc.color, ...payload };
    });
  }

  function getState() {
    return {
      active: getActiveSpacecraftId(),
      cards: [...cards.values()].map((c) => ({ id: c.id, ...c.toPayload(false, true) })),
    };
  }

  function _cloneSourceInstruments() {
    const sourceId = getResolvedActiveSpacecraftId();
    const sourceSc = getSpacecraft().find((sc) => sc.id === sourceId);
    return (sourceSc?.instruments || []).map((instr) =>
      createInstrument(instr.type, { name: instr.name, config: { ...instr.config } }),
    );
  }

  function _addSpacecraftFromResponse(spacecraft) {
    for (const sc of spacecraft) {
      const k = sc.state_keplerian;
      storeAdd({
        name: sc.name,
        stateType: "keplerian",
        coe: { a: k.sma, e: k.ecc, i: k.inc, raan: k.raan, aop: k.aop, ta: k.ta },
        instruments: _cloneSourceInstruments(),
      });
    }
  }

  function bindConstellationForm() {
    const constellationBtn = root.querySelector('[data-role="scConstellationBtn"]');
    const form = root.querySelector('[data-role="constellationForm"]');
    const walkerFields = root.querySelector('[data-role="walkerFields"]');
    const cgtFields = root.querySelector('[data-role="cgtFields"]');
    const tabWalker = root.querySelector('[data-role="constellationTabWalker"]');
    const tabCGT = root.querySelector('[data-role="constellationTabCGT"]');
    const walkerGenerateBtn = root.querySelector('[data-role="walkerGenerate"]');
    const cgtGenerateBtn = root.querySelector('[data-role="cgtGenerate"]');

    if (constellationBtn && form) {
      constellationBtn.addEventListener("click", () => {
        form.style.display = form.style.display === "none" ? "" : "none";
      });
    }

    // Tab switching
    if (tabWalker && tabCGT && walkerFields && cgtFields) {
      tabWalker.addEventListener("click", () => {
        walkerFields.style.display = "";
        cgtFields.style.display = "none";
        tabWalker.classList.add("active");
        tabCGT.classList.remove("active");
      });
      tabCGT.addEventListener("click", () => {
        walkerFields.style.display = "none";
        cgtFields.style.display = "";
        tabCGT.classList.add("active");
        tabWalker.classList.remove("active");
      });
    }

    // Walker generate
    if (walkerGenerateBtn) {
      walkerGenerateBtn.addEventListener("click", async () => {
        const val = (role) => parseFloat(root.querySelector(`[data-role="${role}"]`)?.value);
        const T = Math.round(val("walkerT"));
        const P = Math.round(val("walkerP"));
        const F = Math.round(val("walkerF"));
        if (!T || !P || T < 1 || P < 1 || T % P !== 0) return;

        try {
          const result = await assembleWalkerConstellation({
            t: T, p: P, f: F,
            sma: val("walkerA"), inc: val("walkerInc"), ecc: val("walkerE") || 0,
          });
          _addSpacecraftFromResponse(result.spacecraft);
          if (form) form.style.display = "none";
        } catch (err) {
          console.error("Walker constellation generation failed:", err);
        }
      });
    }

    // CGT generate
    if (cgtGenerateBtn) {
      cgtGenerateBtn.addEventListener("click", async () => {
        const val = (role) => parseFloat(root.querySelector(`[data-role="${role}"]`)?.value);
        const R = Math.round(val("cgtRevolutions"));
        const D = Math.round(val("cgtDays"));
        const N = Math.round(val("cgtNSat"));
        if (!R || !D || !N || R < 1 || D < 1 || N < 1) return;

        try {
          const result = await assembleCGTConstellation({
            revolutions: R, days: D, n_sat: N,
            inclination_deg: val("cgtInc"), ecc: val("cgtE") || 0,
          });
          _addSpacecraftFromResponse(result.spacecraft);
          if (form) form.style.display = "none";
        } catch (err) {
          console.error("CGT constellation generation failed:", err);
        }
      });
    }
  }

  function bindEvents() {
    const addBtn = getAddBtn();
    if (addBtn) {
      addBtn.addEventListener("click", () => addSpacecraftUI());
    }

    bindConstellationForm();

    // Subscribe to state changes
    subscribe(() => patchCardList());

    // Initial render
    patchCardList();
  }

  return {
    getActive,
    addSpacecraft: addSpacecraftUI,
    removeSpacecraft: storeRemove,
    setInitialState,
    toPayload,
    toPayloadAll,
    getState,
    getActiveSpacecraftId,
    bindEvents,
    /** Register a callback for when the instruments badge is clicked. */
    setOnInstrumentsBadgeClick(handler) {
      _onInstrumentsBadgeClick = handler;
    },
  };
}
