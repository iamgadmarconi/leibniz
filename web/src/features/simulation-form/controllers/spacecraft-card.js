/**
 * SpacecraftCard — a single spacecraft's state, properties, and physical inputs.
 * All element queries are scoped to the card's container element (no global IDs).
 */

import { presets } from "../../../app/constants.js";
import { parseCsvNumbers } from "../parsers.js";

const leo = presets.leo;

/**
 * Create the DOM element for a spacecraft card.
 * @param {Document} doc — document to create elements in
 * @param {Object} sc — spacecraft state entry from spacecraft-state.js
 * @param {boolean} isPrimary — if true, remove button is hidden
 * @param {boolean} isExpanded — initial expand state
 */
export function createSpacecraftCardElement(doc, sc, isPrimary, isExpanded) {
  const card = doc.createElement("div");
  card.className = "sc-card";
  card.dataset.scId = sc.id;
  card.dataset.expanded = String(isExpanded);
  if (isPrimary) card.dataset.primary = "true";

  card.innerHTML = `
    <div class="sc-card-header">
      <span class="sc-card-color" style="background:${sc.color}" title="Spacecraft color"></span>
      <input class="sc-card-name" type="text" value="${sc.name}" spellcheck="false" />
      <span class="sc-card-summary">${sc.stateType} · ${sc.mass_kg} kg</span>
      <button type="button" class="sc-card-instruments-badge" data-role="instrBadge" title="Configure instruments">
        <span data-role="instrCount">${(sc.instruments || []).length}</span> instr
      </button>
      <span class="sc-card-chevron">&#9662;</span>
      <button type="button" class="sc-card-remove" aria-label="Remove spacecraft">&times;</button>
    </div>
    <div class="sc-card-body">
      <div class="sc-section">
        <label>State Type</label>
        <select data-role="stateType">
          <option value="cartesian"${sc.stateType === "cartesian" ? " selected" : ""}>Cartesian</option>
          <option value="keplerian"${sc.stateType === "keplerian" ? " selected" : ""}>Keplerian (COE)</option>
        </select>
        <div data-role="cartesianInputs"${sc.stateType === "keplerian" ? ' style="display:none"' : ""}>
          <label data-role="cartesianStateLabel">x, y, z, vx, vy, vz (km, km/s)</label>
          <input data-role="y0Input" value="${sc.y0 ?? leo.y0}" />
        </div>
        <div data-role="keplerianInputs"${sc.stateType !== "keplerian" ? ' style="display:none"' : ""}>
          <div class="row">
            <div><label>a (km)</label><input data-role="coe_a" type="number" value="${sc.coe?.a ?? leo.coe.a}" step="any" /></div>
            <div><label>e</label><input data-role="coe_e" type="number" value="${sc.coe?.e ?? leo.coe.e}" step="0.0001" min="0" /></div>
          </div>
          <div class="row">
            <div><label>i (&deg;)</label><input data-role="coe_i" type="number" value="${sc.coe?.i ?? leo.coe.i}" step="any" /></div>
            <div><label>&Omega; (&deg;)</label><input data-role="coe_raan" type="number" value="${sc.coe?.raan ?? leo.coe.raan}" step="any" /></div>
          </div>
          <div class="row">
            <div><label>&omega; (&deg;)</label><input data-role="coe_aop" type="number" value="${sc.coe?.aop ?? leo.coe.aop}" step="any" /></div>
            <div><label>&nu; (&deg;)</label><input data-role="coe_ta" type="number" value="${sc.coe?.ta ?? leo.coe.ta}" step="any" /></div>
          </div>
        </div>
      </div>
      <div class="sc-section">
        <label style="font-size:11px; text-transform:uppercase; letter-spacing:0.5px; color:var(--muted);">Physical Properties</label>
        <div class="row">
          <div><label>Mass (kg)</label><input data-role="scMassKg" type="number" value="${sc.mass_kg}" step="any" min="0" /></div>
          <div><label>Area (m&sup2;)</label><input data-role="scAreaM2" type="number" value="${sc.area_m2}" step="any" min="0" /></div>
        </div>
        <div class="row">
          <div><label>Cd (drag)</label><input data-role="scCd" type="number" value="${sc.cd}" step="any" min="0" /></div>
          <div><label>Cr (SRP)</label><input data-role="scCr" type="number" value="${sc.cr}" step="any" min="0" /></div>
        </div>
      </div>
    </div>
  `;

  return card;
}

/**
 * Create a SpacecraftCard controller bound to a specific DOM container.
 */
export function createSpacecraftCard({ container, id }) {
  const q = (role) => container.querySelector(`[data-role="${role}"]`);

  function getStateType() {
    return q("stateType")?.value || "cartesian";
  }

  function getInitialState(isCr3bp) {
    if (isCr3bp || getStateType() === "cartesian") {
      return parseCsvNumbers(q("y0Input")?.value || "");
    }
    return [
      parseFloat(q("coe_a")?.value),
      parseFloat(q("coe_e")?.value),
      parseFloat(q("coe_i")?.value),
      parseFloat(q("coe_raan")?.value),
      parseFloat(q("coe_aop")?.value),
      parseFloat(q("coe_ta")?.value),
    ];
  }

  function setInitialState(values) {
    const input = q("y0Input");
    if (input) input.value = Array.isArray(values) ? values.join(", ") : String(values);
  }

  function getPhysicalProperties() {
    return {
      mass_kg: parseFloat(q("scMassKg")?.value ?? "1000") || 1000,
      area_m2: parseFloat(q("scAreaM2")?.value ?? "10") || 10,
      cd: parseFloat(q("scCd")?.value ?? "2.2") || 2.2,
      cr: parseFloat(q("scCr")?.value ?? "1.2") || 1.2,
    };
  }

  function toPayload(isCr3bp, hasObject) {
    const state = hasObject ? getInitialState(isCr3bp) : null;
    return {
      ...(state != null ? { state } : {}),
      state_type: getStateType(),
      ...getPhysicalProperties(),
    };
  }

  function bindStateTypeToggle() {
    const select = q("stateType");
    const cart = q("cartesianInputs");
    const kep = q("keplerianInputs");
    if (select && cart && kep) {
      select.onchange = () => {
        const isKep = select.value === "keplerian";
        cart.style.display = isKep ? "none" : "";
        kep.style.display = isKep ? "" : "none";
      };
    }
  }

  function getSummaryText() {
    const props = getPhysicalProperties();
    return `${getStateType()} · ${props.mass_kg} kg`;
  }

  bindStateTypeToggle();

  return {
    id,
    container,
    getStateType,
    getInitialState,
    setInitialState,
    getPhysicalProperties,
    toPayload,
    getSummaryText,
    q,
  };
}
