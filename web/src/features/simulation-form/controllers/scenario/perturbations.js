/**
 * Per-body perturbation panel manager.
 *
 * Dynamically renders one collapsible <details> panel per body in the scenario.
 * All bodies get gravity + SRP; bodies with an atmosphere also get drag.
 * All element queries are scoped via data-role + data-pert-body attributes
 * (no global ids) so multiple panels can coexist.
 */

import { loadFragments } from "../../fragments/loader.js";
import { parseOptionalCsvNumbers } from "../../parsers.js";
import { getBodyDisplayName } from "../../body-systems.js";

export function createPerturbationsController({ root, bodyColors = {} }) {
  let fragmentCache = null;
  const panels = new Map(); // bodyId → { el, isCentral }

  async function ensureFragments() {
    if (!fragmentCache) {
      const [gravity, drag, srp] = await loadFragments(
        "perturbation-gravity",
        "perturbation-drag",
        "perturbation-srp",
      );
      fragmentCache = { gravity, drag, srp };
    }
    return fragmentCache;
  }

  function getContainer() {
    return root.getElementById("perturbationsFieldset")
      || root.querySelector('[data-role="perturbationsFieldset"]');
  }

  /** Remove all id= attributes from HTML and add data-pert-body to data-role elements. */
  function scopeFragment(html, bodyId) {
    const wrapper = root.createElement("div");
    wrapper.innerHTML = html;
    for (const el of wrapper.querySelectorAll("[id]")) el.removeAttribute("id");
    for (const el of wrapper.querySelectorAll("[data-role]")) el.dataset.pertBody = bodyId;
    for (const el of wrapper.querySelectorAll('input[type="checkbox"]')) el.dataset.pertBody = bodyId;
    return wrapper.innerHTML;
  }

  /** Query an element inside a body's panel by data-role. */
  function q(bodyId, role) {
    const panel = panels.get(bodyId)?.el;
    return panel?.querySelector(`[data-role="${role}"]`) ?? null;
  }

  function updateBadges(bodyId) {
    const panel = panels.get(bodyId);
    if (!panel) return;
    const el = panel.el.querySelector(".pert-body-badges");
    if (!el) return;

    const badges = [];
    if (q(bodyId, "gravityEnabled")?.checked) {
      const d = q(bodyId, "gravityDegree")?.value || "2";
      badges.push(`J${d}`);
    }
    if (q(bodyId, "srpEnabled")?.checked) badges.push("SRP");
    if (q(bodyId, "dragEnabled")?.checked) badges.push("Drag");
    el.innerHTML = badges.map((t) => `<span class="pert-badge">${t}</span>`).join("");
  }

  function wireToggles(bodyId) {
    function wire(cbRole, panelRole) {
      const cb = q(bodyId, cbRole);
      const pnl = q(bodyId, panelRole);
      if (!cb || !pnl) return;
      cb.onchange = () => {
        pnl.style.display = cb.checked ? "block" : "none";
        updateBadges(bodyId);
      };
    }
    wire("gravityEnabled", "gravityParams");
    wire("dragEnabled", "dragParams");
    wire("srpEnabled", "srpParams");

    const atmo = q(bodyId, "dragAtmosphere");
    const sw = q(bodyId, "dragSpaceWeather");
    if (atmo && sw) {
      const sync = () => { sw.style.display = atmo.value === "nrlmsis21" ? "block" : "none"; };
      atmo.onchange = sync;
      sync();
    }
  }

  async function createBodyPanel(bodyId, { isCentral, hasAtmosphere }) {
    const frags = await ensureFragments();
    const displayName = getBodyDisplayName(bodyId);
    const color = bodyColors[bodyId] || "#808080";

    const details = root.createElement("details");
    details.className = "pert-body-panel";
    details.dataset.pertBody = bodyId;
    details.style.borderLeft = `3px solid ${color}`;
    if (isCentral) details.open = true;

    const summary = root.createElement("summary");
    summary.className = "pert-body-summary";
    summary.innerHTML = [
      `<span class="pert-body-dot" style="background:${color}"></span>`,
      `<span class="pert-body-name">${displayName}</span>`,
      `<span class="pert-body-badges"></span>`,
      `<span class="pert-body-chevron"></span>`,
    ].join("");

    const content = root.createElement("div");
    content.className = "pert-body-content";
    content.innerHTML = scopeFragment(frags.gravity, bodyId);
    // SRP: always available (solar radiation applies everywhere)
    content.innerHTML += scopeFragment(frags.srp, bodyId);
    // Drag: only for bodies with an atmosphere
    if (hasAtmosphere) {
      content.innerHTML += scopeFragment(frags.drag, bodyId);
    }

    details.append(summary, content);
    return details;
  }

  // ── Public API ────────────────────────────────────────────────

  async function syncBodies(bodyIds, centralBodyId, bodyCatalog = []) {
    const container = getContainer();
    if (!container) return;

    const central = String(centralBodyId ?? "").trim();
    if (!central) {
      for (const [, entry] of panels) entry.el.remove();
      panels.clear();
      return;
    }

    const targetBodies = bodyIds.length > 0
      ? [central, ...bodyIds.filter((id) => id !== central)]
      : [central];
    const targetSet = new Set(targetBodies);

    // Remove stale panels
    for (const [bodyId, entry] of panels) {
      if (!targetSet.has(bodyId)) {
        entry.el.remove();
        panels.delete(bodyId);
      }
    }

    // Add/update panels
    for (const bodyId of targetBodies) {
      const isCentral = bodyId === central;
      const bid = String(bodyId || "").trim().toLowerCase();
      const entry = bodyCatalog.find(
        (b) => String(b.id || b.name || "").trim().toLowerCase() === bid,
      );
      const rho0 = Number(entry?.atmo_rho0);
      const hasAtmosphere = Number.isFinite(rho0) && rho0 > 0;
      const existing = panels.get(bodyId);

      if (existing) {
        // Rebuild if centrality or atmosphere status changed
        if (existing.isCentral !== isCentral || existing.hasAtmosphere !== hasAtmosphere) {
          existing.el.remove();
          panels.delete(bodyId);
        } else {
          continue;
        }
      }

      const el = await createBodyPanel(bodyId, { isCentral, hasAtmosphere });
      panels.set(bodyId, { el, isCentral, hasAtmosphere });
      container.appendChild(el);
      wireToggles(bodyId);
      updateBadges(bodyId);
    }

    // Ensure central body panel is first
    const centralPanel = panels.get(central);
    if (centralPanel && container.firstChild !== centralPanel.el) {
      container.prepend(centralPanel.el);
    }
  }

  function readBodyConfig(bodyId) {
    const config = {};

    if (q(bodyId, "gravityEnabled")?.checked) {
      const orderRaw = q(bodyId, "gravityOrder")?.value?.trim() || "";
      config.gravity = {
        enabled: true,
        model: q(bodyId, "gravityModel")?.value || "zonal",
        degree: parseInt(q(bodyId, "gravityDegree")?.value, 10) || 2,
        ...(orderRaw ? { order: parseInt(orderRaw, 10) || undefined } : {}),
        ...(q(bodyId, "gravityCoeffFile")?.value?.trim()
          ? { coeff_file: q(bodyId, "gravityCoeffFile").value.trim() }
          : {}),
      };
    }

    if (q(bodyId, "dragEnabled")?.checked) {
      const atmo = q(bodyId, "dragAtmosphere")?.value || "exponential";
      const apHist = parseOptionalCsvNumbers(q(bodyId, "dragApHistory")?.value || "");
      const wst = parseOptionalCsvNumbers(q(bodyId, "dragWeatherTimes")?.value || "");
      const f107s = parseOptionalCsvNumbers(q(bodyId, "dragF107Series")?.value || "");
      const f107as = parseOptionalCsvNumbers(q(bodyId, "dragF107aSeries")?.value || "");
      const aps = parseOptionalCsvNumbers(q(bodyId, "dragApSeriesFlat")?.value || "");

      config.drag = {
        enabled: true,
        atmosphere: atmo,
        ...(atmo === "nrlmsis21" ? {
          f107: parseFloat(q(bodyId, "dragF107")?.value ?? "150") || 150,
          f107a: parseFloat(q(bodyId, "dragF107a")?.value ?? "150") || 150,
          ap: parseFloat(q(bodyId, "dragAp")?.value ?? "4") || 4,
          ...(q(bodyId, "dragAllowFallback") ? { allow_fallback: !!q(bodyId, "dragAllowFallback").checked } : {}),
          ...(apHist ? { ap_history: apHist } : {}),
          ...(wst ? { weather_sample_times: wst } : {}),
          ...(f107s ? { f107_series: f107s } : {}),
          ...(f107as ? { f107a_series: f107as } : {}),
          ...(aps ? { ap_series_flat: aps } : {}),
        } : {}),
      };
    }

    if (q(bodyId, "srpEnabled")?.checked) {
      config.srp = {
        enabled: true,
        eclipse: q(bodyId, "srpEclipseModel")?.value || "conical",
      };
    }

    return Object.keys(config).length > 0 ? config : null;
  }

  function toPayload() {
    const result = {};
    for (const [bodyId] of panels) {
      const config = readBodyConfig(bodyId);
      if (config) result[bodyId] = config;
    }
    return Object.keys(result).length > 0 ? result : null;
  }

  return { syncBodies, toPayload };
}
