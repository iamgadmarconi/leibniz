/**
 * PlannerController — wraps maneuver-state to produce PlannerSpec payloads.
 */

import {
  getSpacecraft,
  getResolvedActiveSpacecraftId,
} from "../../../app/spacecraft-state.js";

export function createPlannerController({ getManeuvers }) {
  const frameToRef = { lvlh: "LVLH", rsw: "LVLH", vnb: "VNB", inertial: "J2000" };

  function serializeBurn(m) {
    const dv = Array.isArray(m.delta_v) ? m.delta_v : [0, 0, 0];
    const frameRaw = (m.frame || "inertial").toLowerCase();
    const burn = {
      delta_v: {
        dvx: Number(dv[0]) || 0,
        dvy: Number(dv[1]) || 0,
        dvz: Number(dv[2]) || 0,
        frame: frameToRef[frameRaw] || "J2000",
      },
    };
    if (m.trigger_type === "event") {
      burn.trigger = {
        condition: m.event_condition || "periapsis",
        occurrence: m.event_occurrence || 1,
        offset: m.event_offset || 0,
      };
      if (m.event_threshold != null) burn.trigger.threshold = m.event_threshold;
      if (m.event_direction && m.event_direction !== "either") burn.trigger.direction = m.event_direction;
      if (m.event_body) burn.trigger.body = m.event_body;
      if (m.event_soi_radius != null) burn.trigger.soi_radius_km = m.event_soi_radius;
    } else {
      burn.epoch_with_frame = { epoch: Number(m.epoch) || 0 };
    }
    return burn;
  }

  /** Group maneuvers by spacecraft name and return { "Name": { burns: [...] } }. */
  function toPayloadBySpacecraft() {
    const maneuverList = getManeuvers?.() ?? [];
    if (maneuverList.length === 0) return null;

    const scList = getSpacecraft();
    const nameById = Object.fromEntries(scList.map((sc) => [sc.id, sc.name]));
    const activeId = getResolvedActiveSpacecraftId();

    const grouped = {};
    for (const m of maneuverList) {
      const scId = m.spacecraft_id || activeId;
      const scName = nameById[scId] || nameById[activeId] || "Spacecraft 1";
      if (!grouped[scName]) grouped[scName] = { burns: [] };
      grouped[scName].burns.push(serializeBurn(m));
    }
    return Object.keys(grouped).length > 0 ? grouped : null;
  }

  return { toPayloadBySpacecraft };
}
