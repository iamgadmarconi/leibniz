import { request, postJson, cachedGet } from "./api-base.js";

export function fetchModels() {
  return cachedGet("/models");
}

export function fetchBodies() {
  return cachedGet("/bodies");
}

export function runSimulation(body) {
  return postJson("/simulate", body);
}

export function fetchEphemeris(body) {
  return postJson("/ephemeris", body);
}

export function fetchReframe(frameType, referenceBody, frameParams = {}) {
  return postJson("/reframe", {
    frame_type: frameType,
    reference_body: referenceBody,
    frame_params: frameParams,
  });
}

export function fetchGroundStations() {
  return cachedGet("/ground-stations");
}

export function fetchObjectivePlan(body) {
  return postJson("/objective/plan", body);
}
