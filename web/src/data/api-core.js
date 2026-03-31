import { postJson, postBinary, cachedGet } from "./api-base.js";
import { decodeBinaryResponse } from "./binary-envelope.js";

export function fetchModels() {
  return cachedGet("/models");
}

export function fetchBodies() {
  return cachedGet("/bodies");
}

async function binaryPost(path, body) {
  const result = await postBinary(path, body);
  if (result && result.binary) {
    return decodeBinaryResponse(result.arrayBuffer);
  }
  return result;
}

export function runSimulation(body) {
  return binaryPost("/simulate", body);
}

export function fetchEphemeris(body) {
  return binaryPost("/ephemeris", body);
}

export function fetchReframe(frameType, referenceBody, frameParams = {}) {
  return binaryPost("/reframe", {
    frame_type: frameType,
    reference_body: referenceBody,
    frame_params: frameParams,
  });
}

export function fetchGroundTracks(referenceBody) {
  return binaryPost("/ground-tracks", { reference_body: referenceBody });
}

export function fetchTerminator(referenceBody, nCurvePoints = 181) {
  return binaryPost("/terminator", {
    reference_body: referenceBody,
    n_curve_points: nCurvePoints,
  });
}

export function fetchGroundStations() {
  return cachedGet("/ground-stations");
}

export function fetchObjectivePlan(body) {
  return postJson("/objective/plan", body);
}

export function assembleWalkerConstellation(body) {
  return postJson("/constellations/assemble-walker", body);
}

export function assembleCGTConstellation(body) {
  return postJson("/constellations/assemble-cgt", body);
}
