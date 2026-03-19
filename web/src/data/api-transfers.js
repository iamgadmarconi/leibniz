import { postJson } from "./api-base.js";

export function fetchLambertTransfer(body) {
  return postJson("/transfers/lambert", body);
}

export function fetchLambertPorkchop(body) {
  return postJson("/transfers/lambert/porkchop", body);
}

export function fetchTisserandGraph(body) {
  return postJson("/transfers/tisserand", body);
}

export function fetchFlyby(body) {
  return postJson("/transfers/flyby", body);
}

export function fetchMGAEnumerate(body) {
  return postJson("/transfers/mga/enumerate", body);
}

export function fetchMGAOptimize(body) {
  return postJson("/transfers/mga/optimize", body);
}

/** Alias — MGA and MGADSM share the same optimize endpoint. */
export const fetchMGADSMOptimize = fetchMGAOptimize;

export function fetchMGAPropagate(body) {
  return postJson("/transfers/mga/propagate", body);
}
