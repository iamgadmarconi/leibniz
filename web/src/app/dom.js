export function getRequiredElement(id, root = document) {
  const element = root.getElementById(id);
  if (!element) {
    throw new Error(`Missing required element #${id}`);
  }
  return element;
}

export function setEpochInputToNow(root = document) {
  const epochInput = root.getElementById("epochInput");
  if (epochInput) {
    epochInput.value = new Date().toISOString().slice(0, 19);
  }
}

/**
 * Resolve a set of DOM elements by id from a root.
 * @param {Document|Element} root
 * @param {{ required?: string[], optional?: string[] }} spec
 * @returns {Record<string, HTMLElement|null>}
 */
export function resolveDomElements(root, { required = [], optional = [] } = {}) {
  const els = {};
  for (const id of required) {
    const el = root.getElementById(id);
    if (!el) throw new Error(`Missing required element #${id}`);
    els[id] = el;
  }
  for (const id of optional) {
    els[id] = root.getElementById(id);
  }
  return els;
}
