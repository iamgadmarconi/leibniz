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
