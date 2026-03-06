export const appState = {
  models: [],
  lastResult: null,
  bodyCatalog: [],
  cr3bpMode: false,
};

export function getModels() {
  return appState.models;
}

export function setModels(models) {
  appState.models = models;
  return appState.models;
}

export function getLastResult() {
  return appState.lastResult;
}

export function setLastResult(lastResult) {
  appState.lastResult = lastResult;
  return appState.lastResult;
}

export function getBodyCatalog() {
  return appState.bodyCatalog;
}

export function setBodyCatalog(bodyCatalog) {
  appState.bodyCatalog = bodyCatalog;
  return appState.bodyCatalog;
}

export function getCr3bpMode() {
  return appState.cr3bpMode;
}

export function setCr3bpMode(cr3bpMode) {
  appState.cr3bpMode = cr3bpMode;
  return appState.cr3bpMode;
}
