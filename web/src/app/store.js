/**
 * Minimal reactive store — shared subscription pattern for app state modules.
 */
export function createStore(initialState) {
  let state = typeof initialState === "function" ? initialState() : initialState;
  const listeners = new Set();
  const notify = () => { for (const cb of listeners) cb(state); };
  return {
    getState: () => state,
    setState: (updater) => {
      state = typeof updater === "function" ? updater(state)
        : (Array.isArray(updater) || typeof updater !== "object" || updater === null) ? updater
        : { ...state, ...updater };
      notify();
    },
    subscribe: (cb) => { listeners.add(cb); return () => listeners.delete(cb); },
  };
}
