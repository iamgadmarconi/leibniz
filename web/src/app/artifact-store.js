const PAYLOAD_DB_VERSION = 1;
const PAYLOAD_STORE_NAME = "artifactPayloads";

function supportsIndexedDb() {
  return typeof indexedDB !== "undefined" && indexedDB !== null;
}

function readJsonArray(key) {
  try {
    const raw = localStorage.getItem(key);
    if (!raw) return null;
    const parsed = JSON.parse(raw);
    return Array.isArray(parsed) ? parsed : null;
  } catch {
    return null;
  }
}

function normalizeArtifactMetadata(record) {
  if (!record || typeof record !== "object") return null;
  const id = String(record.id || "").trim();
  const type = String(record.type || "").trim();
  const label = String(record.label || "").trim();
  if (!id || !type || !label) return null;
  return {
    id,
    type,
    label,
    summary: typeof record.summary === "string" ? record.summary : "",
    params: record.params && typeof record.params === "object" ? record.params : {},
    visible: Boolean(record.visible),
    createdAt: Number(record.createdAt) || Date.now(),
    hasPayload: Boolean(record.hasPayload),
  };
}

function metadataFromArtifact(item, hasPayload) {
  return normalizeArtifactMetadata({
    id: item.id,
    type: item.type,
    label: item.label,
    summary: item.summary || "",
    params: item.params || {},
    visible: Boolean(item.visible),
    createdAt: item.createdAt || Date.now(),
    hasPayload: Boolean(hasPayload),
  });
}

function openDatabase(dbName) {
  return new Promise((resolve, reject) => {
    const request = indexedDB.open(dbName, PAYLOAD_DB_VERSION);
    request.onupgradeneeded = () => {
      const db = request.result;
      if (!db.objectStoreNames.contains(PAYLOAD_STORE_NAME)) {
        db.createObjectStore(PAYLOAD_STORE_NAME, { keyPath: "id" });
      }
    };
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error || new Error(`Failed to open IndexedDB database ${dbName}`));
  });
}

function withStore(db, mode, fn) {
  return new Promise((resolve, reject) => {
    const tx = db.transaction(PAYLOAD_STORE_NAME, mode);
    const store = tx.objectStore(PAYLOAD_STORE_NAME);
    let settled = false;
    const finish = (cb) => (value) => {
      if (settled) return;
      settled = true;
      cb(value);
    };
    tx.oncomplete = finish(() => resolve(undefined));
    tx.onerror = finish(() => reject(tx.error || new Error("IndexedDB transaction failed")));
    tx.onabort = finish(() => reject(tx.error || new Error("IndexedDB transaction aborted")));
    try {
      const maybeResult = fn(store, resolve, reject);
      if (maybeResult !== undefined) resolve(maybeResult);
    } catch (error) {
      reject(error);
    }
  });
}

export function createArtifactStore({ storageKey } = {}) {
  if (!storageKey) {
    throw new Error("createArtifactStore requires storageKey");
  }

  const dbName = `${storageKey}:payloads`;
  let dbPromise = null;

  function getDb() {
    if (!supportsIndexedDb()) return Promise.resolve(null);
    if (!dbPromise) dbPromise = openDatabase(dbName);
    return dbPromise;
  }

  async function saveArtifactIndex(records) {
    const normalized = records
      .map((record) => normalizeArtifactMetadata(record))
      .filter(Boolean);
    try {
      localStorage.setItem(storageKey, JSON.stringify(normalized));
    } catch {
      // localStorage may be full or unavailable
    }
  }

  async function saveArtifactPayload(id, payload) {
    const artifactId = String(id || "").trim();
    if (!artifactId || payload == null || !supportsIndexedDb()) return;
    const db = await getDb();
    if (!db) return;
    await withStore(db, "readwrite", (store) => {
      store.put({ id: artifactId, payload, updatedAt: Date.now() });
    });
  }

  async function loadArtifactPayload(id) {
    const artifactId = String(id || "").trim();
    if (!artifactId || !supportsIndexedDb()) return null;
    const db = await getDb();
    if (!db) return null;
    return new Promise((resolve, reject) => {
      const tx = db.transaction(PAYLOAD_STORE_NAME, "readonly");
      const store = tx.objectStore(PAYLOAD_STORE_NAME);
      const request = store.get(artifactId);
      request.onsuccess = () => resolve(request.result?.payload ?? null);
      request.onerror = () => reject(request.error || new Error(`Failed to load payload for ${artifactId}`));
    });
  }

  async function deleteArtifactPayload(id) {
    const artifactId = String(id || "").trim();
    if (!artifactId || !supportsIndexedDb()) return;
    const db = await getDb();
    if (!db) return;
    await withStore(db, "readwrite", (store) => {
      store.delete(artifactId);
    });
  }

  async function loadArtifactRecords() {
    const records = readJsonArray(storageKey);
    if (!records) return [];

    const normalized = [];

    for (const record of records) {
      if (!record || typeof record !== "object") continue;
      const metadata = normalizeArtifactMetadata(record);
      if (!metadata) continue;
      normalized.push(metadata);
    }
    return normalized;
  }

  return {
    deleteArtifactPayload,
    loadArtifactPayload,
    loadArtifactRecords,
    metadataFromArtifact,
    normalizeArtifactMetadata,
    saveArtifactIndex,
    saveArtifactPayload,
  };
}
