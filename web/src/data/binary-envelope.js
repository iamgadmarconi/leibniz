/**
 * Leibniz Binary Envelope (LBE) decoder.
 *
 * Wire format:
 *   [4 bytes]  header_length (uint32, little-endian)
 *   [N bytes]  JSON header  (UTF-8)
 *   [rest]     packed Float64 arrays
 *
 * The JSON header contains an "arrays" object mapping names to
 * { offset, shape } descriptors.  Array names use dotted paths to
 * indicate where they were extracted from in the original response:
 *
 *   "body_ephemeris"       → top-level numpy array
 *   "states.0", "states.1" → list of numpy arrays (index in list)
 *   "bodies.sun"           → dict of numpy arrays (dict key)
 *
 * Usage:
 *   const buf = await response.arrayBuffer();
 *   const data = decodeBinaryResponse(buf);
 *   // data has the same shape as the JSON response, with Float64Arrays
 *   // wrapped into nested JS arrays for backward compatibility.
 */

export const LBE_CONTENT_TYPE = "application/x-leibniz-binary";

/**
 * Decode an LBE ArrayBuffer into a reconstructed response object.
 *
 * Binary arrays are converted to nested JS arrays matching the shape
 * the JSON path would have produced (e.g. a [2000, 6] array becomes
 * a 2000-element array of 6-element arrays).
 *
 * @param {ArrayBuffer} buffer
 * @returns {object} Reconstructed response with the same shape as JSON.
 */
export function decodeBinaryResponse(buffer) {
  const view = new DataView(buffer);
  const headerLen = view.getUint32(0, true);
  const headerBytes = new Uint8Array(buffer, 4, headerLen);
  const header = JSON.parse(new TextDecoder().decode(headerBytes));
  const binaryOffset = 4 + headerLen;
  const arrays = header.arrays || {};

  // Build a map of name → wrapped JS array.
  const resolved = {};
  for (const [name, desc] of Object.entries(arrays)) {
    const byteOff = binaryOffset + desc.offset;
    const totalLen = desc.shape.reduce((a, b) => a * b, 1);
    const f64 = new Float64Array(buffer, byteOff, totalLen);
    resolved[name] = wrapArray(f64, desc.shape);
  }

  // Reconstruct the original dict by injecting resolved arrays back
  // into the header at their dotted-path locations.
  const result = { ...header };
  delete result.arrays;

  for (const [name, value] of Object.entries(resolved)) {
    setPath(result, name, value);
  }

  return result;
}

/**
 * Low-level decoder: returns header + getArray accessor.
 * Use decodeBinaryResponse() for automatic reconstruction instead.
 */
export function decodeBinaryEnvelope(buffer) {
  const view = new DataView(buffer);
  const headerLen = view.getUint32(0, true);
  const headerBytes = new Uint8Array(buffer, 4, headerLen);
  const header = JSON.parse(new TextDecoder().decode(headerBytes));
  const binaryOffset = 4 + headerLen;
  const arrays = header.arrays || {};

  function getArray(name) {
    const desc = arrays[name];
    if (!desc) throw new Error(`LBE: unknown array "${name}"`);
    const byteOffset = binaryOffset + desc.offset;
    const length = desc.shape.reduce((a, b) => a * b, 1);
    return new Float64Array(buffer, byteOffset, length);
  }

  return { header, getArray };
}

// ---------------------------------------------------------------------------
// Path-based injection
// ---------------------------------------------------------------------------

/**
 * Set a value at a dotted path in a nested object/array structure.
 * Creates intermediate objects/arrays as needed.
 * E.g. setPath(obj, "trajectories.0.states", value)
 */
function setPath(root, path, value) {
  const parts = path.split(".");
  let target = root;
  for (let i = 0; i < parts.length - 1; i++) {
    const p = parts[i];
    const idx = parseInt(p, 10);
    const key = isNaN(idx) ? p : idx;
    if (target[key] == null) {
      // Peek ahead to decide whether to create an array or object.
      const next = parts[i + 1];
      target[key] = /^\d+$/.test(next) ? [] : {};
    }
    target = target[key];
  }
  const last = parts[parts.length - 1];
  const lastIdx = parseInt(last, 10);
  target[isNaN(lastIdx) ? last : lastIdx] = value;
}

// ---------------------------------------------------------------------------
// Array wrapping — convert flat Float64Array to nested JS arrays
// ---------------------------------------------------------------------------

/**
 * Wrap a Float64Array into nested JS arrays based on its shape.
 *
 * - shape [N]       → Array of N numbers
 * - shape [N, M]    → Array of N arrays of M numbers
 * - shape [A, N, M] → Array of A arrays of N arrays of M numbers
 */
function wrapArray(f64, shape) {
  if (shape.length === 1) {
    return Array.from(f64);
  }
  if (shape.length === 2) {
    return wrapStrideN(f64, shape[0], shape[1]);
  }
  if (shape.length === 3) {
    const [a, n, m] = shape;
    const stride = n * m;
    const result = new Array(a);
    for (let i = 0; i < a; i++) {
      result[i] = wrapStrideN(f64.subarray(i * stride, (i + 1) * stride), n, m);
    }
    return result;
  }
  // Fallback: return flat array
  return Array.from(f64);
}

function wrapStrideN(f64, nRows, nCols) {
  const arr = new Array(nRows);
  for (let i = 0; i < nRows; i++) {
    const o = i * nCols;
    const row = new Array(nCols);
    for (let j = 0; j < nCols; j++) row[j] = f64[o + j];
    arr[i] = row;
  }
  return arr;
}
