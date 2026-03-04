export function toTitleCase(name) {
  if (!name) return "";
  return name.charAt(0).toUpperCase() + name.slice(1);
}

export function parseCsvNumbers(raw) {
  return raw
    .split(",")
    .map((part) => parseFloat(part.trim()));
}

export function parseOptionalCsvNumbers(raw) {
  if (!raw || !raw.trim()) return null;
  const values = parseCsvNumbers(raw).filter((v) => Number.isFinite(v));
  return values.length > 0 ? values : null;
}

export function parseOptionalJson(raw) {
  try {
    return JSON.parse(raw);
  } catch {
    return {};
  }
}

export function parsePositiveFloat(value, label) {
  const parsed = parseFloat(value);
  if (!Number.isFinite(parsed) || parsed <= 0) {
    throw new Error(`${label} must be a positive number`);
  }
  return parsed;
}
