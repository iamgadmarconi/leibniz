const cache = new Map();

const VITE_CLIENT_TAG_RE = /<script[^>]*src="\/@vite\/client"[^>]*><\/script>\s*/gi;

function sanitize(html) {
  if (!html) return "";
  return html.replace(VITE_CLIENT_TAG_RE, "").trim();
}

export async function loadFragment(name) {
  if (cache.has(name)) return cache.get(name);
  const url = new URL(`../../../templates/fragments/${name}.html`, import.meta.url);
  const resp = await fetch(url);
  if (!resp.ok) throw new Error(`Failed to load fragment "${name}"`);
  const html = sanitize(await resp.text());
  cache.set(name, html);
  return html;
}

export async function loadFragments(...names) {
  return Promise.all(names.map(loadFragment));
}
