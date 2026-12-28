/**
 * Resolve a public asset path relative to Vite's configured base URL (`./` for GitHub Pages
 * subpath safety, `/` during dev, `./` fallback in Node verification scripts).
 */
export function assetUrl(path: string): string {
  const metaEnv = (import.meta as unknown as { env?: { BASE_URL?: string } }).env;
  const rawBase = metaEnv?.BASE_URL ?? './';
  const base = rawBase.endsWith('/') ? rawBase : `${rawBase}/`;
  const clean = path.replace(/^\/+/, '');
  return `${base}${clean}`;
}
