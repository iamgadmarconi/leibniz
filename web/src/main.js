import { renderAppShell } from "./app/app-shell.js";
import { initApp } from "./app/bootstrap.js";

async function main() {
  await renderAppShell(document);
  await initApp();
}

void main();
