import { renderAppShell } from "./app/app-shell.js";
import { initApp } from "./app/bootstrap.js";
import { createLoadingScreenController } from "./app/loading-screen.js";

async function main() {
  await renderAppShell(document);
  const loading = createLoadingScreenController(document);
  try {
    await initApp({ loading });
    await loading.finish();
  } catch (error) {
    console.error("Failed to initialize app:", error);
    loading.fail(
      "Startup failed",
      error instanceof Error ? error.message : "Unexpected error during initialization.",
    );
  }
}

void main();
