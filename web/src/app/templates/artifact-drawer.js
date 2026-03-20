export function renderArtifactDrawer() {
  return `
        <aside id="artifactDrawer" class="workflow-drawer artifact-drawer" aria-hidden="true">
          <div class="workflow-drawer-header">
            <span>Artifacts</span>
            <button type="button" id="artifactDrawerClose" class="workflow-drawer-close" aria-label="Close artifacts">
              &times;
            </button>
          </div>
          <div class="workflow-content">
            <div class="workflow-section">
              <div class="workflow-section-title">Artifact Library</div>
              <div class="workflow-artifact-actions">
                <button id="artifactShowAllBtn" type="button" class="subtle-btn">Show all</button>
                <button id="artifactHideAllBtn" type="button" class="subtle-btn">Hide all</button>
                <button id="artifactClearAllBtn" type="button" class="subtle-btn">Delete all</button>
              </div>
              <div id="artifactLibraryList" class="workflow-artifact-list"></div>
            </div>
          </div>
        </aside>`;
}
