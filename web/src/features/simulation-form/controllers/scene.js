/**
 * SceneController — owns ephemeris render options and ground station toggles.
 * Maps to RenderConfig + SceneConfig on the server.
 */

export function createSceneController({ root }) {
  const el = (id) => root.getElementById(id) || root.querySelector(`[data-role="${id}"]`);

  const elements = {
    renderAsteroids: () => el("renderAsteroids"),
    renderComets: () => el("renderComets"),
    includeAsteroidPhysics: () => el("includeAsteroidPhysics"),
    includeCometPhysics: () => el("includeCometPhysics"),
    groundStationsEnabled: () => el("groundStationsEnabled"),
  };

  function toPayload(isNbody) {
    const asteroidOk = !!isNbody;
    return {
      render: {
        asteroids: asteroidOk && !!elements.renderAsteroids()?.checked,
        comets: asteroidOk && !!elements.renderComets()?.checked,
      },
      scene: {
        include_asteroid_physics: asteroidOk && !!elements.includeAsteroidPhysics()?.checked,
        include_comet_physics: asteroidOk && !!elements.includeCometPhysics()?.checked,
      },
    };
  }

  function getState() {
    return {
      renderAsteroids: !!elements.renderAsteroids()?.checked,
      renderComets: !!elements.renderComets()?.checked,
      includeAsteroidPhysics: !!elements.includeAsteroidPhysics()?.checked,
      includeCometPhysics: !!elements.includeCometPhysics()?.checked,
      groundStationsEnabled: !!elements.groundStationsEnabled()?.checked,
    };
  }

  return { toPayload, getState };
}
