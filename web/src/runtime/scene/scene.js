import { EquirectangularReflectionMapping, HemisphereLight, PerspectiveCamera, PointLight, Scene, SRGBColorSpace, TextureLoader, WebGLRenderer } from "three";

const SKY_TEXTURE_PATH = "/assets/sun/stars_milky_way.jpg";
const textureLoader = new TextureLoader();
let skyTexture = null;
let skyTexturePromise = null;

function configureSkyTexture(texture) {
  if (!texture) return null;
  texture.colorSpace = SRGBColorSpace;
  texture.mapping = EquirectangularReflectionMapping;
  return texture;
}

export function preloadSceneBackground() {
  if (skyTexture) return Promise.resolve(skyTexture);
  if (!skyTexturePromise) {
    skyTexturePromise = textureLoader.loadAsync(SKY_TEXTURE_PATH)
      .then((texture) => {
        skyTexture = configureSkyTexture(texture);
        return skyTexture;
      })
      .catch(() => null)
      .finally(() => {
        if (!skyTexture) skyTexturePromise = null;
      });
  }
  return skyTexturePromise;
}

export function createScene(canvas) {
  const renderer = new WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setSize(canvas.clientWidth, canvas.clientHeight);

  const scene = new Scene();
  if (skyTexture) {
    scene.background = skyTexture;
  } else {
    void preloadSceneBackground().then((texture) => {
      if (texture) {
        scene.background = texture;
      }
    });
  }

  const hemiLight = new HemisphereLight(0x4466aa, 0x222222, 0.3);
  scene.add(hemiLight);

  const sunLight = new PointLight(0xfff8e7, 3, 0, 0);
  sunLight.position.set(0, 0, 0);
  scene.add(sunLight);

  const camera = new PerspectiveCamera(
    50,
    canvas.clientWidth / canvas.clientHeight,
    0.0001,
    200000,
  );
  camera.position.set(300, 200, 300);
  camera.lookAt(0, 0, 0);

  return { renderer, scene, camera, sunLight };
}

export function resizeRenderer(renderer, camera, container) {
  const width = container.clientWidth;
  const height = container.clientHeight;
  if (renderer.domElement.width !== width || renderer.domElement.height !== height) {
    renderer.setSize(width, height);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
  }
}

