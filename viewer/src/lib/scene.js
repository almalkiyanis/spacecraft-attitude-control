import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

/**
 * @param {HTMLElement} container
 * @param {(timeMs: number) => void} onFrame
 */
export function createScene(container, onFrame = () => {}) {
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0b1018);

    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 100);
    camera.position.set(4, 3, 2.5);
    camera.up.set(0, 0, 1);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));

    const pmremGenerator = new THREE.PMREMGenerator(renderer);

    const room = new RoomEnvironment();
    const environmentMap = pmremGenerator.fromScene(room, 0.04);

    scene.environment = environmentMap.texture;
    scene.environmentIntensity = 0.8;

    room.dispose();
    pmremGenerator.dispose();

    container.appendChild(renderer.domElement);

    // Camera controls.
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;

    // Lighting.
    scene.add(new THREE.AmbientLight(0xffffff, 1.0));

    const sunlight = new THREE.DirectionalLight(0xffffff, 2.5);
    sunlight.position.set(5, 3, 4);
    scene.add(sunlight);


    function resize() {
        const width = container.clientWidth;
        const height = container.clientHeight;

        if (width === 0 || height === 0) return;

        renderer.setSize(width, height);
        camera.aspect = width / height;
        camera.updateProjectionMatrix();
    }

    const observer = new ResizeObserver(resize);
    observer.observe(container);
    resize();

    renderer.setAnimationLoop((timeMs) => {
        onFrame(timeMs);

        controls.update();
        renderer.render(scene, camera);
    });

    function dispose() {
        renderer.setAnimationLoop(null);
        observer.disconnect();
        controls.dispose();
        renderer.dispose();
        renderer.domElement.remove();
        environmentMap.dispose();
    }

    return { scene, camera, renderer, controls, dispose };
}