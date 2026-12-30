import * as THREE from 'three';

const METERS_PER_UNIT = 1e6;
export const EARTH_RADIUS_M = 6.371e6;

/**
 * @param {number} radiusM;
 * @param {number} meanMotion;
 */

export function createOrbitalEnvironment(radiusM, meanMotion) {

    const group = new THREE.Group();

    const earthRadius = EARTH_RADIUS_M / METERS_PER_UNIT;
    const orbitRadius = radiusM / METERS_PER_UNIT;

    // Earth
    
    const earthTexture = new THREE.TextureLoader().load(
    "/textures/earth_day_8k.jpg"
    );

    earthTexture.colorSpace = THREE.SRGBColorSpace;

    const earth = new THREE.Mesh(
        new THREE.SphereGeometry(earthRadius, 64, 64),
        new THREE.MeshStandardMaterial({
            map: earthTexture,
            roughness: 0.85
        })
    );

    earth.rotation.x = Math.PI / 2;

    group.add(earth);

    // Earth Clouds
    const cloudTexture = new THREE.TextureLoader().load(
        "/textures/earth_clouds.jpg"
    );

    const clouds = new THREE.Mesh(
        new THREE.SphereGeometry(
            earthRadius + 0.012, 64, 64
        ),
        new THREE.MeshStandardMaterial({
            color: 0xffffff,
            alphaMap: cloudTexture,
            transparent: true,
            opacity: 0.75,
            depthWrite: false
        })
    );

    clouds.rotation.x = Math.PI / 2;

    group.add(clouds);

    // Atmosphere
    const atmosphereMaterial = new THREE.ShaderMaterial({
        transparent: true,
        depthWrite: false,
        blending: THREE.AdditiveBlending,

        vertexShader: `
            varying vec3 vNormal;
            varying vec3 vViewPosition;

            void main() {
                vec4 viewPosition =
                    modelViewMatrix * vec4(position, 1.0);

                vNormal = normalize(normalMatrix * normal);
                vViewPosition = -viewPosition.xyz;

                gl_Position = projectionMatrix * viewPosition;
            }
        `,

        fragmentShader: `
            varying vec3 vNormal;
            varying vec3 vViewPosition;

            void main() {
                float alignment = clamp(
                    dot(normalize(vNormal),
                        normalize(vViewPosition)),
                    0.0, 1.0
                );

                float rim = pow(1.0 - alignment, 3.0);

                gl_FragColor = vec4(
                    0.24, 0.55, 1.0, rim * 0.65
                );
            }
        `
    });

    const atmosphere = new THREE.Mesh(
        new THREE.SphereGeometry(
            earthRadius + 0.055, 64, 64
        ),
        atmosphereMaterial
    );

    group.add(atmosphere);

    // Orbital trajectory
    const points = [];

    for (let i = 0; i < 256; i++) {
        const theta = 2 * Math.PI * i / 256;

        points.push(new THREE.Vector3(
            orbitRadius * Math.cos(theta),
            orbitRadius * Math.sin(theta),
            0
        ));
    }

    const orbitLine = new THREE.LineLoop(
        new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineBasicMaterial({
            color: 0x94a3b8
        })
    );

    group.add(orbitLine);

    // Moving orbital reference frame
    const rtnFrame = new THREE.Group();

    const rtnAxes = new THREE.AxesHelper(0.7);

    rtnAxes.name = "rtn-frame-axes";
    rtnAxes.setColors(0xffb347, 0x00d9ff, 0xc084fc);

    rtnFrame.add(rtnAxes);
    group.add(rtnFrame);

    /**
     * @param {number} time  
     */
    function update(time) {
        const theta = meanMotion * time;

        rtnFrame.position.set(
            orbitRadius * Math.cos(theta),
            orbitRadius * Math.sin(theta),
            0
        );

        rtnFrame.rotation.z = theta;

        return rtnFrame.position;
    }

    update(0);

    return { group, update };

}