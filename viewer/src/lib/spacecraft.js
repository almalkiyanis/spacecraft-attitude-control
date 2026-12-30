import * as THREE from 'three';

/**
 * Creates the spacecraft model and its body reference frame.
 *
 * @returns {THREE.Group}
 */
export function createSpacecraft() {

    const spacecraft = new THREE.Group();

    const metal = new THREE.MeshStandardMaterial({
        color: 0xb8c5d0,
        metalness: 0.55,
        roughness: 0.4
    });
    const gold = new THREE.MeshPhysicalMaterial({
        color: 0xd6a741,
        metalness: 0.95,
        roughness: 0.28,
        clearcoat: 0.2,
        clearcoatRoughness: 0.25
    });

    const dark = new THREE.MeshStandardMaterial({
        color: 0x202832,
        metalness: 0.3,
        roughness: 0.6
    });

    /**
     * Creates a box mesh attached to the spacecraft.
     *
     * @param {number} w - Width along X.
     * @param {number} h - Height along Y.
     * @param {number} d - Depth along Z.
     * @param {THREE.Material} material - Mesh material.
     * @param {number} x - Position along X.
     * @param {number} y - Position along Y.
     * @param {number} z - Position along Z.
     * @returns {THREE.Mesh}
     */
    function addBox(w, h, d, material, x, y, z) {
        const mesh = new THREE.Mesh(
            new THREE.BoxGeometry(w, h, d),
            material
        );

        mesh.position.set(x, y, z);
        spacecraft.add(mesh);

        return mesh;
    }

    // Main spacecraft bus
    addBox(0.76, 0.76, 0.94, metal, 0, 0, 0);

    // Golden thermal insulation
    for (const side of [-1, 1]) {
        addBox(0.73, 0.02, 0.82, gold, 0, side * 0.38, 0);
        addBox(0.02, 0.73, 0.82, gold, side * 0.38, 0, 0);
    }

    // Structural end plates
    for (const side of [-1, 1]) {
        addBox(0.83, 0.83, 0.07, metal, 0, 0, side * 0.48);
    }

    // Corner rails
    for (const x of [-0.37, 0.37]) {
        for (const y of [-0.37, 0.37]) {
            addBox(0.055, 0.055, 1.02, metal, x, y, 0);
        }
    }

    // Solar panel supports and frames
    for (const side of [-1, 1]) {
        addBox(0.16, 0.12, 0.12, metal, side * 0.45, 0, 0);
        addBox(1.38, 0.68, 0.045, dark, side * 1.18, 0, 0);

        for (const edge of [-1, 1]) {
            addBox(
                1.38, 0.025, 0.055,
                metal, side * 1.18, edge * 0.33, 0
            );

            addBox(
                0.025, 0.68, 0.055,
                metal, side * 1.18 + edge * 0.68, 0, 0
            );
        }
    }

    // Individual photovoltaic cells
    const cellGeometry = new THREE.BoxGeometry(
        0.205, 0.192, 0.008
    );

    const cellMaterial = new THREE.MeshStandardMaterial({
        color: 0xffffff,
        metalness: 0.35,
        roughness: 0.3
    });

    const cells = new THREE.InstancedMesh(
        cellGeometry,
        cellMaterial,
        2 * 2 * 6 * 3
    );

    const dummy = new THREE.Object3D();

    let index = 0;

    for (const side of [-1, 1]) {
        for (const face of [-1, 1]) {
            for (let col = 0; col < 6; col++) {
                for (let row = 0; row < 3; row++) {

                    dummy.position.set(
                        side * 1.18 + (col - 2.5) * 0.217,
                        (row - 1) * 0.207,
                        face * 0.029
                    );

                    dummy.updateMatrix();

                    cells.setMatrixAt(index, dummy.matrix);

                    cells.setColorAt(
                        index,
                        new THREE.Color(
                            (row + col) % 2 === 0
                                ? 0x163970
                                : 0x1c4b8c
                        )
                    );

                    index++;
                }
            }
        }
    }

    cells.instanceMatrix.needsUpdate = true;
    if (cells.instanceColor !== null) {
        cells.instanceColor.needsUpdate = true;
    }

    spacecraft.add(cells);

    // Communication dish
    const dishProfile = [];

    for (let i = 0; i <= 20; i++) {
        const radius = 0.24 * i / 20;

        dishProfile.push(
            new THREE.Vector2(
                radius,
                1.6 * radius * radius
            )
        );
    }

    const dish = new THREE.Mesh(
        new THREE.LatheGeometry(dishProfile, 32),
        new THREE.MeshStandardMaterial({
            color: 0xe0e5eb,
            metalness: 0.5,
            roughness: 0.35,
            side: THREE.DoubleSide
        })
    );

    dish.rotation.x = Math.PI / 2;
    dish.position.z = 0.58;

    spacecraft.add(dish);

    // Antenna feed
    addBox(0.08, 0.08, 0.18, gold, 0, 0, 0.68);

    // External sensor housings
    addBox(0.15, 0.15, 0.1, dark, 0.27, 0.27, 0.55);
    addBox(0.15, 0.15, 0.1, dark, -0.27, 0.27, 0.55);

    // Body reference frame
    const bodyAxes = new THREE.AxesHelper(2.5);

    bodyAxes.name = "body-frame-axes";
    bodyAxes.setColors(0xf87171, 0x4ade80, 0x60a5fa);

    spacecraft.add(bodyAxes);

    return spacecraft;
}