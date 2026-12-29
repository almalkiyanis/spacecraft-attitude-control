import * as THREE from 'three';

export function createSpacecraft() {
    const spacecraft = new THREE.Group();

    // Spacecraft body.
    const bodyMaterial = new THREE.MeshStandardMaterial({
        color: 0xb0b8c4,
        metalness: 0.6,
        roughness: 0.4
    });

    const body = new THREE.Mesh(
        new THREE.BoxGeometry(0.8, 0.8, 1.0),
        bodyMaterial
    );

    spacecraft.add(body);

    // Solar panels.
    const panelMaterial = new THREE.MeshStandardMaterial({
        color: 0x173b80,
        metalness: 0.3,
        roughness: 0.5
    });

    const panelGeometry = new THREE.BoxGeometry(1.4, 0.7, 0.05);

    for (const side of [-1, 1]) {
        const panel = new THREE.Mesh(panelGeometry, panelMaterial);

        panel.position.set(side * 1.1, 0, 0);
        spacecraft.add(panel);
    }

    // Body reference frame.
    spacecraft.add(new THREE.AxesHelper(2.5));

    return spacecraft;
}