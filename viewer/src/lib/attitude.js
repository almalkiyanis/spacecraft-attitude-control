import * as THREE from 'three';

/**
 * @param {number[]} q_BI
 */
export function toRenderQuaternion(q_BI) {
    const [q0, q1, q2, q3] = q_BI;

    return new THREE.Quaternion(-q1, -q2, -q3, q0);
}