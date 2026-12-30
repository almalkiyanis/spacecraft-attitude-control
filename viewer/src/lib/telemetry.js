import * as THREE from 'three';

/**
 * Computes attitude telemetry from a sampled trajectory.
 *
 * @param {{
 *   time: number,
 *   quaternion: THREE.Quaternion,
 *   omega_B: number[]
 * }} sample
 * @param {number | null} meanMotion
 */
export function computeTelemetry(sample, meanMotion = null) {

    const q_IB = sample.quaternion;

    const telemetry = {
        time: sample.time,

        q_BI: [
            q_IB.w,
            -q_IB.x,
            -q_IB.y,
            -q_IB.z
        ],

        omega_B: sample.omega_B,

        angularSpeed: Math.hypot(...sample.omega_B),

        relativeAngle: /** @type {number | null} */ (null),

        omegaRelative: /** @type {number[] | null} */ (null)
    };

    if (meanMotion !== null) {

        const q_IO = new THREE.Quaternion()
            .setFromAxisAngle(
                new THREE.Vector3(0, 0, 1),
                meanMotion * sample.time
            );

        // Principal attitude error relative to RTN.
        telemetry.relativeAngle = q_IB.angleTo(q_IO);

        // Orbital angular velocity expressed in B.
        const omegaOrbital_B = new THREE.Vector3(
            0, 0, meanMotion
        ).applyQuaternion(q_IB.clone().invert());

        telemetry.omegaRelative = sample.omega_B.map(
            (w, i) => w - omegaOrbital_B.getComponent(i)
        );
    }

    return telemetry;
}