import { test } from "node:test";
import assert from "node:assert/strict";

import { computeTelemetry } from "../src/lib/telemetry.js";
import { toRenderQuaternion } from "../src/lib/attitude.js";
import { sampleTrajectory } from "../src/lib/trajectory.js";

const kTol = 1e-12;
const kAngleTol = 1e-7;
const n = 0.001078007015452326;

/**
 * @param {number | null} actual
 * @param {number} expected
 * @param {number} tolerance
 */
function expectNear(actual, expected, tolerance = kTol) {
    assert.ok(
        actual !== null && Math.abs(actual - expected) <= tolerance,
        `Expected ${expected}, got ${actual}`
    );
}

/**
 * @param {number[] | null} actual
 * @param {number[]} expected
 */
function expectArrayNear(actual, expected) {
    assert.ok(actual !== null);
    assert.equal(actual.length, expected.length);

    for (let i = 0; i < expected.length; i++) {
        expectNear(actual[i], expected[i]);
    }
}

// --- Non-orbital telemetry -----------------------------------------------

test("Computes non-orbital telemetry correctly", () => {
    const sample = {
        time: 5.0,
        quaternion: toRenderQuaternion([0.5, 0.5, -0.5, 0.5]),
        omega_B: [0.003, -0.004, 0.012]
    };

    const telemetry = computeTelemetry(sample);

    expectNear(telemetry.time, 5.0);
    expectArrayNear(telemetry.q_BI, [0.5, 0.5, -0.5, 0.5]);
    expectArrayNear(telemetry.omega_B, [0.003, -0.004, 0.012]);
    expectNear(telemetry.angularSpeed, 0.013);

    assert.equal(telemetry.relativeAngle, null);
    assert.equal(telemetry.omegaRelative, null);
});

// --- Orbital telemetry ---------------------------------------------------

test("Matches initial gravity-gradient conditions", () => {
    const theta = 20 * Math.PI / 180;

    const sample = {
        time: 0,
        quaternion: toRenderQuaternion([
            Math.cos(theta / 2),
            0,
            0,
            -Math.sin(theta / 2)
        ]),
        omega_B: [0, 0, n]
    };

    const telemetry = computeTelemetry(sample, n);

    expectNear(telemetry.relativeAngle, theta, kAngleTol);
    expectArrayNear(telemetry.omegaRelative, [0, 0, 0]);
});

test("Matches synchronous orbital attitude at quarter orbit", () => {
    const sample = {
        time: Math.PI / (2 * n),
        quaternion: toRenderQuaternion([
            Math.SQRT1_2,
            0,
            0,
            -Math.SQRT1_2
        ]),
        omega_B: [0, 0, n]
    };

    const telemetry = computeTelemetry(sample, n);

    expectNear(telemetry.relativeAngle, 0, kAngleTol);
    expectArrayNear(telemetry.omegaRelative, [0, 0, 0]);
});

test("Expresses orbital angular velocity in the body frame", () => {
    const sample = {
        time: 0,
        quaternion: toRenderQuaternion([
            Math.SQRT1_2,
            -Math.SQRT1_2,
            0,
            0
        ]),
        omega_B: [0.0002, n + 0.0003, -0.0004]
    };

    const telemetry = computeTelemetry(sample, n);

    expectNear(telemetry.relativeAngle, Math.PI / 2, kAngleTol);

    expectArrayNear(
        telemetry.omegaRelative,
        [0.0002, 0.0003, -0.0004]
    );
});

test("Returns the principal RTN misalignment angle", () => {
    const theta = 200 * Math.PI / 180;

    const sample = {
        time: 0,
        quaternion: toRenderQuaternion([
            Math.cos(theta / 2),
            0,
            0,
            -Math.sin(theta / 2)
        ]),
        omega_B: [0, 0, n]
    };

    const telemetry = computeTelemetry(sample, n);

    expectNear(
        telemetry.relativeAngle,
        160 * Math.PI / 180,
        kAngleTol
    );
});

// --- Quaternion properties -----------------------------------------------

test("Physical telemetry is invariant under quaternion sign reversal", () => {
    const q_BI = [0.5, 0.5, -0.5, 0.5];

    const sample = {
        time: 120,
        quaternion: toRenderQuaternion(q_BI),
        omega_B: [0.0003, -0.0005, 0.001]
    };

    const reversedSample = {
        ...sample,
        quaternion: toRenderQuaternion(
            q_BI.map(component => -component)
        )
    };

    const telemetry = computeTelemetry(sample, n);
    const reversedTelemetry = computeTelemetry(reversedSample, n);

    assert.ok(telemetry.relativeAngle !== null);
    assert.ok(telemetry.omegaRelative !== null);

    expectNear(
        reversedTelemetry.relativeAngle,
        telemetry.relativeAngle,
        kAngleTol
    );

    expectNear(
        reversedTelemetry.angularSpeed,
        telemetry.angularSpeed
    );

    expectArrayNear(
        reversedTelemetry.omegaRelative,
        telemetry.omegaRelative
    );
});

test("Does not mutate the input trajectory sample", () => {
    const sample = {
        time: 42,
        quaternion: toRenderQuaternion([0.5, 0.5, 0.5, 0.5]),
        omega_B: [0.001, 0.002, 0.003]
    };

    const quaternionBefore = sample.quaternion.toArray();
    const omegaBefore = [...sample.omega_B];

    computeTelemetry(sample, n);

    assert.deepEqual(sample.quaternion.toArray(), quaternionBefore);
    assert.deepEqual(sample.omega_B, omegaBefore);
    assert.equal(sample.time, 42);
});

// --- Trajectory integration -----------------------------------------------

test("Computes telemetry from an interpolated trajectory sample", () => {
    const trajectory = [
        {
            time: 0,
            q_BI: [1, 0, 0, 0],
            omega_B: [0, 0, 0.2]
        },
        {
            time: 2,
            q_BI: [Math.SQRT1_2, 0, 0, -Math.SQRT1_2],
            omega_B: [0, 0, 0.6]
        }
    ];

    const sample = sampleTrajectory(trajectory, 1);
    const meanMotion = Math.PI / 8;

    const telemetry = computeTelemetry(sample, meanMotion);

    expectNear(telemetry.time, 1);
    expectNear(telemetry.angularSpeed, 0.4);
    expectNear(telemetry.relativeAngle, Math.PI / 8, kAngleTol);

    expectArrayNear(telemetry.q_BI, [
        Math.cos(Math.PI / 8),
        0,
        0,
        -Math.sin(Math.PI / 8)
    ]);

    expectArrayNear(
        telemetry.omegaRelative,
        [0, 0, 0.4 - meanMotion]
    );
});