import { test } from "node:test";
import assert from "node:assert/strict";

import {
    parseTrajectory,
    sampleTrajectory
} from "../src/lib/trajectory.js";

const kTol = 1e-12;

function expectNear(actual, expected) {
    assert.ok(
        Math.abs(actual - expected) < kTol,
        `Expected ${expected}, got ${actual}`
    );
}

function expectArrayNear(actual, expected) {
    assert.equal(actual.length, expected.length);

    for (let i = 0; i < expected.length; i++) {
        expectNear(actual[i], expected[i]);
    }
}

const trajectory = [
    {
        time: 0,
        q_BI: [1, 0, 0, 0],
        omega_B: [0, 0, 1]
    },
    {
        time: 1,
        q_BI: [Math.SQRT1_2, 0, 0, -Math.SQRT1_2],
        omega_B: [0, 0, 3]
    }
];

// --- CSV parsing ---------------------------------------------------------

test("Parses trajectory CSV correctly", () => {
    const csv = [
        "time_s,q0,q1,q2,q3,omega_B_x,omega_B_y,omega_B_z",
        "0,1,0,0,0,0.5,-0.8,1.2",
        "0.1,0.5,0.5,0.5,0.5,0.4,-0.7,1.1"
    ].join("\n");

    const result = parseTrajectory(csv);

    assert.equal(result.length, 2);

    assert.equal(result[0].time, 0);
    assert.deepEqual(result[0].q_BI, [1, 0, 0, 0]);
    assert.deepEqual(result[0].omega_B, [0.5, -0.8, 1.2]);

    assert.equal(result[1].time, 0.1);
    assert.deepEqual(result[1].q_BI, [0.5, 0.5, 0.5, 0.5]);
    assert.deepEqual(result[1].omega_B, [0.4, -0.7, 1.1]);
});

// --- Trajectory interpolation --------------------------------------------

test("Interpolates attitude and angular velocity", () => {
    const sample = sampleTrajectory(trajectory, 0.5);

    expectNear(sample.time, 0.5);
    expectNear(sample.quaternion.length(), 1);

    expectArrayNear(sample.quaternion.toArray(), [
        0,
        0,
        Math.sin(Math.PI / 8),
        Math.cos(Math.PI / 8)
    ]);

    expectArrayNear(sample.omega_B, [0, 0, 2]);
});

test("Finds correct interval using binary search", () => {
    const samples = [
        { time: 0, q_BI: [1, 0, 0, 0], omega_B: [0, 0, 0] },
        { time: 0.5, q_BI: [1, 0, 0, 0], omega_B: [10, 20, 30] },
        { time: 2, q_BI: [1, 0, 0, 0], omega_B: [2, 4, 6] },
        { time: 5, q_BI: [1, 0, 0, 0], omega_B: [8, 16, 24] },
        { time: 9, q_BI: [1, 0, 0, 0], omega_B: [100, 0, 0] }
    ];

    const sample = sampleTrajectory(samples, 3.5);

    expectNear(sample.time, 3.5);
    expectArrayNear(sample.omega_B, [5, 10, 15]);
});

test("Preserves trajectory endpoints", () => {
    const first = sampleTrajectory(trajectory, 0);
    const last = sampleTrajectory(trajectory, 1);

    expectNear(first.time, 0);
    expectNear(last.time, 1);

    expectArrayNear(first.quaternion.toArray(), [0, 0, 0, 1]);

    expectArrayNear(last.quaternion.toArray(), [
        0,
        0,
        Math.SQRT1_2,
        Math.SQRT1_2
    ]);

    expectArrayNear(first.omega_B, [0, 0, 1]);
    expectArrayNear(last.omega_B, [0, 0, 3]);
});

// --- Input validation ----------------------------------------------------

test("Rejects invalid interpolation times", () => {
    const invalidTimes = [
        -0.1,
        1.1,
        NaN,
        Infinity,
        -Infinity
    ];

    for (const time of invalidTimes) {
        assert.throws(
            () => sampleTrajectory(trajectory, time),
            /Invalid interpolation time/
        );
    }
});

test("Rejects insufficient trajectory samples", () => {
    assert.throws(
        () => sampleTrajectory([], 0),
        /at least two samples/
    );

    assert.throws(
        () => sampleTrajectory([trajectory[0]], 0),
        /at least two samples/
    );
});