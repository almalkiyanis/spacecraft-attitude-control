import { test } from "node:test";
import assert from "node:assert/strict";
import * as THREE from "three";

import { toRenderQuaternion } from "../src/lib/attitude.js";

const kTol = 1e-12;

function expectNear(actual, expected) {
    assert.ok(
        Math.abs(actual - expected) < kTol,
        `Expected ${expected}, got ${actual}`
    );
}

// --- Quaternion conversion -----------------------------------------------

test("Converts identity quaternion", () => {
    const q = toRenderQuaternion([1, 0, 0, 0]);

    expectNear(q.length(), 1);
    expectNear(q.x, 0);
    expectNear(q.y, 0);
    expectNear(q.z, 0);
    expectNear(q.w, 1);
});

test("Converts passive quaternion to active rotation", () => {
    const s = Math.SQRT1_2;
    const q = toRenderQuaternion([s, 0, 0, -s]);

    const vector = new THREE.Vector3(1, 0, 0);
    vector.applyQuaternion(q);

    expectNear(q.length(), 1);
    expectNear(vector.x, 0);
    expectNear(vector.y, 1);
    expectNear(vector.z, 0);
});