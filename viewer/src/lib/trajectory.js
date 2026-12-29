import { Value } from "three/examples/jsm/inspector/ui/Values.js";
import { toRenderQuaternion } from "./attitude.js";
import { mx_worley_distance } from "three/src/nodes/materialx/MaterialXNoise.js";

/**
 * @param {string} csvText
 */

export function parseTrajectory(csvText) {

    //  Split by newline and drop first element
    const lines = csvText.trim().split(/\r?\n/).slice(1);

    // Initialize empty array of structures
    const trajectory = [];

    // Array filling algorithm
    for (const line of lines) {
        if (!line.trim()) continue;

        const [time, q0, q1, q2, q3, wx, wy, wz] =
            line.split(',').map(Number);

        trajectory.push({
            time: time,
            q_BI: [q0, q1, q2, q3],
            omega_B: [wx, wy, wz]
        });
    }
    return trajectory;
}

/**
 * @param {string} url
 */

export async function loadTrajectory(url) {
    const response = await fetch(url);

    if(!response.ok) {
        throw new Error("Failed to load trajectory.");
    }

    const csvText = await response.text();

    return parseTrajectory(csvText);
}

/**
 * @param {{time: number, q_BI: number[], omega_B: number[]}[]} trajectory
 * @param {number} time
 */
export function sampleTrajectory(trajectory, time) {
    let low = 0;
    let high = trajectory.length - 1;

    if(trajectory.length < 2) {
        throw new Error("Trajectory requires at least two samples for interpolation.") 
    }

    if (!Number.isFinite(time) || !(trajectory[low].time <= time && time <= trajectory[high].time)) {
        throw new Error("Invalid interpolation time.") 
    }

    while (high - low > 1) {
        const mid = low + Math.floor((high - low) / 2);

        if (trajectory[mid].time <= time) {
            low = mid;
        } else {
            high = mid;
        }
    }

    const i = low;

    const t_i = trajectory[i].time;
    const t_next = trajectory[i + 1].time;

    const q_i = toRenderQuaternion(trajectory[i].q_BI);
    const q_next = toRenderQuaternion(trajectory[i + 1].q_BI);

    const omega_i = trajectory[i].omega_B;
    const omega_next = trajectory[i + 1].omega_B;

    const alpha = (time - t_i) / (t_next - t_i);

    const q = q_i.clone().slerp(q_next, alpha);

    
    const omega = omega_i.map((w_i, k) => (1-alpha) * w_i + alpha * omega_next[k])

    return {
        time: time,
        quaternion: q,
        omega_B: omega
    }
}

