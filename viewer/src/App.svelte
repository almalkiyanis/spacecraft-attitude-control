<script>
    import { onMount } from 'svelte';
    import { createScene } from './lib/scene.js';

    import { createSpacecraft } from './lib/spacecraft.js';
    import { toRenderQuaternion } from "./lib/attitude.js";
    import { loadTrajectory, sampleTrajectory } from "./lib/trajectory.js";

    let container;
    let playing = $state(true);
    let simulationTime = $state(0.0);
    let duration = $state(0.0);

    onMount(() => {

        /** @type {Awaited<ReturnType<typeof loadTrajectory>> | null} */
            let trajectory = null;

        /** @type {number | null} */
            let previousTimeMs = null;

        console.log("Viewer mounted");

        const spacecraft = createSpacecraft();

        const view = createScene(container, (timeMs) => {
            if (trajectory === null) return;

            if (previousTimeMs === null) {
                previousTimeMs = timeMs;
            }

            const dt = (timeMs - previousTimeMs) / 1000;

            previousTimeMs = timeMs;

            if (playing) {
                simulationTime = Math.min(
                    simulationTime + dt,
                    trajectory[trajectory.length - 1].time
                );
                if (simulationTime >= duration) {
                    playing = false;
                }
            }

            const sample = sampleTrajectory(trajectory, simulationTime);

            spacecraft.quaternion.copy(sample.quaternion);
        });

        view.scene.add(spacecraft);

        loadTrajectory("/data/angular_velocity_damping.csv")
            .then((data) => {
                trajectory = data;
                duration = data[data.length - 1].time;
            })
            .catch((error) => {
                console.error(error);
            });

        return view.dispose;
    });
</script>

<div class="viewport" bind:this={container}></div>

<div class="playback-controls">
    <button onclick={() => {
        if (!playing && simulationTime >= duration) {
            simulationTime = 0.0;
        }
        
        playing = !playing;
    }}>
        {playing ? "Pause" : "Play"}
    </button>

    <button onclick={() => {
        simulationTime = 0.0;
        playing = false;
    }}>
        Reset
    </button>

    <span>Time: {simulationTime.toFixed(2)} / {duration.toFixed(2)} s</span>

    <input
        type="range"
        min="0"
        max={duration}
        step="0.001"
        bind:value={simulationTime}
        oninput={() => playing = false}
        aria-label="Simulation time"
    />
</div>


<style>
    :global(body) {
        margin: 0;
    }

    .viewport {
        width: 100vw;
        height: 100vh;
        overflow: hidden;
    }

    .playback-controls {
        position: fixed;
        bottom: 24px;
        left: 0;
        right: 0;

        display: flex;
        justify-content: center;
        align-items: center;
        gap: 12px;

        color: white;
        z-index: 10;
    }
</style>