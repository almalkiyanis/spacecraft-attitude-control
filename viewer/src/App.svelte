<script>
    import * as THREE from 'three';
    import { onMount } from 'svelte';
    import { createScene } from './lib/scene.js';
    import { createSpacecraft } from './lib/spacecraft.js';
    import { loadTrajectory, sampleTrajectory } from './lib/trajectory.js';
    import { scenarios } from './lib/scenarios.js';
    import { createOrbitalEnvironment } from './lib/orbit.js';
    import { computeTelemetry } from "./lib/telemetry.js";
    import TelemetryPanel from "./TelemetryPanel.svelte";

    let container;
    let trajectory = null;
    let previousTimeMs = null;
    let requestId = 0;

    let playing = $state(false);
    let simulationTime = $state(0.0);
    let duration = $state(0.0);
    let followSpacecraft = $state(false);
    let showBodyFrame = $state(true);
    let showRtnFrame = $state(true);

    /** @type {ReturnType<typeof computeTelemetry> | null} */
    let telemetry = $state(null);

    const radiusM = 7.0e6;
    const meanMotion = 0.001078007015452326;

    let selectedScenario = $state(scenarios[0].id);

    const orbitInfo = {
        radiusM,
        meanMotion
    };

    let isOrbitalScenario = $derived(
        scenarios.find(s => s.id === selectedScenario)?.orbital === true
    );

    let playbackSpeed = $state(1);
    let loading = $state(false);
    let loadError = $state("");

    const playbackSpeeds = [1, 5, 10, 30, 60, 100, 300, 600, 1000];




    async function changeScenario(id) {
        const scenario = scenarios.find(s => s.id === id);

        if (!scenario) return;

        const currentRequest = ++requestId;

        selectedScenario = id;
        playing = false;
        followSpacecraft = false;
        simulationTime = 0;
        duration = 0;
        trajectory = null;
        previousTimeMs = null;
        playbackSpeed = scenario.defaultSpeed;
        telemetry = null;

        loading = true;
        loadError = "";

        try {
            const data = await loadTrajectory(scenario.url);

            if (currentRequest !== requestId) return;

            if (data.length < 2) {
                throw new Error("Insufficient trajectory samples.");
            }

            trajectory = data;
            duration = data[data.length - 1].time;

        } catch (error) {
            if (currentRequest === requestId) {
                loadError = error.message;
            }
        } finally {
            if (currentRequest === requestId) {
                loading = false;
            }
        }
    }

    onMount(() => {
        const spacecraft = createSpacecraft();

        const orbitalEnvironment =
            createOrbitalEnvironment(radiusM, meanMotion);

        const bodyAxes = spacecraft.getObjectByName(
            "body-frame-axes"
        );
        
        const rtnAxes = orbitalEnvironment.group.getObjectByName(
            "rtn-frame-axes"
        );

        let orbitalMode = null;

        let followWasActive = false;
        let previousFollowTime = 0;

        const orbitalNormal = new THREE.Vector3(0, 0, 1);

        const view = createScene(container, (timeMs) => {

            const scenario = scenarios.find(
                s => s.id === selectedScenario
            );

            const showOrbit = scenario?.orbital === true;

            if (bodyAxes) {
                bodyAxes.visible = showBodyFrame;
            }

            if (rtnAxes) {
                rtnAxes.visible = showOrbit && showRtnFrame;
            }

            // Update camera and scene when switching modes.
            if (showOrbit !== orbitalMode) {
                orbitalMode = showOrbit;
                followWasActive = false;
                view.controls.enablePan = true;
                view.controls.minDistance = 0;

                orbitalEnvironment.group.visible = showOrbit;

                spacecraft.scale.setScalar(
                    showOrbit ? 0.12 : 1.0
                );

                spacecraft.position.set(0, 0, 0);

                if (showOrbit) {
                    view.camera.position.set(16, -18, 13);
                } else {
                    view.camera.position.set(4, 3, 2.5);
                }

                view.controls.target.set(0, 0, 0);
                view.controls.update();
            }

            spacecraft.visible = trajectory !== null;

            if (trajectory === null) return;

            if (previousTimeMs === null) {
                previousTimeMs = timeMs;
            }

            const dt = (timeMs - previousTimeMs) / 1000;

            previousTimeMs = timeMs;

            if (playing) {
                simulationTime = Math.min(
                    simulationTime + dt * playbackSpeed,
                    duration
                );

                if (simulationTime >= duration) {
                    playing = false;
                }
            }

            const sample = sampleTrajectory(
                trajectory, simulationTime
            );

            telemetry = computeTelemetry(
                sample,
                showOrbit ? meanMotion : null
            );

            spacecraft.quaternion.copy(sample.quaternion);

            // Orbital translation
            if (showOrbit) {
                spacecraft.position.copy(
                    orbitalEnvironment.update(simulationTime)
                );

                if (followSpacecraft) {

                    if (!followWasActive) {
                        // Initial camera offset in the RTN frame.
                        const offset = new THREE.Vector3(1.6, 0.7, 0.8);

                        offset.applyAxisAngle(
                            orbitalNormal,
                            meanMotion * simulationTime
                        );

                        view.camera.position
                            .copy(spacecraft.position)
                            .add(offset);

                        view.controls.enablePan = false;
                        view.controls.minDistance = 0.5;

                    } else {
                        // Preserve the user's camera angle and zoom.
                        const offset = view.camera.position.clone()
                            .sub(view.controls.target);

                        const deltaTheta = meanMotion *
                            (simulationTime - previousFollowTime);

                        offset.applyAxisAngle(
                            orbitalNormal, deltaTheta
                        );

                        view.camera.position
                            .copy(spacecraft.position)
                            .add(offset);
                    }

                    view.controls.target.copy(spacecraft.position);

                    previousFollowTime = simulationTime;
                    followWasActive = true;

                } else if (followWasActive) {

                    view.camera.position.set(16, -18, 13);
                    view.controls.target.set(0, 0, 0);

                    view.controls.enablePan = true;
                    view.controls.minDistance = 0;

                    followWasActive = false;
                }
            }
        });

        view.scene.add(orbitalEnvironment.group);
        view.scene.add(spacecraft);

        changeScenario(selectedScenario);

        return () => {
            ++requestId;
            view.dispose();
        };
    });
</script>

<div class="viewport" bind:this={container}></div>

<TelemetryPanel
    {telemetry}
    orbit={isOrbitalScenario ? orbitInfo : null}
/>

<aside class="frame-controls">
    <h3>Reference frames</h3>

    <label>
        <input type="checkbox" bind:checked={showBodyFrame} />
        Body
    </label>

    <div class="axis-legend">
        <span style="color: #f87171">● X</span>
        <span style="color: #4ade80">● Y</span>
        <span style="color: #60a5fa">● Z</span>
    </div>

    {#if scenarios.find(s => s.id === selectedScenario)?.orbital}
        <label>
            <input type="checkbox" bind:checked={showRtnFrame} />
            RTN
        </label>

        <div class="axis-legend">
            <span style="color: #ffb347">● R</span>
            <span style="color: #00d9ff">● T</span>
            <span style="color: #c084fc">● N</span>
        </div>
    {/if}
</aside>

<div class="playback-controls">
    <select
        class="scenario-select"
        bind:value={selectedScenario}
        onchange={(event) =>
            changeScenario(event.currentTarget.value)}
        aria-label="Simulation scenario"
    >
        {#each scenarios as scenario}
            <option value={scenario.id}>
                {scenario.label}
            </option>
        {/each}
    </select>

    <select
        class="speed-select"
        bind:value={playbackSpeed}
        aria-label="Playback speed"
    >
        {#each playbackSpeeds as speed}
            <option value={speed}>×{speed}</option>
        {/each}
    </select>

    {#if loading}
        <span>Loading trajectory...</span>
    {:else if loadError}
        <span>{loadError}</span>
    {/if}
    <button
    class="play-button" 
    disabled={loading || duration === 0}
    onclick={() => {
        if (!playing && simulationTime >= duration) {
            simulationTime = 0.0;
        }
        
        playing = !playing;
    }}>
        {playing ? "Pause" : "Play"}
    </button>

    <button 
    disabled={loading || duration === 0}
    onclick={() => {
        simulationTime = 0.0;
        playing = false;
    }}>
        Reset
    </button>

    <button
        class:active={followSpacecraft}
        disabled={!scenarios.find(s => s.id === selectedScenario)?.orbital}
        onclick={() => followSpacecraft = !followSpacecraft}
    >
        {followSpacecraft ? "Orbital view" : "Follow satellite"}
    </button>

    <span class="time-display">
        Time: {simulationTime.toFixed(2)} / {duration.toFixed(2)} 
    </span>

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

    /* 3D viewport */

    .viewport {
        width: 100vw;
        height: 100vh;
        overflow: hidden;
    }

    /* Reference frames panel */

    .frame-controls {
        position: absolute;
        bottom: 20px;
        left: 20px;
        z-index: 10;

        display: grid;
        grid-template-columns: auto auto;
        align-items: center;
        gap: 8px 14px;

        padding: 12px 14px;

        background: rgba(12, 20, 32, 0.88);
        backdrop-filter: blur(12px);
        border: 1px solid #29394b;
        border-radius: 10px;

        color: #e2e8f0;
        font-family: system-ui, sans-serif;
        font-size: 12px;
    }

    .frame-controls h3 {
        grid-column: 1 / -1;
        margin: 0 0 2px;

        color: #94a3b8;
        font-size: 10px;
        font-weight: 500;
        text-transform: uppercase;
        letter-spacing: 1px;
    }

    .frame-controls label {
        display: flex;
        align-items: center;
        gap: 6px;
        cursor: pointer;
        white-space: nowrap;
    }

    .frame-controls input {
        margin: 0;
        accent-color: #60a5fa;
    }

    .axis-legend {
        display: flex;
        gap: 10px;
        font-family: monospace;
        font-size: 11px;
        white-space: nowrap;
    }

    @media (max-width: 1500px) {
        .frame-controls {
            bottom: 96px;
        }
    }

    /* Playback controls container */

    .playback-controls {
        position: absolute;
        bottom: 20px;
        left: 50%;
        transform: translateX(-50%);
        z-index: 20;

        display: flex;
        align-items: center;
        justify-content: center;
        flex-wrap: wrap;
        gap: 10px;

        width: max-content;
        max-width: calc(100vw - 40px);
        box-sizing: border-box;
        padding: 12px 16px;

        background: rgba(12, 20, 32, 0.92);
        backdrop-filter: blur(12px);
        border: 1px solid #29394b;
        border-radius: 12px;

        color: #e2e8f0;
        color-scheme: dark;
        font-family: system-ui, sans-serif;
        font-size: 13px;
    }

    /* Buttons and selectors */

    .playback-controls button,
    .playback-controls select {
        height: 36px;
        box-sizing: border-box;
        padding: 0 12px;

        background: var(--control-bg, #172231);
        border: 1px solid var(--control-border, #334155);
        border-radius: 6px;

        color: var(--control-color, #e2e8f0);
        font-family: inherit;
        font-size: 13px;

        cursor: pointer;
        transition:
            background 150ms,
            border-color 150ms,
            color 150ms;
    }

    .playback-controls button:hover:not(:disabled),
    .playback-controls select:hover:not(:disabled) {
        background: var(--control-hover-bg, #243449);
        border-color: var(--control-hover-border, #64748b);
    }

    .playback-controls button:disabled,
    .playback-controls select:disabled {
        opacity: 0.35;
        cursor: not-allowed;
    }

    .playback-controls button:focus-visible,
    .playback-controls select:focus-visible {
        outline: 2px solid #60a5fa;
        outline-offset: 3px;
    }

    /* Play / Pause button */

    .playback-controls button.play-button {
        --control-bg: #2563eb;
        --control-border: #3b82f6;
        --control-color: #ffffff;
        --control-hover-bg: #3b82f6;
        --control-hover-border: #60a5fa;

        min-width: 84px;
        font-weight: 600;
    }

    /* Active satellite tracking button */

    .playback-controls button.active {
        --control-bg: #123b32;
        --control-border: #34d399;
        --control-color: #6ee7b7;
        --control-hover-bg: #175347;
        --control-hover-border: #6ee7b7;
    }

    /* Scenario and speed selectors */

    .scenario-select {
        max-width: 280px;
    }

    .speed-select {
        min-width: 76px;
        font-variant-numeric: tabular-nums;
    }

    /* Simulation time */

    .time-display {
        color: #94a3b8;
        font-family: monospace;
        font-variant-numeric: tabular-nums;
        white-space: nowrap;
    }

    /* Timeline slider */

    .playback-controls input[type="range"] {
        width: 180px;
        accent-color: #60a5fa;
        cursor: pointer;
    }

    .playback-controls input[type="range"]:disabled {
        opacity: 0.35;
        cursor: not-allowed;
    }
</style>