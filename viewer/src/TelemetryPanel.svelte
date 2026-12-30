<script>
    import { EARTH_RADIUS_M } from "./lib/orbit.js";
    /**
     * @type {{
     *     telemetry: Telemetry | null,
     *     orbit: {radiusM: number, meanMotion: number} | null
     * }}
     */
    let { telemetry, orbit } = $props();

    let orbitalPeriod = $derived(
        orbit ? 2 * Math.PI / orbit.meanMotion : null
    );

    const axes = ["X", "Y", "Z"];
    const colors = ["#f87171", "#4ade80", "#60a5fa"];
    const RAD_TO_DEG = 180 / Math.PI;
</script>

{#if telemetry}
    <aside class="telemetry-panel">

        <header>
            <span class="eyebrow">SPACECRAFT TELEMETRY</span>
            <h2>PATATA-1</h2>
        </header>

        {#if orbit && orbitalPeriod !== null}
            <section>
                <h3>Orbital parameters</h3>

                <div class="measurement">
                    <span>Radius</span>
                    <span>{(orbit.radiusM / 1000).toFixed(2)} km</span>
                </div>

                <div class="measurement">
                    <span>Altitude</span>
                    <span>
                        {((orbit.radiusM - EARTH_RADIUS_M) / 1000).toFixed(2)} km
                    </span>
                </div>

                <div class="measurement">
                    <span>Period</span>
                    <span>{(orbitalPeriod / 60).toFixed(2)} min</span>
                </div>

                <div class="measurement">
                    <span>Revolutions</span>
                    <span>{(telemetry.time / orbitalPeriod).toFixed(3)}</span>
                </div>
            </section>
        {/if}

        <section>
            <h3>Attitude quaternion · B/I</h3>

            {#each telemetry.q_BI as component, i}
                <div class="measurement">
                    <span>q{i}</span>
                    <span>{component.toFixed(5)}</span>
                </div>
            {/each}
        </section>

        <section>
            <h3>Angular velocity · Body</h3>

            {#each telemetry.omega_B as omega, i}
                <div class="measurement">
                    <span style:color={colors[i]}>
                        ω{axes[i]}
                    </span>

                    <span>
                        {(omega * 1000).toFixed(4)} mrad/s
                    </span>
                </div>
            {/each}

            <div class="measurement total">
                <span>Magnitude</span>
                <span>
                    {(telemetry.angularSpeed * 1000).toFixed(4)} mrad/s
                </span>
            </div>
        </section>

        {#if telemetry.relativeAngle !== null}
            <section>
                <h3>RTN misalignment</h3>

                <div class="angle">
                    {(telemetry.relativeAngle * RAD_TO_DEG).toFixed(2)}°
                </div>
            </section>
        {/if}

        {#if telemetry.omegaRelative !== null}
            <section>
                <h3>Relative angular velocity · Body</h3>

                {#each telemetry.omegaRelative as omega, i}
                    <div class="measurement">
                        <span style:color={colors[i]}>
                            ω{axes[i]}
                        </span>

                        <span>
                            {(omega * 1000).toFixed(4)} mrad/s
                        </span>
                    </div>
                {/each}
            </section>
        {/if}

    </aside>
{/if}

<style>
    .telemetry-panel {
        position: absolute;
        top: 20px;
        right: 20px;
        z-index: 10;

        width: 280px;
        max-width: calc(100vw - 72px);
        max-height: calc(100dvh - 100px);
        box-sizing: border-box;
        width: 322px;
        overflow-y: auto;
        scrollbar-width: thin;
        scrollbar-color: #334155 transparent;
        overflow-y: auto;
        padding: 20px;

        background: rgba(12, 20, 32, 0.88);
        backdrop-filter: blur(12px);
        border: 1px solid #29394b;
        border-radius: 12px;

        color: #e2e8f0;
        font-family: system-ui, sans-serif;
        font-variant-numeric: tabular-nums;
    }

    .eyebrow {
        font-size: 10px;
        letter-spacing: 2px;
        color: #94a3b8;
    }

    h2 {
        margin: 6px 0 0;
        font-size: 22px;
        letter-spacing: 2px;
    }

    section {
        margin-top: 14px;
        padding-top: 12px;
        border-top: 1px solid #29394b;
    }

    h3 {
        margin: 0 0 8px;
        font-size: 11px;
        font-weight: 500;
        text-transform: uppercase;
        color: #94a3b8;
        letter-spacing: 0.8px;
    }

    .measurement {
        display: flex;
        justify-content: space-between;
        gap: 12px;
        padding: 3px 0;
        font-size: 13px;
        font-family: monospace;
    }

    .total {
        margin-top: 8px;
        color: #94a3b8;
    }

    .angle {
        font-family: monospace;
        font-size: 32px;
        color: #fbbf24;
    }
</style>