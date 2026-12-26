import { useEffect, useState, type ReactNode } from 'react';
import type { CameraMode, Connection, FrameTimings } from './dewRender';
import { viewLink } from './shareLink';
import {
  CONTROL_RANGES,
  UP_AXES,
  diagonal,
  type Diagnostics,
  type RendererState,
  type ViewControls,
} from './usePointCloudRenderer';

function Slider({
  label,
  title,
  value,
  min,
  max,
  step,
  logarithmic = false,
  onChange,
  text,
}: {
  label: string;
  title?: string;
  value: number;
  min: number;
  max: number;
  step?: number;
  logarithmic?: boolean;
  onChange: (v: number) => void;
  text: string;
}) {
  const ratio = max / min;
  return (
    <label className="ctl" title={title}>
      <span className="ctl__label">
        {label}
        <b>{text}</b>
      </span>
      <input
        type="range"
        min={logarithmic ? 0 : min}
        max={logarithmic ? 1 : max}
        step={logarithmic ? 0.001 : step}
        value={logarithmic ? Math.log(value / min) / Math.log(ratio) : value}
        onChange={(e) => {
          const at = e.currentTarget.valueAsNumber;
          onChange(logarithmic ? min * Math.pow(ratio, at) : at);
        }}
      />
    </label>
  );
}

function Checkbox({
  label,
  title,
  checked,
  onChange,
}: {
  label: string;
  title?: string;
  checked: boolean;
  onChange: (on: boolean) => void;
}) {
  return (
    <label className="ctl ctl--check" title={title}>
      <input type="checkbox" checked={checked} onChange={(e) => onChange(e.currentTarget.checked)} />
      <span>{label}</span>
    </label>
  );
}

function Stat({ label, title, children }: { label: string; title?: string; children: ReactNode }) {
  return (
    <div className="ctl__stat" title={title}>
      <span>{label}</span>
      <b>{children}</b>
    </div>
  );
}

const significant = (x: number, digits: number) => String(Number(x.toPrecision(digits)));
const fmtVec = (v: [number, number, number]) => `[${v.map((x) => significant(x, 5)).join(', ')}]`;
const fmtMb = (bytes: number) => `${(bytes / (1024 * 1024)).toFixed(1)} MB`;

function timingLines(t: FrameTimings, transitions: boolean): string {
  const rows: [string, string | number][] = [
    ['Frames', `${t.framesPerSecond} a second`],
    ['Total', `${t.total.toFixed(2)} ms`],
    ['Tree Walk', `${t.treeWalk.toFixed(2)} ms`],
    ['Reconciliation', `${t.reconciliation.toFixed(2)} ms`],
    ['GPU Upload', `${t.upload.toFixed(2)} ms`],
    ['Refine', `${t.refine.toFixed(2)} ms`],
    ['Frontier I/O', `${t.frontier.toFixed(2)} ms`],
    ['Draw Emission', `${t.draw.toFixed(2)} ms`],
    ['Eviction', `${t.eviction.toFixed(2)} ms`],
    ['Walker Nodes', t.walkerNodes],
    ['Walker Points', `${(t.walkerPoints / 1e6).toFixed(2)} M`],
    ['Trees Pending', t.treesPending],
    ['Registry Nodes', t.registryNodes],
    ['Active Set', t.activeSet],
    ['Nodes Drawn', t.nodesDrawn],
    ['IO In-Flight', t.ioInFlight],
  ];
  if (transitions) {
    rows.push(['Transitioning', t.transitioning], ['Evicted', t.evicted], ['Reconcile Dest', t.reconcileDestroyed]);
  }
  return rows.map(([name, value]) => `${`${name}:`.padEnd(17)}${value}`).join('\n');
}

const MODES: { mode: CameraMode; name: string; hint: string }[] = [
  {
    mode: 'orbit',
    name: 'Orbit',
    hint: 'Drag to orbit, right-drag to pan, ctrl+right to pan on the ground, shift+right to dolly, scroll to zoom. One finger orbits, two pinch to zoom and drag to pan.',
  },
  {
    mode: 'map',
    name: 'Map',
    hint: 'Drag to move the terrain under the pointer, right-drag to turn and tilt, scroll to go to what is under the pointer. Shift+scroll, or Q and E, to lower and raise the plane; double-click a point to put it there. WASD or the arrow keys to move. One finger moves, two pinch to zoom and twist to turn.',
  },
  {
    mode: 'fps',
    name: 'FPS',
    hint: 'Drag to look around, ctrl+drag to roll, WASD or the arrow keys to move, Q and E to go down and up.',
  },
];

function LinkToView({ renderer, connection }: { renderer: RendererState; connection: Connection }) {
  const [made, setMade] = useState<{ url: string; copied: boolean; withoutConnection: boolean } | null>(null);
  const make = async () => {
    const camera = renderer.getView();
    const page = window.location.origin + window.location.pathname;
    const link = viewLink(page, connection, renderer.controls, renderer.activeAttribute, camera);
    const copied = await navigator.clipboard?.writeText(link.url).then(
      () => true,
      () => false,
    );
    setMade({ ...link, copied: copied ?? false });
  };
  return (
    <>
      <div className="controls__buttons">
        <button type="button" className="btn btn--ghost" onClick={renderer.resetView}>
          Reset view
        </button>
        <button type="button" className="btn btn--ghost" title="A link that opens this dataset with this view and these settings." onClick={make}>
          Copy link
        </button>
      </div>
      {made && (
        <>
          <input
            className="controls__link"
            type="text"
            readOnly
            aria-label="Link to this view"
            value={made.url}
            onFocus={(e) => e.currentTarget.select()}
          />
          <p className="controls__hint">
            {made.copied ? 'Copied the link to this view.' : 'The browser did not allow copying. Copy the link from the field.'}
            {made.withoutConnection &&
              ' The connection string holds keys, so the link leaves it out: whoever opens it enters their own.'}
          </p>
        </>
      )}
    </>
  );
}

/** The live view controls, the same ones the desktop app has. Lives in the sidebar. */
export function Controls({ renderer, connection }: { renderer: RendererState; connection: Connection }) {
  const { controls, setControl, getDiagnostics, picking, setPicking, aabb } = renderer;
  const [showTimings, setShowTimings] = useState(false);
  const [stats, setStats] = useState<Diagnostics | null>(null);
  useEffect(() => {
    const id = window.setInterval(() => setStats(getDiagnostics()), 200);
    return () => window.clearInterval(id);
  }, [getDiagnostics]);

  const slide = (key: { [K in keyof ViewControls]: ViewControls[K] extends number ? K : never }[keyof ViewControls]) => ({
    value: controls[key],
    onChange: (v: number) => setControl(key, v),
  });
  const check = (key: { [K in keyof ViewControls]: ViewControls[K] extends boolean ? K : never }[keyof ViewControls]) => ({
    checked: controls[key],
    onChange: (on: boolean) => setControl(key, on),
  });
  const across = aabb ? Math.max(diagonal(aabb), 1e-6) : 1;
  const plane = stats?.orbitPlane;

  return (
    <div className="controls">
      <section className="controls__section">
        <h2>Camera</h2>
        <span className="ctl__label">Mode</span>
        <div className="controls__buttons" role="group" aria-label="Mode">
          {MODES.map(({ mode, name }) => (
            <button
              key={mode}
              type="button"
              className={controls.mode === mode ? 'btn' : 'btn btn--ghost'}
              aria-pressed={controls.mode === mode}
              onClick={() => setControl('mode', mode)}
            >
              {name}
            </button>
          ))}
        </div>
        <label className="ctl">
          <span className="ctl__label">Up axis</span>
          <select value={controls.upAxis} onChange={(e) => setControl('upAxis', Number(e.target.value))}>
            {UP_AXES.map((name, i) => (
              <option key={name} value={i}>
                {name}
              </option>
            ))}
          </select>
        </label>
        <LinkToView renderer={renderer} connection={connection} />
        {controls.mode === 'map' && (
          <>
            <span className="ctl__label">Plane height: {plane ? plane.height.toFixed(2) : ''}</span>
            <div className="controls__buttons">
              <button type="button" className="btn btn--ghost" onClick={() => renderer.raisePlane(-1)}>
                Lower
              </button>
              <button type="button" className="btn btn--ghost" onClick={() => renderer.raisePlane(1)}>
                Raise
              </button>
            </div>
          </>
        )}
        {controls.mode !== 'fps' && <Checkbox label="Camera plane" {...check('showPlane')} />}
        {controls.mode !== 'fps' && controls.showPlane && (
          <>
            <div className="controls__buttons">
              <button
                type="button"
                className={picking ? 'btn btn--ghost' : 'btn'}
                disabled={!controls.renderPoints}
                onClick={() => setPicking(!picking)}
              >
                {picking ? 'Cancel' : 'Select area'}
              </button>
              <button type="button" className="btn btn--ghost" onClick={renderer.levelPlane}>
                Level
              </button>
              <button type="button" className="btn btn--ghost" onClick={renderer.flipPlane}>
                Flip
              </button>
            </div>
            <Checkbox label="Sky follows the plane" {...check('skyFollowsPlane')} />
            {picking ? (
              <p className="controls__hint">Drag a rectangle over the points to orbit in their average plane.</p>
            ) : (
              plane?.error && <p className="controls__error">{plane.error}</p>
            )}
            {plane && (
              <p className="controls__hint">
                Tilt: {plane.tilt.toFixed(2)} degrees
                {plane.points > 0 && (
                  <>
                    <br />
                    Points: {plane.points}, {significant(plane.spread, 3)} off it (RMS)
                  </>
                )}
              </p>
            )}
          </>
        )}
        <p className="controls__hint">
          {MODES.find(({ mode }) => mode === controls.mode)?.hint}
        </p>
      </section>

      <section className="controls__section">
        <h2>Appearance</h2>
        <Checkbox label="Render points" {...check('renderPoints')} />
        <label className="ctl">
          <span className="ctl__label">Attribute</span>
          <select value={renderer.activeAttribute ?? ''} onChange={(e) => renderer.setActiveAttribute(e.target.value)}>
            {renderer.attributes.map((name) => (
              <option key={name} value={name}>
                {name}
              </option>
            ))}
          </select>
        </label>
        <Slider
          label="Point world size"
          {...slide('pointSize')}
          min={CONTROL_RANGES.pointSize[0]}
          max={CONTROL_RANGES.pointSize[1]}
          logarithmic
          text={controls.pointSize.toFixed(4)}
        />
        <Slider
          label="Gap fill"
          {...slide('gapFill')}
          min={CONTROL_RANGES.gapFill[0]}
          max={CONTROL_RANGES.gapFill[1]}
          step={0.05}
          text={controls.gapFill.toFixed(2)}
        />
      </section>

      <section className="controls__section">
        <h2>Detail</h2>
        <Slider
          label="Screen fraction threshold"
          title="Which nodes stream in (how deep the octree is walked). Lower = finer detail, but more IO and GPU memory."
          {...slide('pixelErrorThreshold')}
          min={CONTROL_RANGES.pixelErrorThreshold[0]}
          max={CONTROL_RANGES.pixelErrorThreshold[1]}
          logarithmic
          text={controls.pixelErrorThreshold.toFixed(2)}
        />
        <Slider
          label="Render density (px)"
          title="On-screen spacing between drawn points within a node. Lower = denser. Thins what is drawn only: no extra streaming or GPU memory."
          {...slide('renderDensityPx')}
          min={CONTROL_RANGES.renderDensityPx[0]}
          max={CONTROL_RANGES.renderDensityPx[1]}
          step={0.1}
          text={controls.renderDensityPx.toFixed(1)}
        />
        <Checkbox
          label="Limit point spacing"
          title="Draw no more than about one point per this far, in the dataset's units: for scans that overlap."
          {...check('limitSpacing')}
        />
        {controls.limitSpacing && (
          <Slider
            label="Least spacing"
            {...slide('minPointSpacing')}
            min={across / 50000}
            max={across / 50}
            logarithmic
            text={significant(stats?.pointSpacing ?? controls.minPointSpacing, 4)}
          />
        )}
      </section>

      <section className="controls__section">
        <h2>Streaming</h2>
        <Slider
          label="GPU memory budget (MB)"
          {...slide('gpuMemoryBudgetMb')}
          min={64}
          max={2048}
          step={32}
          text={`${controls.gpuMemoryBudgetMb}`}
        />
        <Slider
          label="CPU memory budget (MB)"
          title="Total CPU (wasm-heap) budget for streaming: read cache + decode backlog + virtual residents. Note: once the heap-pressure brake has latched (see Stats), raising this needs a page reload — the wasm heap never shrinks."
          {...slide('memoryBudgetMb')}
          min={128}
          max={1024}
          step={64}
          text={`${controls.memoryBudgetMb}`}
        />
        <Slider
          label="Upload per frame (MB)"
          title="Per-frame GPU upload budget. Higher = refinement converges faster after a camera move (matters most on slow networks)."
          {...slide('uploadBudgetMb')}
          min={1}
          max={64}
          step={1}
          text={`${controls.uploadBudgetMb}`}
        />
        <Slider
          label="Max in-flight IO"
          title="Maximum concurrent tile requests. Higher = faster convergence on high-latency (S3) connections."
          {...slide('maxInFlightIo')}
          min={8}
          max={256}
          step={8}
          text={`${controls.maxInFlightIo}`}
        />
      </section>

      <section className="controls__section">
        <h2>Scene</h2>
        <Slider
          label="Ground height"
          title="Where the ground grid is: from below all of the data to above all of it, along the way the sky is up."
          {...slide('groundHeight')}
          min={CONTROL_RANGES.groundHeight[0]}
          max={CONTROL_RANGES.groundHeight[1]}
          step={0.01}
          text={`${Math.round(controls.groundHeight * 100)} % up the data`}
        />
        <Checkbox
          label="Virtual subnodes"
          title="Render-time balanced LOD for sparse 'spanning' leaves (near+far in one octree node). Off = those leaves fall back to their full-resolution monolith. Toggle to A/B compare on one view."
          {...check('enableVirtualSubtrees')}
        />
        <Checkbox label="Show bounding boxes" {...check('showBoundingBoxes')} />
        <Checkbox
          label="Debug transitions"
          title="Log level-of-detail transitions to the browser console."
          {...check('debugTransitions')}
        />
      </section>

      <section className="controls__section">
        <h2>Stats</h2>
        <Stat label="Points rendered">{renderer.pointsRendered.toLocaleString()}</Stat>
        {aabb && (
          <div className="ctl__stat ctl__stat--bounds">
            <span>Bounds</span>
            <b>
              {fmtVec(aabb.min)} to {fmtVec(aabb.max)}
            </b>
          </div>
        )}
        {stats && (
          <>
            <Stat label="Promoted leaves">{stats.virtual.promoted.toLocaleString()}</Stat>
            <Stat label="Virtual nodes drawn">{stats.virtual.nodesDrawn.toLocaleString()}</Stat>
            <Stat label="Virtual GPU">{fmtMb(stats.virtual.gpuBytes)}</Stat>
            <Stat label="Resident CPU">{fmtMb(stats.virtual.residentCpuBytes)}</Stat>
            <Stat label="Backlog" title="Estimated CPU bytes held by in-flight + decoded-awaiting-upload nodes last frame.">
              {fmtMb(stats.memory.backlogBytes)}
            </Stat>
            <Stat label="Read cache" title="Compressed read-cache occupancy.">
              {fmtMb(stats.memory.readCacheBytes)}
            </Stat>
            {stats.memory.heapMax > 0 && (
              <Stat label="Heap" title="Current wasm heap vs its link-time ceiling. The heap never shrinks within a page load.">
                {fmtMb(stats.memory.heapBytes)} / {fmtMb(stats.memory.heapMax)}
              </Stat>
            )}
            {stats.memory.brakeLevel > 0 && (
              <Stat
                label="Brake"
                title="Heap-pressure brake: IO and cache caps are tightened to keep the heap under its ceiling. Latches until reload."
              >
                {stats.memory.brakeLevel >= 2 ? 'critical' : 'high'}
              </Stat>
            )}
          </>
        )}
        <Checkbox label="Frame timings" checked={showTimings} onChange={setShowTimings} />
        {showTimings && stats && <pre className="controls__timings">{timingLines(stats.timings, controls.debugTransitions)}</pre>}
      </section>
    </div>
  );
}
