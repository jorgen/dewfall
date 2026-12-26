import { useCallback, useEffect, useRef, useState, type RefObject } from 'react';
import {
  loadDewRender,
  type Aabb,
  type CameraMode,
  type CameraView,
  type Connection,
  type FrameTimings,
  type MemoryStats,
  type OrbitPlane,
  type Renderer,
} from './dewRender';
import { installDecodeWorkerPool } from './decodeWorkerPool';
import { detectDeviceProfile } from './deviceProfile';
import type { LinkedView } from './shareLink';

// Device-class defaults (mobile gets smaller CPU/IO budgets; desktop keeps the historical values).
// Evaluated once — the profile also sizes the decode-worker pool below.
const DEVICE_PROFILE = detectDeviceProfile();

// Install the off-main-thread decode pool iff its wasm module was built and copied to public/. Probing the
// artifact keeps it a safe opt-in: a render-only build (no dew_decode_worker.mjs) transparently falls back
// to inline decode. Runs at most once; the wasm data source reads globalThis.__dewDecodePool on create.
let decodePoolProbe: Promise<void> | null = null;
function ensureDecodeWorkerPool(): Promise<void> {
  if (!decodePoolProbe) {
    decodePoolProbe = (async () => {
      try {
        const url = new URL('dew_decode_worker.mjs', document.baseURI).href;
        const res = await fetch(url, { method: 'HEAD' });
        if (res.ok) {
          // Each worker owns an independent wasm heap, so mobile runs fewer of them (device profile).
          installDecodeWorkerPool(DEVICE_PROFILE.decodeWorkers, DEVICE_PROFILE.decodeHeapMb);
          console.info(`[dew] off-main-thread decode enabled (${DEVICE_PROFILE.decodeWorkers} workers)`);
        } else {
          console.info('[dew] decode worker module absent — using inline decode');
        }
      } catch {
        console.info('[dew] decode worker probe failed — using inline decode');
      }
    })();
  }
  return decodePoolProbe;
}

/** DOM id of the canvas the renderer draws into (used as the Emscripten WebGL context selector). */
export const CANVAS_ID = 'dew-canvas';

export type RendererStatus = 'idle' | 'connecting' | 'ready' | 'error';

/** The up axes, in the order Renderer.setUpAxis counts them. */
export const UP_AXES = ['+X', '-X', '+Y', '-Y', '+Z', '-Z'];

/** Live view controls, the same ones the desktop app has. */
export interface ViewControls {
  /** What a drag does: orbit a point, move over the plane, or look around. */
  mode: CameraMode;
  /** Index into UP_AXES. */
  upAxis: number;
  /** Show the plane the camera orbits in, and the controls that turn it. */
  showPlane: boolean;
  /** Turn the sky and the ground with the plane the camera orbits in. */
  skyFollowsPlane: boolean;
  /** Where the ground is: from below all of the data, at 0, to above all of it, at 1. */
  groundHeight: number;
  renderPoints: boolean;
  /** Point splat world size. */
  pointSize: number;
  /** How many gaps between the points shown a dot is wide, so that they cover them; 0 leaves the gaps. */
  gapFill: number;
  /** Octree refinement budget: smaller = more detail (+ more streaming). */
  pixelErrorThreshold: number;
  /** Runtime per-node LOD: on-screen spacing (px) between drawn points → uniform density. Higher = sparser. */
  renderDensityPx: number;
  /** Draw no more than about one point per minPointSpacing: for scans that overlap. */
  limitSpacing: boolean;
  /** In the dataset's units. */
  minPointSpacing: number;
  /** GPU memory budget in MB. */
  gpuMemoryBudgetMb: number;
  /** Total CPU-memory budget in MB (read cache + decode backlog + virtual residents; the wasm-heap bound). */
  memoryBudgetMb: number;
  /** Per-frame GPU upload budget in MB (how fast refinement converges after a move). */
  uploadBudgetMb: number;
  /** Max concurrent in-flight IO requests. */
  maxInFlightIo: number;
  /** Virtual subnodes (render-time balanced LOD for spanning leaves). */
  enableVirtualSubtrees: boolean;
  /** Per-node bounding-box overlay. */
  showBoundingBoxes: boolean;
  /** Log level-of-detail transitions to the console. */
  debugTransitions: boolean;
}

// Defaults match the C++ gl_renderer fields (point_world_size 0.05, gap_fill 1.5); the streaming
// and memory values come from the device profile (see deviceProfile.ts).
export const DEFAULT_CONTROLS: ViewControls = {
  mode: 'orbit',
  upAxis: 4,
  showPlane: false,
  skyFollowsPlane: false,
  groundHeight: 0,
  renderPoints: true,
  pointSize: 0.05,
  gapFill: 1.5,
  pixelErrorThreshold: 0.65,
  renderDensityPx: 0.8,
  limitSpacing: false,
  minPointSpacing: 0.01,
  gpuMemoryBudgetMb: DEVICE_PROFILE.gpuBudgetMb,
  memoryBudgetMb: DEVICE_PROFILE.memoryBudgetMb,
  uploadBudgetMb: 6,
  maxInFlightIo: DEVICE_PROFILE.maxInFlightIo,
  enableVirtualSubtrees: true,
  showBoundingBoxes: false,
  debugTransitions: false,
};

export const CONTROL_RANGES = {
  pointSize: [0.0001, 1],
  gapFill: [0, 4],
  pixelErrorThreshold: [0.01, 3],
  renderDensityPx: [0.5, 6],
  groundHeight: [0, 1],
  gpuMemoryBudgetMb: [64, 4096],
  memoryBudgetMb: [64, 4096],
} as const;

const applySpacing = (r: Renderer, c: ViewControls) => r.setMinPointSpacing(c.limitSpacing ? c.minPointSpacing : 0);

const APPLY: { [K in keyof ViewControls]: (r: Renderer, c: ViewControls) => void } = {
  upAxis: (r, c) => r.setUpAxis(c.upAxis),
  mode: (r, c) => r.setCameraMode(c.mode),
  showPlane: (r, c) => r.setShowPlane(c.showPlane),
  skyFollowsPlane: (r, c) => r.setSkyFollowsPlane(c.skyFollowsPlane),
  groundHeight: (r, c) => r.setGroundHeight(c.groundHeight),
  renderPoints: (r, c) => r.setRenderPoints(c.renderPoints),
  pointSize: (r, c) => r.setPointSize(c.pointSize),
  gapFill: (r, c) => r.setGapFill(c.gapFill),
  pixelErrorThreshold: (r, c) => r.setPixelErrorThreshold(c.pixelErrorThreshold),
  renderDensityPx: (r, c) => r.setRenderDensityPx(c.renderDensityPx),
  limitSpacing: applySpacing,
  minPointSpacing: applySpacing,
  gpuMemoryBudgetMb: (r, c) => r.setGpuMemoryBudgetMb(c.gpuMemoryBudgetMb),
  memoryBudgetMb: (r, c) => r.setMemoryBudgetMb(c.memoryBudgetMb),
  uploadBudgetMb: (r, c) => r.setUploadBudgetPerFrameMb(c.uploadBudgetMb),
  maxInFlightIo: (r, c) => r.setMaxInFlightIo(c.maxInFlightIo),
  enableVirtualSubtrees: (r, c) => r.setEnableVirtualSubtrees(c.enableVirtualSubtrees),
  showBoundingBoxes: (r, c) => r.setShowBoundingBoxes(c.showBoundingBoxes),
  debugTransitions: (r, c) => r.setDebugTransitions(c.debugTransitions),
};

export function diagonal({ min, max }: Aabb): number {
  return Math.hypot(max[0] - min[0], max[1] - min[1], max[2] - min[2]);
}

/** Live virtual-subnode telemetry. */
export interface VirtualStats {
  promoted: number;
  gpuBytes: number;
  residentCpuBytes: number;
  nodesDrawn: number;
}

/** What the panel polls a few times a second. */
export interface Diagnostics {
  virtual: VirtualStats;
  memory: MemoryStats;
  orbitPlane: OrbitPlane;
  timings: FrameTimings;
  pointSpacing: number;
}

/** A rectangle over the canvas, in CSS pixels from its top left. */
export interface PickedRect {
  left: number;
  top: number;
  width: number;
  height: number;
}

export interface RendererState {
  status: RendererStatus;
  error: string | null;
  attributes: string[];
  activeAttribute: string | null;
  setActiveAttribute: (name: string) => void;
  pointsRendered: number;
  aabb: Aabb | null;
  controls: ViewControls;
  setControl: <K extends keyof ViewControls>(key: K, value: ViewControls[K]) => void;
  getDiagnostics: () => Diagnostics | null;
  getView: () => CameraView;
  resetView: () => void;
  levelPlane: () => void;
  flipPlane: () => void;
  raisePlane: (steps: number) => void;
  /** The next drag over the canvas picks an area rather than turning the camera. */
  picking: boolean;
  setPicking: (picking: boolean) => void;
  /** The area being dragged out. */
  pickedRect: PickedRect | null;
}

// Wheel deltas differ by device/mode; normalize a notch to roughly this zoom step.
const WHEEL_ZOOM_SCALE = 0.0015;

// ... and to one step of the plane's height.
const WHEEL_RAISE_SCALE = 0.01;

const SMALLEST_PICK = 4;

const WALK_KEYS: Record<string, [right: number, up: number, back: number]> = {
  w: [0, 0, -1],
  arrowup: [0, 0, -1],
  s: [0, 0, 1],
  arrowdown: [0, 0, 1],
  a: [-1, 0, 0],
  arrowleft: [-1, 0, 0],
  d: [1, 0, 0],
  arrowright: [1, 0, 0],
  q: [0, -1, 0],
  e: [0, 1, 0],
};

function usesKey(target: EventTarget | null, key: string): boolean {
  if (target instanceof HTMLInputElement) {
    if (target.type === 'range') return key.startsWith('arrow');
    return target.type !== 'checkbox';
  }
  return target instanceof HTMLTextAreaElement || target instanceof HTMLSelectElement;
}

/**
 * Choose the default color attribute by precedence: 'rgb', then 'intensity', then the first usable
 * attribute after the coordinates (i.e. not 'xyz'), falling back to 'xyz' (the first name) if none of the
 * above exist. Matching is case-insensitive. getAttributeNames() lists coordinates ('xyz') first.
 */
function pickDefaultAttribute(names: string[]): string | null {
  if (names.length === 0) return null;
  const lower = names.map((n) => n.toLowerCase());
  const byName = (target: string) => {
    const i = lower.indexOf(target);
    return i >= 0 ? names[i] : null;
  };
  return byName('rgb') ?? byName('intensity') ?? names.find((n) => n.toLowerCase() !== 'xyz') ?? names[0];
}

/**
 * Owns the lifecycle of a single renderer instance bound to `canvasRef` + `connection`:
 * loads the module, creates the renderer, wires the DIRTY-DRIVEN render loop (the WASM calls back into
 * `requestRedraw`, coalesced into one requestAnimationFrame), maps pointer/wheel input to the semantic
 * camera API, tracks device-pixel-ratio resizes, and disposes everything on change/unmount.
 */
export function usePointCloudRenderer(
  canvasRef: RefObject<HTMLCanvasElement | null>,
  connection: Connection | null,
  linked: { url: string; view: LinkedView } | null,
): RendererState {
  const [status, setStatus] = useState<RendererStatus>('idle');
  const [error, setError] = useState<string | null>(null);
  const [attributes, setAttributes] = useState<string[]>([]);
  const [activeAttribute, setActiveAttributeState] = useState<string | null>(null);
  const [pointsRendered, setPointsRendered] = useState(0);
  const [aabb, setAabb] = useState<Aabb | null>(null);
  const [controls, setControlsState] = useState<ViewControls>(() => ({ ...DEFAULT_CONTROLS, ...linked?.view.controls }));
  const pendingLink = useRef(linked);
  const rendererRef = useRef<Renderer | null>(null);
  // Latest controls for the connect effect to apply without re-running on every tweak.
  const controlsRef = useRef(controls);
  controlsRef.current = controls;
  const [picking, setPickingState] = useState(false);
  const pickingRef = useRef(false);
  const [pickedRect, setPickedRect] = useState<PickedRect | null>(null);
  const setPicking = useCallback((on: boolean) => {
    pickingRef.current = on;
    setPickingState(on);
    if (!on) setPickedRect(null);
  }, []);

  useEffect(() => {
    if (!connection) {
      setStatus('idle');
      return;
    }
    const canvas = canvasRef.current;
    if (!canvas) {
      setStatus('error');
      setError('canvas element is not mounted');
      return;
    }

    let cancelled = false;
    const cleanups: Array<() => void> = [];
    setStatus('connecting');
    setError(null);

    void (async () => {
      let renderer: Renderer | null = null;
      try {
        const mod = await loadDewRender();
        if (cancelled) return;

        // Stand up the decode-worker pool (if built) before createRenderer: the data source reads
        // globalThis.__dewDecodePool at construction to pick the worker vs. inline decode path.
        await ensureDecodeWorkerPool();
        if (cancelled) return;

        renderer = await mod.createRenderer('#' + CANVAS_ID, connection.url, connection.connectionString);
        if (cancelled || !renderer) {
          renderer?.dispose();
          if (!cancelled && !renderer) {
            setStatus('error');
            setError('createRenderer returned null — check the browser console for details');
          }
          return;
        }
        rendererRef.current = renderer;
        const r = renderer;

        // Read initial state up front — these embind calls are the only realistic throw sites, so if one
        // throws nothing below has been wired yet and the catch only has to dispose.
        const names = r.getAttributeNames();
        const bounds = r.getAabb();
        const link = pendingLink.current;
        pendingLink.current = null;
        const view = link && link.url === connection.url ? link.view : null;
        controlsRef.current = {
          ...controlsRef.current,
          minPointSpacing: view?.controls.minPointSpacing ?? diagonal(bounds) / 2000,
        };
        setControlsState(controlsRef.current);
        // Apply the current view controls to the fresh renderer so the UI and renderer agree from the
        // first frame (and a reconnect preserves the user's settings).
        for (const apply of Object.values(APPLY)) apply(r, controlsRef.current);
        if (view?.camera) r.setView(view.camera);

        // --- dirty-driven render loop: coalesce redraw requests into a single rAF ---
        let raf = 0;
        const drawingBufferSize = () => {
          const dpr = window.devicePixelRatio || 1;
          return {
            w: Math.max(1, Math.round(canvas.clientWidth * dpr)),
            h: Math.max(1, Math.round(canvas.clientHeight * dpr)),
          };
        };
        const requestRedraw = () => {
          if (raf) return;
          raf = requestAnimationFrame(() => {
            raf = 0;
            const { w, h } = drawingBufferSize();
            if (canvas.width !== w || canvas.height !== h) {
              canvas.width = w;
              canvas.height = h;
            }
            r.frame(w, h);
            const p = r.getPointsRendered();
            setPointsRendered((prev) => (prev === p ? prev : p));
          });
        };
        r.setRequestUpdate(requestRedraw);
        cleanups.push(() => {
          if (raf) cancelAnimationFrame(raf);
        });

        // --- react to CSS-box resizes and device-pixel-ratio changes ---
        const ro = new ResizeObserver(() => requestRedraw());
        ro.observe(canvas);
        cleanups.push(() => ro.disconnect());
        // ResizeObserver ignores pure device-pixel-ratio changes (e.g. moving the window between a 1x
        // and a 2x display); watch the resolution media query and re-arm it for each new ratio.
        let dprQuery: MediaQueryList | null = null;
        const onDprChange = () => {
          requestRedraw();
          armDpr();
        };
        const armDpr = () => {
          dprQuery?.removeEventListener('change', onDprChange);
          dprQuery = window.matchMedia(`(resolution: ${window.devicePixelRatio}dppx)`);
          dprQuery.addEventListener('change', onDprChange);
        };
        armDpr();
        cleanups.push(() => dprQuery?.removeEventListener('change', onDprChange));

        // --- input -> semantic camera (deltas normalized by canvas CSS size). Mouse/pen drive orbit/pan/
        //     dolly by button; touch is gesture-based: one finger orbits, two fingers pinch to zoom and
        //     drag to move the arcball center. ---
        const cssSize = () => ({ w: canvas.clientWidth || 1, h: canvas.clientHeight || 1 });

        const overMap = () => controlsRef.current.mode === 'map';
        // A place in the window in fractions of the canvas, from its top left.
        const onCanvas = (x: number, y: number): [number, number] => {
          const { w, h } = cssSize();
          const box = canvas.getBoundingClientRect();
          return [(x - box.left) / w, (y - box.top) / h];
        };
        const holdMap = (x: number, y: number) => {
          if (overMap()) r.cameraPressMap(...onCanvas(x, y));
        };
        // Where the last two presses of a mouse were, if they were let go of there: a double click is two that did not
        // move, which the browser's own event is not.
        let clicks: { x: number; y: number; moved: boolean }[] = [];

        // Single-pointer drag state — used by mouse/pen and by one-finger touch orbit.
        let dragging = false;
        let activeButton = 0;
        let activePointer = -1;
        let lastX = 0;
        let lastY = 0;

        // Active touch points, keyed by pointerId (insertion order preserved so the first two drive a
        // gesture). `pinch` is the running reference (finger spacing + midpoint) while >=2 fingers are down.
        const touches = new Map<number, { x: number; y: number }>();
        let pinch: { dist: number; midX: number; midY: number; angle: number } | null = null;
        const twoFinger = () => {
          const [a, b] = [...touches.values()].slice(0, 2);
          return { dist: Math.hypot(b.x - a.x, b.y - a.y), midX: (a.x + b.x) / 2, midY: (a.y + b.y) / 2, angle: Math.atan2(b.y - a.y, b.x - a.x) };
        };
        const beginOrbit = (id: number, x: number, y: number) => {
          dragging = true;
          activeButton = 0; // orbit
          activePointer = id;
          lastX = x;
          lastY = y;
          holdMap(x, y);
        };

        let pick: { id: number; x: number; y: number } | null = null;
        const pickTo = (e: PointerEvent, from: { x: number; y: number }): PickedRect => {
          const { w, h } = cssSize();
          const box = canvas.getBoundingClientRect();
          const x = Math.min(Math.max(e.clientX - box.left, 0), w);
          const y = Math.min(Math.max(e.clientY - box.top, 0), h);
          return { left: Math.min(x, from.x), top: Math.min(y, from.y), width: Math.abs(x - from.x), height: Math.abs(y - from.y) };
        };
        const endPick = (e: PointerEvent, from: { x: number; y: number }) => {
          const rect = pickTo(e, from);
          setPickedRect(null);
          if (!pickingRef.current || e.type === 'pointercancel') return;
          if (rect.width < SMALLEST_PICK || rect.height < SMALLEST_PICK) return;
          const { w, h } = cssSize();
          setPicking(false);
          r.orbitArea(rect.left / w, rect.top / h, (rect.left + rect.width) / w, (rect.top + rect.height) / h);
        };

        const onPointerDown = (e: PointerEvent) => {
          if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
          if (pick) return;
          if (pickingRef.current && e.button === 0) {
            e.preventDefault();
            const box = canvas.getBoundingClientRect();
            pick = { id: e.pointerId, x: e.clientX - box.left, y: e.clientY - box.top };
            canvas.setPointerCapture(e.pointerId);
            return;
          }
          if (e.pointerType === 'touch') {
            e.preventDefault();
            canvas.setPointerCapture(e.pointerId);
            touches.set(e.pointerId, { x: e.clientX, y: e.clientY });
            if (touches.size === 1) {
              beginOrbit(e.pointerId, e.clientX, e.clientY); // one finger orbits
            } else {
              dragging = false; // a second finger switches to the pinch/pan gesture
              activePointer = -1;
              pinch = twoFinger();
              holdMap(pinch.midX, pinch.midY);
            }
            return;
          }
          // mouse / pen
          if (dragging) return; // ignore extra buttons while a drag is active
          if (e.button !== 0 && e.button !== 1 && e.button !== 2) return;
          e.preventDefault(); // suppress middle-click autoscroll / incidental selection
          dragging = true;
          activeButton = e.button;
          activePointer = e.pointerId;
          lastX = e.clientX;
          lastY = e.clientY;
          canvas.setPointerCapture(e.pointerId);
          if (activeButton === 0) {
            clicks = [...clicks.slice(-1), { x: e.clientX, y: e.clientY, moved: false }];
            holdMap(e.clientX, e.clientY);
          }
        };
        const onPointerMove = (e: PointerEvent) => {
          if (pick) {
            if (e.pointerId === pick.id && pickingRef.current) setPickedRect(pickTo(e, pick));
            return;
          }
          const { w, h } = cssSize();
          if (e.pointerType === 'touch') {
            if (!touches.has(e.pointerId)) return;
            touches.set(e.pointerId, { x: e.clientX, y: e.clientY });
            if (touches.size >= 2 && pinch) {
              const m = twoFinger();
              // Pinch -> zoom: treat the change in finger spacing like a wheel deltaY (same tuned scale).
              // Spreading the fingers (dist grows) should zoom IN, and cameraZoom's negative arg shrinks
              // the orbit distance, so negate.
              const dDist = m.dist - pinch.dist;
              if (overMap()) {
                // The ground comes along with the fingers: apart, across and round.
                if (dDist !== 0) r.cameraZoomAt(-dDist * WHEEL_ZOOM_SCALE, ...onCanvas(m.midX, m.midY));
                r.cameraMoveMap(...onCanvas(m.midX, m.midY));
                const turn = Math.atan2(Math.sin(m.angle - pinch.angle), Math.cos(m.angle - pinch.angle));
                if (turn !== 0) r.cameraRotate(-turn / Math.PI, 0);
                pinch = m;
                return;
              }
              if (dDist !== 0) r.cameraZoom(-dDist * WHEEL_ZOOM_SCALE);
              // Two-finger drag -> move the arcball center in the view plane (same normalization as pan).
              const dx = (m.midX - pinch.midX) / w;
              const dy = (pinch.midY - m.midY) / h; // screen Y is down; arcball up is positive
              if (dx !== 0 || dy !== 0) r.cameraPan(dx, dy);
              pinch = m;
            } else if (dragging && e.pointerId === activePointer) {
              if (overMap()) r.cameraMoveMap(...onCanvas(e.clientX, e.clientY));
              else r.cameraRotate((e.clientX - lastX) / w, (lastY - e.clientY) / h); // one finger orbits
              lastX = e.clientX;
              lastY = e.clientY;
            }
            return;
          }
          // mouse / pen
          if (!dragging || e.pointerId !== activePointer) return;
          const dx = (e.clientX - lastX) / w;
          // Screen Y grows downward; negate so it matches the arcball's up-positive convention.
          const dy = (lastY - e.clientY) / h;
          if (overMap()) {
            const click = clicks[clicks.length - 1];
            if (activeButton !== 0) r.cameraRotate(dx, dy);
            else r.cameraMoveMap(...onCanvas(e.clientX, e.clientY));
            if (click && Math.hypot(e.clientX - click.x, e.clientY - click.y) > 4) click.moved = true;
            lastX = e.clientX;
            lastY = e.clientY;
            return;
          }
          lastX = e.clientX;
          lastY = e.clientY;
          if (activeButton === 0) {
            if (e.ctrlKey) r.cameraRoll((dx + dy) / 2);
            else r.cameraRotate(dx, dy);
          } else if (activeButton === 2) {
            if (e.ctrlKey) r.cameraPanGround(dx, dy); // ctrl+right-drag = pan in the ground plane
            else if (e.shiftKey) r.cameraDolly(dy);
            else r.cameraPan(dx, dy);
          } else {
            r.cameraPan(dx, dy); // middle button
          }
        };
        const endPointer = (e: PointerEvent) => {
          try {
            canvas.releasePointerCapture(e.pointerId);
          } catch {
            // pointer may already be released
          }
          if (pick) {
            if (e.pointerId !== pick.id) return;
            const from = pick;
            pick = null;
            endPick(e, from);
            return;
          }
          if (e.pointerType === 'touch') {
            touches.delete(e.pointerId);
            if (touches.size >= 2) {
              pinch = twoFinger(); // lost one of >2 fingers: re-anchor so the remaining pair doesn't jump
              holdMap(pinch.midX, pinch.midY);
            } else if (touches.size === 1) {
              pinch = null;
              const [id, p] = [...touches.entries()][0];
              beginOrbit(id, p.x, p.y); // drop back to one-finger orbit without a jump
            } else {
              pinch = null;
              dragging = false;
              activePointer = -1;
              r.cameraReleaseMap();
            }
            return;
          }
          // mouse / pen
          if (e.pointerId !== activePointer) return;
          dragging = false;
          activePointer = -1;
          r.cameraReleaseMap();
        };
        const onWheel = (e: WheelEvent) => {
          e.preventDefault();
          // deltaMode 0 = pixels, 1 = lines, 2 = pages — bring them to a comparable scale. DOM deltaY is
          // positive scrolling down; a negative zoom arg shrinks the orbit distance, so the sign passes
          // straight through (scroll up => zoom in).
          const unit = e.deltaMode === 1 ? 16 : e.deltaMode === 2 ? canvas.clientHeight || 600 : 1;
          if (!overMap()) {
            r.cameraZoom(e.deltaY * unit * WHEEL_ZOOM_SCALE);
          } else if (e.shiftKey) {
            // Browsers turn the wheel sideways while shift is held.
            r.raisePlane(-(e.deltaY || e.deltaX) * unit * WHEEL_RAISE_SCALE);
          } else {
            r.cameraZoomAt(e.deltaY * unit * WHEEL_ZOOM_SCALE, ...onCanvas(e.clientX, e.clientY));
          }
        };
        const onDoubleClick = (e: MouseEvent) => {
          if (overMap() && !pickingRef.current && clicks.every((click) => !click.moved)) r.putPlaneAt(...onCanvas(e.clientX, e.clientY));
        };
        const onContextMenu = (e: Event) => e.preventDefault();
        const onKeyDown = (e: KeyboardEvent) => {
          const key = e.key.toLowerCase();
          if (e.ctrlKey || e.metaKey || e.altKey || usesKey(e.target, key)) return;
          if (key === 'escape' && pickingRef.current) {
            setPicking(false);
            return;
          }
          const step = WALK_KEYS[key];
          const mode = controlsRef.current.mode;
          if (!step || mode === 'orbit') return;
          e.preventDefault();
          if (mode === 'map' && step[1] !== 0) r.raisePlane(step[1]);
          else r.cameraWalk(...step);
        };

        canvas.addEventListener('pointerdown', onPointerDown);
        canvas.addEventListener('pointermove', onPointerMove);
        canvas.addEventListener('pointerup', endPointer);
        canvas.addEventListener('pointercancel', endPointer);
        canvas.addEventListener('wheel', onWheel, { passive: false });
        canvas.addEventListener('dblclick', onDoubleClick);
        canvas.addEventListener('contextmenu', onContextMenu);
        window.addEventListener('keydown', onKeyDown);
        cleanups.push(() => {
          canvas.removeEventListener('pointerdown', onPointerDown);
          canvas.removeEventListener('pointermove', onPointerMove);
          canvas.removeEventListener('pointerup', endPointer);
          canvas.removeEventListener('pointercancel', endPointer);
          canvas.removeEventListener('wheel', onWheel);
          canvas.removeEventListener('dblclick', onDoubleClick);
          canvas.removeEventListener('contextmenu', onContextMenu);
          window.removeEventListener('keydown', onKeyDown);
        });

        // --- publish initial UI state + first draw ---
        setAttributes(names);
        // Pick a sensible default color attribute by precedence rather than always the first (xyz):
        // rgb, then intensity, then the first usable non-coordinate attribute, falling back to xyz.
        const preferred = view?.attribute && names.includes(view.attribute) ? view.attribute : pickDefaultAttribute(names);
        if (preferred) r.setAttribute(preferred);
        setActiveAttributeState(preferred);
        setAabb(bounds);
        setStatus('ready');
        requestRedraw();
      } catch (err) {
        if (!cancelled) {
          setStatus('error');
          setError(err instanceof Error ? err.message : String(err));
        }
        for (const c of cleanups) c(); // tear down anything already wired before the throw
        cleanups.length = 0;
        renderer?.dispose();
        rendererRef.current = null;
      }
    })();

    return () => {
      cancelled = true;
      for (const c of cleanups) c();
      const r = rendererRef.current;
      rendererRef.current = null;
      r?.dispose(); // dispose() clears the wake hook first, so a late fetch cannot call a stale redraw
      setStatus('idle');
      setPointsRendered(0);
      setAttributes([]);
      setActiveAttributeState(null);
      setAabb(null);
      setPicking(false);
    };
  }, [connection, canvasRef, setPicking]);

  const setActiveAttribute = useCallback((name: string) => {
    const r = rendererRef.current;
    if (!r) return;
    r.setAttribute(name); // marks the frame dirty -> requestRedraw fires via the wake hook
    setActiveAttributeState(name);
  }, []);

  // Update one control: reflect it in React state and push it to the renderer (which marks dirty).
  const setControl = useCallback(
    <K extends keyof ViewControls>(key: K, value: ViewControls[K]) => {
      controlsRef.current = { ...controlsRef.current, [key]: value };
      setControlsState(controlsRef.current);
      if (key === 'mode' || key === 'showPlane') setPicking(false);
      if (rendererRef.current) APPLY[key](rendererRef.current, controlsRef.current);
    },
    [setPicking],
  );

  const getDiagnostics = useCallback((): Diagnostics | null => {
    const r = rendererRef.current;
    if (!r) return null;
    return {
      virtual: {
        promoted: r.getVirtualPromoted(),
        gpuBytes: r.getVirtualGpuBytes(),
        residentCpuBytes: r.getResidentCpuBytes(),
        nodesDrawn: r.getVirtualNodesDrawn(),
      },
      memory: r.getMemoryStats(),
      orbitPlane: r.getOrbitPlane(),
      timings: r.getFrameTimings(),
      pointSpacing: r.getMinPointSpacing(),
    };
  }, []);

  const getView = useCallback(() => {
    if (!rendererRef.current) throw new Error('there is no view without a renderer');
    return rendererRef.current.getView();
  }, []);
  const resetView = useCallback(() => rendererRef.current?.resetView(), []);
  const levelPlane = useCallback(() => rendererRef.current?.levelPlane(), []);
  const flipPlane = useCallback(() => rendererRef.current?.flipPlane(), []);
  const raisePlane = useCallback((steps: number) => rendererRef.current?.raisePlane(steps), []);

  return {
    status,
    error,
    attributes,
    activeAttribute,
    setActiveAttribute,
    pointsRendered,
    aabb,
    controls,
    setControl,
    getDiagnostics,
    getView,
    resetView,
    levelPlane,
    flipPlane,
    raisePlane,
    picking,
    setPicking,
    pickedRect,
  };
}
