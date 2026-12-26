// Loads the Emscripten renderer module (dew_render.mjs, built from examples/renderer/renderer_wasm.cpp)
// and exposes typed wrappers for its embind API. The .mjs + .wasm are served from the app root (copied
// into public/ by scripts/copy-wasm.mjs); the module is imported at runtime so Vite never bundles the
// Emscripten glue or the WebAssembly binary.

// A connection has two parts: the dataset `url` (scheme + bucket/prefix, e.g. s3://bucket/prefix) and a
// `connectionString` -- the remaining connection parameters as a ";"-separated key=value list, using the
// EXACT same grammar and keys as the CLI tools (converter --connection, dew_copy -s/-d), e.g.
//   endpoint=https://host:9000;access_key_id=..;secret_access_key=..;region=us-east-1;path_style=true
export interface Connection {
  /** Dataset location: scheme + bucket/prefix, e.g. "s3://bucket/prefix". */
  url: string;
  /** All other connection parameters as the ";"-separated CLI connection-string grammar. */
  connectionString: string;
}

export interface Aabb {
  min: [number, number, number];
  max: [number, number, number];
}

export type Vec3 = [number, number, number];

/** Around a point, over the plane, or looking around from where the camera stands. */
export type CameraMode = 'orbit' | 'map' | 'fps';

/**
 * Where the camera is and what it looks at. In orbit and map, `target` is the center it turns about and `up` the
 * normal of the plane through it; in FPS, `target` is a point straight ahead and `up` is up on the screen.
 */
export interface CameraView {
  mode: CameraMode;
  eye: Vec3;
  target: Vec3;
  up: Vec3;
}

/** One WebGL2 renderer bound to a canvas + dataset. Mirrors the embind `Renderer` class. */
/** Wasm heap + memory-budget telemetry (see Renderer.getMemoryStats). */
export interface MemoryStats {
  /** Current wasm heap size in bytes (never shrinks within a page load). */
  heapBytes: number;
  /** Link-time heap ceiling in bytes. */
  heapMax: number;
  /** The configured total CPU-memory budget in bytes. */
  budgetBytes: number;
  /** Estimated CPU bytes held by in-flight + decoded-awaiting-upload nodes last frame. */
  backlogBytes: number;
  /** Compressed read-cache occupancy in bytes. */
  readCacheBytes: number;
  /** CPU bytes pinned by virtual-subtree residents + salvage handlers. */
  residentBytes: number;
  /** Heap-pressure brake: 0 none, 1 high (>=80% of ceiling), 2 critical (>=90%). */
  brakeLevel: number;
}

/** The plane the camera orbits in, and how the last picked area went. */
export interface OrbitPlane {
  /** Degrees off level. */
  tilt: number;
  /** How far up it is at its center, along its normal, in the dataset's units. */
  height: number;
  /** Why the last area gave no plane; empty when it did. */
  error: string;
  /** How many points the plane was fitted to; 0 when it was not fitted. */
  points: number;
  /** How far those points are from the plane (RMS), in the dataset's units. */
  spread: number;
}

/** What the last frame spent its time on (ms), and the node counts behind it. */
export interface FrameTimings {
  /** Frames drawn in the last whole second; 0 while nothing changes. */
  framesPerSecond: number;
  total: number;
  treeWalk: number;
  reconciliation: number;
  upload: number;
  refine: number;
  frontier: number;
  draw: number;
  eviction: number;
  walkerNodes: number;
  walkerPoints: number;
  treesPending: number;
  registryNodes: number;
  activeSet: number;
  nodesDrawn: number;
  ioInFlight: number;
  transitioning: number;
  evicted: number;
  reconcileDestroyed: number;
}

export interface Renderer {
  /** Pump the streaming loops and draw once, at the given drawing-buffer pixel size. */
  frame(width: number, height: number): void;
  /** Orbit. Deltas are normalized (pixel movement / canvas CSS size). */
  cameraRotate(ndx: number, ndy: number): void;
  cameraRoll(nd: number): void;
  cameraPan(ndx: number, ndy: number): void;
  /** Pan within the dataset's ground plane (the desktop app's ctrl+right-drag). */
  cameraPanGround(ndx: number, ndy: number): void;
  cameraDolly(nd: number): void;
  cameraZoom(nz: number): void;
  /** Fit the dataset in the view again, along the up axis in use. */
  resetView(): void;
  /** Move by whole steps: the FPS camera along its own axes, the map camera over the plane and up. */
  cameraWalk(right: number, up: number, back: number): void;
  setCameraMode(mode: CameraMode): void;
  /** Take hold of what is seen at a place on the canvas, in fractions of it: it follows until it is let go of. */
  cameraPressMap(x: number, y: number): void;
  cameraMoveMap(x: number, y: number): void;
  cameraReleaseMap(): void;
  /** Go to what is seen at a place on the canvas, or to what is held. */
  cameraZoomAt(nz: number, x: number, y: number): void;
  /** Raise the plane and the camera over it, or lower them. */
  raisePlane(steps: number): void;
  /** Put the plane at the height of the point seen at a place on the canvas. */
  putPlaneAt(x: number, y: number): void;
  getView(): CameraView;
  /** The eye is not at the target, and up has a length and does not point along the line between them. */
  setView(view: CameraView): void;
  /** Which way is up: an index into +X, -X, +Y, -Y, +Z, -Z. Fits the view again. */
  setUpAxis(axis: number): void;
  /** Show the plane the camera orbits in. */
  setShowPlane(show: boolean): void;
  /** Turn the sky and the ground with the plane the camera orbits in, rather than keep them on the up axis. */
  setSkyFollowsPlane(follow: boolean): void;
  /** Where the ground is: from below all of the data, at 0, to above all of it, at 1. */
  setGroundHeight(height: number): void;
  /** Orbit in the average plane of the points seen in an area, in fractions of the canvas from its top left. */
  orbitArea(left: number, top: number, right: number, bottom: number): void;
  /** Orbit in the level plane again, around the same center. */
  levelPlane(): void;
  /** Orbit on the other side of the plane. */
  flipPlane(): void;
  getOrbitPlane(): OrbitPlane;
  setRenderPoints(show: boolean): void;
  /** Draw about one point per this far at most, in the dataset's units; 0 is no limit. */
  setMinPointSpacing(spacing: number): void;
  /** The spacing in effect: what was asked for, rounded to the dataset's resolution. */
  getMinPointSpacing(): number;
  /** Log level-of-detail transitions to the console. */
  setDebugTransitions(on: boolean): void;
  getFrameTimings(): FrameTimings;
  setAttribute(name: string): void;
  getAttributeNames(): string[];
  getAabb(): Aabb;
  getPointsRendered(): number;
  /** Point splat world size. */
  setPointSize(v: number): void;
  /** How many gaps between the points shown a dot is wide, so that they cover them; 0 leaves the gaps. */
  setGapFill(v: number): void;
  /** Octree refinement budget: smaller screen-space pixel error = more detail (+ more streaming). */
  setPixelErrorThreshold(v: number): void;
  /** Runtime per-node LOD: target on-screen spacing (px) between drawn points → uniform density. */
  setRenderDensityPx(v: number): void;
  /** GPU memory budget in MB; the streamer evicts to stay under it. */
  setGpuMemoryBudgetMb(mb: number): void;
  /** Per-frame GPU upload budget in MB (streaming convergence speed). */
  setUploadBudgetPerFrameMb(mb: number): void;
  /** Max concurrent in-flight IO requests (streaming convergence speed). */
  setMaxInFlightIo(n: number): void;
  /**
   * Total CPU-memory budget (MB) for the streaming renderer: derives the read-cache size, the decoded-
   * backlog cap, the virtual-resident budget and an in-flight-IO clamp. GPU memory is budgeted separately
   * (setGpuMemoryBudgetMb) — GL buffers live outside the wasm heap. Values below 64 clamp to 64.
   */
  setMemoryBudgetMb(mb: number): void;
  /** Wasm heap + memory-budget telemetry (heap values are from the last rendered frame). */
  getMemoryStats(): MemoryStats;
  /** Virtual subnodes: render-time balanced LOD for spanning leaves. Off = leaves fall back to monoliths. */
  setEnableVirtualSubtrees(on: boolean): void;
  getEnableVirtualSubtrees(): boolean;
  /** Telemetry: promoted spanning-leaf count, virtual GPU bytes, resident CPU bytes, virtual nodes drawn. */
  getVirtualPromoted(): number;
  getVirtualGpuBytes(): number;
  getResidentCpuBytes(): number;
  getVirtualNodesDrawn(): number;
  /** Toggle the per-node bounding-box overlay. */
  setShowBoundingBoxes(show: boolean): void;
  /** Register the JS redraw callback; the renderer invokes it whenever the frame becomes dirty. */
  setRequestUpdate(cb: () => void): void;
  /** Release GL + streaming resources. Idempotent; the instance must not be used afterwards. */
  dispose(): void;
}

interface DewRenderModule {
  createRenderer(canvasSelector: string, url: string, connectionString: string): Promise<Renderer | null>;
}

type ModuleFactory = (moduleArg?: Record<string, unknown>) => Promise<DewRenderModule>;

let modulePromise: Promise<DewRenderModule> | null = null;

/** Load (once) and instantiate the Emscripten renderer module. */
export function loadDewRender(): Promise<DewRenderModule> {
  if (!modulePromise) {
    modulePromise = instantiate().catch((err: unknown) => {
      modulePromise = null; // allow a retry after a transient failure
      throw err;
    });
  }
  return modulePromise;
}

async function instantiate(): Promise<DewRenderModule> {
  // Resolve the artifacts against the app base so this works at the site root or under a sub-path.
  const base = document.baseURI;
  const glueUrl = new URL('dew_render.mjs', base).href;
  // Import the Emscripten glue through a Blob URL rather than a normal module specifier: dew_render.mjs
  // is a /public asset, and Vite's dev server refuses to serve a public file through its module-transform
  // pipeline ("...should not be imported from source code"). A Blob import runs entirely in the browser,
  // bypassing Vite in both dev and build. locateFile then points the module at its .wasm, which is fetched
  // as a plain static asset (that Vite does serve).
  const source = await fetch(glueUrl).then((r) => {
    if (!r.ok) throw new Error(`failed to fetch ${glueUrl}: HTTP ${r.status}`);
    return r.text();
  });
  const blobUrl = URL.createObjectURL(new Blob([source], { type: 'text/javascript' }));
  try {
    const factory = (await import(/* @vite-ignore */ blobUrl)).default as ModuleFactory;
    return await factory({ locateFile: (path: string) => new URL(path, base).href });
  } finally {
    URL.revokeObjectURL(blobUrl);
  }
}
