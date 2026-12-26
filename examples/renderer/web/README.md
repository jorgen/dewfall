# points — WebGL2 / WebAssembly renderer (React example)

A minimal React app that streams and draws a point-cloud dataset from S3 in the browser, using the
WebAssembly renderer built from `examples/renderer/renderer_wasm.cpp`.

**Architecture.** React owns the `<canvas>`, the DOM input, and the animation loop; the WASM module owns
WebGL2 rendering, the octree stream/decode pipeline, and the arcball camera math. Rendering is
**dirty-driven**: the WASM calls a JS `requestUpdate` callback whenever the frame changes (input, a
network read completing, decode, GPU upload); React coalesces those into a single `requestAnimationFrame`
that calls `frame()` and then goes idle — nothing renders continuously.

## Prerequisites

1. Build the renderer module (produces `dew_render.mjs` + `dew_render.wasm`):

   ```bash
   cmake --preset emscripten
   cmake --build cmake-build-wasm --target dew_render_wasm
   ```

   `scripts/copy-wasm.mjs` finds the artifacts in `cmake-build-wasm/src/wasm/` automatically; set
   `DEW_WASM_DIR` if your build directory differs.

2. Node 18+ and a point-cloud dataset in an S3-compatible store (see the converter to produce one).

## Run

```bash
npm install
npm run dev      # http://localhost:5173  (copies the wasm artifacts in first)
```

Enter the **Dataset URL** and a **connection string**, then click **Connect**. The URL is the dataset
location (`scheme://bucket/prefix`); the connection string is every *other* parameter, in the exact same
`key=value;…` grammar as the CLI tools (`dew convert --connection`, `dew copy -s/-d`). For a local minio
dataset:

- Dataset URL `s3://pointstest/synth`
- Connection string `endpoint=http://127.0.0.1:9000;access_key_id=minioadmin;secret_access_key=minioadmin;region=us-east-1;path_style=true`

The connection string is identical to what you'd hand the CLI; the API takes the two as separate arguments:
`createRenderer(canvasSelector, url, connectionString)`.

You can also prefill (and auto-connect) via query params — handy for shareable links, **local testing
only** since it puts credentials in the URL:

```
http://localhost:5173/?url=s3://pointstest/synth&connection=endpoint%3Dhttp%3A%2F%2F127.0.0.1%3A9000%3Baccess_key_id%3Dminioadmin%3Bsecret_access_key%3Dminioadmin%3Bregion%3Dus-east-1%3Bpath_style%3Dtrue&autoconnect=1
```

### A link to a view

**Copy link**, beside **Reset view**, makes a link that opens the dataset as it is shown: the camera, the plane it
orbits in, the up axis, and the settings under Appearance, Detail and Scene. It copies the link and shows it in a
field. The memory and streaming budgets stay out of it, since they belong to the device.

A connection string that holds keys (`access_key_id`, `secret_access_key`, `session_token`) is left out of the link,
and the link then opens without connecting, so that whoever gets it can enter their own.

The link adds these to the query above:

| Parameter | Meaning |
| --- | --- |
| `mode` | `orbit`, `map` or `fps` |
| `axis` | the up axis, counted from 0 in the order of the list: `+X`, `-X`, `+Y`, `-Y`, `+Z`, `-Z` |
| `eye`, `target`, `up` | three numbers each, in the dataset's units: where the camera is, the point it orbits (in FPS, a point straight ahead), and the normal of the plane it orbits in (in FPS, up on the screen) |
| `plane`, `sky`, `points`, `virtual`, `boxes` | `1` or `0`: Camera plane, Sky follows the plane, Render points, Virtual subnodes, Show bounding boxes |
| `attribute` | the attribute that colors the points |
| `size`, `fill`, `threshold`, `density` | Point world size, Gap fill, Screen fraction threshold, Render density |
| `spacing` | Least spacing; Limit point spacing is on when it is there |
| `ground` | Ground height, from 0 (below all of the data) to 1 (above all of it); 0 when it is not there |

The budgets can be given too, though **Copy link** does not write them: `gpumem` and `cpumem`, in MB. Without them a
phone gets 512 and 256, and a desktop 512 and 1024 (`src/deviceProfile.ts`).

A parameter that cannot be read is left out of the view and named above the controls.

## Controls

The panel has the same view controls as the desktop viewer (`renderer_example`), under the same names.

| Input | Orbit | Map | FPS |
| --- | --- | --- | --- |
| drag | orbit | move over the plane | look around |
| ctrl + drag | | | roll |
| right-drag or middle-drag | pan | turn and tilt | |
| ctrl + right-drag | pan on the ground | | |
| shift + right-drag | dolly | | |
| scroll | zoom | zoom in on the pointer | |
| shift + scroll | | raise, lower the plane | |
| double-click | | put the plane at that point | |
| one finger | orbit | move over the plane | look around |
| two fingers | pinch to zoom, drag to pan | pinch to zoom, drag to move, twist to turn | |
| W A S D, arrow keys | | move over the plane | move |
| Q, E | | lower, raise the plane | move down, up |

**Map** moves over the camera plane. A drag takes hold of the terrain under the pointer, and a zoom goes to it; where no
points are seen it is the plane, and where that is not seen either a zoom goes to the anchor. The plane keeps its height,
which is what the camera turns about: choosing Map puts it at the terrain in the middle of the picture, and it shows for a
moment whenever it is moved.

With **Camera plane** on, **Select area** takes the next drag as a rectangle and orbits in the average plane of
the points in it. Escape calls it off. **Sky follows the plane** turns the sky and the ground grid with the plane
the camera orbits in, so that the plane is level with the horizon; off, they stay on the up axis.

## CORS

The dataset store must allow cross-origin reads from the app origin: allow methods `GET`, request headers
`authorization, x-amz-date, x-amz-content-sha256, x-amz-security-token, range`, and (for ranged reads)
expose `content-length, content-range`. minio permits this by default.

## Build

```bash
npm run build    # -> dist/ (static; deployable to any host, no COOP/COEP needed)
npm run preview
```
