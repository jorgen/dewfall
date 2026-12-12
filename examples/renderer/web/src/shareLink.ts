import type { CameraView, Connection, Vec3 } from './dewRender';
import { CONTROL_RANGES, UP_AXES, type ViewControls } from './usePointCloudRenderer';

export interface LinkedView {
  controls: Partial<ViewControls>;
  attribute: string | null;
  camera: CameraView | null;
}

const KEYS_OF_A_PRIVATE_BUCKET = ['access_key_id', 'secret_access_key', 'session_token'];

function holdsKeys(connectionString: string): boolean {
  return connectionString
    .split(';')
    .map((part) => part.split('=')[0].trim().toLowerCase())
    .some((key) => KEYS_OF_A_PRIVATE_BUCKET.includes(key));
}

const rounded = (value: number, digits: number) => String(Number(value.toPrecision(digits)));
const triple = (v: Vec3, digits: number) => v.map((n) => rounded(n, digits)).join(',');
const flag = (on: boolean) => (on ? '1' : '0');

const READABLE = /%(2C|3A|2F|3B|3D)/g;

export function viewLink(
  page: string,
  connection: Connection,
  controls: ViewControls,
  attribute: string | null,
  camera: CameraView,
): { url: string; withoutConnection: boolean } {
  const withoutConnection = holdsKeys(connection.connectionString);
  const entries: [string, string][] = [['url', connection.url]];
  if (withoutConnection) entries.push(['autoconnect', '0']);
  else entries.push(['connection', connection.connectionString]);
  entries.push(
    ['mode', camera.orbiting ? 'orbit' : 'fps'],
    ['axis', String(controls.upAxis)],
    ['eye', triple(camera.eye, 12)],
    ['target', triple(camera.target, 12)],
    ['up', triple(camera.up, 9)],
    ['plane', flag(controls.showPlane)],
    ['sky', flag(controls.skyFollowsPlane)],
    ['points', flag(controls.renderPoints)],
  );
  if (attribute) entries.push(['attribute', attribute]);
  entries.push(
    ['size', rounded(controls.pointSize, 6)],
    ['lod', rounded(controls.lodScaleBase, 6)],
    ['threshold', rounded(controls.pixelErrorThreshold, 6)],
    ['density', rounded(controls.renderDensityPx, 6)],
  );
  if (controls.groundHeight > 0) entries.push(['ground', rounded(controls.groundHeight, 3)]);
  if (controls.limitSpacing) entries.push(['spacing', rounded(controls.minPointSpacing, 6)]);
  entries.push(['virtual', flag(controls.enableVirtualSubtrees)], ['boxes', flag(controls.showBoundingBoxes)]);
  const query = entries
    .map(([key, value]) => `${key}=${encodeURIComponent(value).replace(READABLE, (code) => decodeURIComponent(code))}`)
    .join('&');
  return { url: `${page}?${query}`, withoutConnection };
}

const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const length = (v: Vec3) => Math.hypot(v[0], v[1], v[2]);

export function linkedView(params: URLSearchParams): { view: LinkedView; ignored: string[] } {
  const ignored: string[] = [];
  const read = <T>(key: string, parse: (text: string) => T | undefined): T | undefined => {
    const text = params.get(key);
    if (text === null) return undefined;
    const value = parse(text);
    if (value === undefined) ignored.push(key);
    return value;
  };
  const within =
    ([least, most]: readonly [number, number]) =>
    (text: string) => {
      const value = Number(text);
      return text.trim() !== '' && value >= least && value <= most ? value : undefined;
    };
  const onOrOff = (text: string) => (text === '1' ? true : text === '0' ? false : undefined);
  const vector = (text: string): Vec3 | undefined => {
    const parts = text.split(',').map((part) => (part.trim() === '' ? NaN : Number(part)));
    return parts.length === 3 && parts.every(Number.isFinite) ? [parts[0], parts[1], parts[2]] : undefined;
  };

  const controls: Partial<ViewControls> = {};
  const set = <K extends keyof ViewControls>(key: K, value: ViewControls[K] | undefined) => {
    if (value !== undefined) controls[key] = value;
  };
  const orbiting = read('mode', (text) => (text === 'orbit' ? true : text === 'fps' ? false : undefined));
  set('orbiting', orbiting);
  set(
    'upAxis',
    read('axis', (text) => (/^[0-9]$/.test(text) && Number(text) < UP_AXES.length ? Number(text) : undefined)),
  );
  set('showPlane', read('plane', onOrOff));
  set('skyFollowsPlane', read('sky', onOrOff));
  set('renderPoints', read('points', onOrOff));
  set('pointSize', read('size', within(CONTROL_RANGES.pointSize)));
  set('lodScaleBase', read('lod', within(CONTROL_RANGES.lodScaleBase)));
  set('pixelErrorThreshold', read('threshold', within(CONTROL_RANGES.pixelErrorThreshold)));
  set('renderDensityPx', read('density', within(CONTROL_RANGES.renderDensityPx)));
  set('groundHeight', read('ground', within(CONTROL_RANGES.groundHeight)));
  const spacing = read('spacing', within([Number.MIN_VALUE, Number.MAX_VALUE]));
  if (spacing !== undefined) {
    controls.limitSpacing = true;
    controls.minPointSpacing = spacing;
  }
  set('enableVirtualSubtrees', read('virtual', onOrOff));
  set('showBoundingBoxes', read('boxes', onOrOff));

  const eye = read('eye', vector);
  const target = read('target', vector);
  const up = read('up', vector);
  let camera: CameraView | null = null;
  const given = (['eye', 'target', 'up'] as const).filter((_, at) => [eye, target, up][at] !== undefined);
  if (eye && target && up) {
    const ahead: Vec3 = [target[0] - eye[0], target[1] - eye[1], target[2] - eye[2]];
    if (length(cross(ahead, up)) > 1e-9 * length(ahead) * length(up)) camera = { orbiting: orbiting ?? true, eye, target, up };
  }
  if (!camera) ignored.push(...given);
  return { view: { controls, attribute: params.get('attribute'), camera }, ignored };
}
