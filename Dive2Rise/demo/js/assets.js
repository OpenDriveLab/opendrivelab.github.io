// Asset loading shared by the browser page and the Node test harness.
// `loadBytes(relPath) -> Promise<ArrayBuffer>` is injected (fetch in the browser, fs in Node).

function halfToFloat(h) {
  const s = (h & 0x8000) >> 15;
  const e = (h & 0x7c00) >> 10;
  const f = h & 0x03ff;
  let v;
  if (e === 0) v = f * 2 ** -24;
  else if (e === 31) v = f ? NaN : Infinity;
  else v = (1 + f / 1024) * 2 ** (e - 15);
  return s ? -v : v;
}

function decodeArray(buf, a) {
  const n = a.shape.reduce((x, y) => x * y, 1);
  switch (a.dtype) {
    case 'float32': return new Float32Array(buf, a.offset, n);
    case 'int32': return new Int32Array(buf, a.offset, n);
    case 'uint8': return new Uint8Array(buf, a.offset, n);
    case 'float16': {
      const src = new Uint16Array(buf, a.offset, n);
      const out = new Float32Array(n);
      for (let i = 0; i < n; i++) out[i] = halfToFloat(src[i]);
      return out;
    }
    default: throw new Error(`unsupported dtype ${a.dtype}`);
  }
}

/**
 * Undo gzip on an asset stored compressed under its usual name (the hosted project page stores the large binaries
 * this way: a smaller repository, and compressed transfer even from hosts that do not gzip on the fly). Plain files
 * pass through: none of the asset formats (onnx, mjb, glb, json, DB bin) starts with the gzip magic 1f 8b 08.
 */
export async function maybeGunzip(buf) {
  const b = new Uint8Array(buf, 0, Math.min(3, buf.byteLength));
  if (b[0] !== 0x1f || b[1] !== 0x8b || b[2] !== 0x08) return buf;
  const stream = new Blob([buf]).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Response(stream).arrayBuffer();
}

/**
 * The walk DB packed into walk.onnx by tools/pack_walk_db.py (constant outputs walkdb_*), or null if the
 * model has none. Runs the model once with zero inputs and fetches only the walkdb_* outputs.
 */
export async function dbFromSession(ort, session) {
  if (!session.outputNames.includes('walkdb_meta_json')) return null;
  const feeds = {};
  for (const [name, shape] of Object.entries(WALK_INPUTS)) feeds[name] = new ort.Tensor('float32', new Float32Array(shape.reduce((x, y) => x * y, 1)), shape);
  const names = session.outputNames.filter((n) => n.startsWith('walkdb_'));
  const out = await session.run(feeds, names);
  const meta = JSON.parse(new TextDecoder().decode(out.walkdb_meta_json.data));
  const arrays = {};
  const shapes = {};
  for (const a of meta.arrays) {
    const t = out[`walkdb_${a.name}`];
    let d = t.data;
    if (a.dtype === 'float16') {
      if (d instanceof Uint16Array) { const f = new Float32Array(d.length); for (let i = 0; i < d.length; i++) f[i] = halfToFloat(d[i]); d = f; }
      else d = Float32Array.from(d);   // Float16Array where the runtime has it
    }
    arrays[a.name] = d;
    shapes[a.name] = a.shape;
  }
  return { meta, arrays, shapes };
}
const WALK_INPUTS = { rep_state: [1, 54], content: [1, 440], root_quat: [1, 4], target_quat: [1, 10, 4] };

/** A motion DB written by tools/export_motions.py: {meta, arrays: {name: TypedArray}, shapes}. */
export async function loadDb(loadBytes, name) {
  const meta = JSON.parse(new TextDecoder().decode(await loadBytes(`assets/${name}.json`)));
  const buf = await loadBytes(`assets/${name}.bin`);
  const arrays = {};
  const shapes = {};
  for (const a of meta.arrays) {
    arrays[a.name] = decodeArray(buf, a);
    shapes[a.name] = a.shape;
  }
  return { meta, arrays, shapes };
}

export async function loadJson(loadBytes, path) {
  return JSON.parse(new TextDecoder().decode(await loadBytes(path)));
}

/** Read the MJB into the MuJoCo virtual FS and build MjModel/MjData. */
export async function loadModel(mj, loadBytes) {
  const bytes = new Uint8Array(await loadBytes('assets/k1_scene.mjb'));
  try { mj.FS.mkdir('/work'); } catch (e) { /* exists */ }
  mj.FS.writeFile('/work/k1_scene.mjb', bytes);
  const vfs = new mj.MjVFS();
  const model = mj.MjModel.from_binary_path('/work/k1_scene.mjb', vfs);
  return model;
}
