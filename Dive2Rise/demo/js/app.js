// Builds the whole stack (model, policies, motion DBs, controllers, director). Shared by the
// browser page (main.js) and the headless Node test (test/headless.mjs).

import { dbFromSession, loadDb, loadJson, loadModel } from './assets.js';
import { K1Sim } from './sim.js';
import { GoalkeeperController } from './goalkeeper.js';
import { Tracker } from './tracker.js';
import { GetupMM } from './getup.js';
import { OmniRef } from './walk.js';
import { Director } from './director.js';
import { StateEstimator } from './estimator.js';

export async function buildApp({ mj, ort, loadBytes, log = console.log, progress = () => {}, seed = 7, noise = true, est = null, estCfg = null }) {
  progress('model');
  const meta = await loadJson(loadBytes, 'assets/meta.json');
  const model = await loadModel(mj, loadBytes);
  const sim = new K1Sim(mj, model, meta);
  // est: null = simulator truth everywhere (original demo); otherwise a StateEstimator mode for
  // the get-up stack's trunk height / linear velocity (see estimator.js)
  if (est) sim.est = new StateEstimator(sim, est, { seed: seed * 31 + 1, ...(estCfg ? { cfg: estCfg } : {}) });
  const session = async (name) => {
    progress(`policy ${name}`);
    const bytes = new Uint8Array(await loadBytes(`assets/${name}.onnx`));
    return ort.InferenceSession.create(bytes, { executionProviders: ['wasm'] });
  };
  const [gkS, getupS, walkS] = [await session('goalkeeper'), await session('getup'), await session('walk')];
  progress('motion databases');
  const getupDb = await loadDb(loadBytes, 'getup_db');
  // walk_db is built from LAFAN1 (non-commercial licence) and is not distributed: build it with
  // tools/export_motions.py (see README). Without it the robot is moved back to its spot after get-up.
  // A walk.onnx packed with tools/pack_walk_db.py carries the DB itself (project page demo).
  let walkDb = await dbFromSession(ort, walkS);
  if (walkDb) log('walk_db: packed in walk.onnx');
  else {
    try { walkDb = await loadDb(loadBytes, 'walk_db'); }
    catch (e) { log(`walk_db not installed (${e.message}); walk-back disabled, the robot is moved back kinematically`); }
  }
  progress('controllers');
  const gk = new GoalkeeperController(sim, gkS, { seed, noise });
  const getupTracker = new Tracker(sim, getupS, 'getup', sim.est || null);
  const walkTracker = new Tracker(sim, walkS, 'walk');
  const getup = new GetupMM(getupDb, getupTracker);
  const omni = walkDb ? new OmniRef(walkDb, walkTracker) : null;
  const director = new Director({ sim, ort, gk, getup, getupTracker, omni, walkTracker, log });
  return { sim, director, gk, getup, omni, meta, model };
}
