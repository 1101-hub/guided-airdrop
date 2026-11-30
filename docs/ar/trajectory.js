/* ===========================================================================
   trajectory.js — the bridge between the model and the room.

   The paths shown in AR are not animations. They are flights of the real
   canopy (the paper's 6-DOF model, ../sixdof.js), computed in the browser at
   load time: scene one steered with no idea of the wind, scene two flown by
   my algorithm (../brain.js MergedBrain), on the same drop.

   Which drop: test drop 66 of the paper's 150 (seed set 1), chosen by a rule
   fixed before looking at the pictures. It is the drop whose two misses sit
   closest to their typical (median) values over all 150 (12.88 m against a
   median 11.53 m; 4.79 m against 4.20 m). Not a best case.

   The only liberty taken is scale. The 23.7 m drop is compressed to 3 m so it
   fits indoors, uniformly in all three axes: squashing one axis more than
   another would change the shape of the trajectory, which is the one thing
   here that must stay honest. The height ruler states the compression.
   =========================================================================== */
import { fly6 } from '../sixdof.js?v=13';
import { MergedBrain, EkfBrain, FixedBrain } from '../brain.js?v=13';

export const TARGET = [20, 10];
export const SETTINGS = {
  wind: [2.4467897833897294, 1.0017508412260157],   // m/s east, north
  height: 23.719679706489135, bias: 11.11636120175364, seed: 10073,
};

export const REAL_H = SETTINGS.height;   // metres, the modelled release height
export const ROOM_H = 3.0;               // metres of actual room it is shown in
export const SCALE = ROOM_H / REAL_H;

/* ---------------------------------------------------------------------------
   Staging.

   Each scene is rotated about the vertical so the drop reads well from where
   the judge stands, and shifted so the target lands where that scene wants it.
   Rotation about vertical is a rigid motion: it moves the whole world, so no
   distance or angle in the trajectory is altered by it.

   The two scenes are anchored differently on purpose, because they are asked
   to do different jobs:

     miss   the judge is a spectator. Everything sits in front of them, the
            package flying away and overshooting into the river, so the whole
            failure is visible without turning round.

     hit    the package comes to the judge. The target sits at their feet and
            the package flies in towards them from across the room.

   That costs nothing in comparability, because the comparison happens inside
   the second scene: it carries the first scene's route as a dashed ghost, in
   its own frame, so the two are seen together rather than remembered.
   --------------------------------------------------------------------------- */
const D = Math.PI / 180;

// Bearing from release to target, in the model's own frame.
const APPROACH = Math.atan2(TARGET[1], TARGET[0]);

export const SCENES = {
  /* Side-on. The flight with no idea of the wind spans 4.5 m in the room,
     which no classroom reliably has along the viewer's line of sight; turned
     broadside it needs that span across the view instead. Shifted so all of
     it sits at least 0.8 m in front of the viewer, centred left to right. */
  miss: { theta: -APPROACH, anchorX: 0.58, anchorZ: -1.84, mode: 'none' },

  /* Two routes at once, with the target 0.7 m in front of the viewer's feet.
     Every rotation was swept: this one keeps all of my algorithm's route in
     front of the viewer (and 74% of scene one's, shown dashed) and lands it
     1.3 m from them. The route that has to be followed end to end is the one
     kept whole. */
  hit:  { theta: 147 * D, anchorX: 0, anchorZ: -0.70, mode: 'merged' },
};

/* ------------------------------------------------------------- the model */
export function windVector() { return SETTINGS.wind; }

/** Run one drop of the real canopy. `mode` is 'none' (steers with no idea of
    the wind), 'merged' (my algorithm) or 'ekf' (the simple wind filter).
    Each drop is deterministic, so it is flown once and remembered. */
const flown = {};
export function runDrop(mode) {
  if (flown[mode]) return flown[mode];
  const brain = mode === 'merged' ? new MergedBrain()
    : mode === 'ekf' ? new EkfBrain() : new FixedBrain([0, 0]);
  return (flown[mode] = fly6(brain, {
    target: TARGET, windTrue: windVector(), height0: SETTINGS.height,
    headingBiasDeg: SETTINGS.bias, seed: SETTINGS.seed,
  }));
}

/* ------------------------------------------------- model frame -> room frame
   Sim (x, y) is a horizontal plane and sim z is altitude. Room axes are
   three.js: x right, y up, z towards the viewer, so the target sits at the
   origin and negative z is in front of them. */
export function makeMapper({ theta, anchorX = 0, anchorZ = 0 }) {
  const c = Math.cos(theta), s = Math.sin(theta);
  return function toRoom(simX, simY, simZ) {
    const dx = simX - TARGET[0], dy = simY - TARGET[1];
    return {
      x: (dx * c - dy * s) * SCALE + anchorX,
      y: simZ * SCALE,
      z: (dx * s + dy * c) * SCALE + anchorZ,
    };
  };
}

/** The full descent as room-space points, plus the landing and the numbers.

    `modeOverride` runs a different drop through this scene's frame — which is
    how the second scene carries the first one's failed route as a ghost. Both
    must be mapped through the same frame or they cannot be compared. */
export function roomPath(scene, modeOverride) {
  const cfg = SCENES[scene];
  const toRoom = makeMapper(cfg);
  const run = runDrop(modeOverride || cfg.mode);

  // 525 steps is more than a tube needs; thin it but always keep the last.
  const step = Math.max(1, Math.round(run.track.length / 220));
  const pts = [];
  for (let i = 0; i < run.track.length; i += step) {
    const [t, x, y, z] = run.track[i];
    pts.push({ ...toRoom(x, y, z), t });
  }
  const last = run.track[run.track.length - 1];
  pts.push({ ...toRoom(last[1], last[2], last[3]), t: last[0] });

  return {
    points: pts,
    landing: toRoom(run.landing[0], run.landing[1], 0),
    target: toRoom(TARGET[0], TARGET[1], 0),
    release: toRoom(run.track[0][1], run.track[0][2], run.track[0][3]),
    miss: run.miss,
    duration: run.tTotal,
    toRoom,
  };
}

/* ------------------------------------------------------------------ river
   Defined in the model's frame, not the room's, so it lands in the same place
   relative to the drop in both scenes. It is laid across the line of travel,
   just past the target: the target stands on the near bank, my algorithm's
   package lands on dry ground, and the uncontrolled package overshoots into
   the water.

   The near bank is placed from the two flights, BANK metres beyond whichever
   of the target and the guided landing is further along the line of travel.
   An earlier version centred a 24 m river on the overshoot; that put the
   target and the guided landing in the water too.

   The water is scenery. Nothing about it is modelled: the model computes the
   trajectory and stops at the ground. */
const BANK = 3.5;            // metres of dry ground between the target and the water
export function riverInRoom(scene, { width = 20, length = 70 } = {}) {
  const toRoom = makeMapper(SCENES[scene]);
  const miss = runDrop('none').landing, hit = runDrop('merged').landing;
  const ux = Math.cos(APPROACH), uy = Math.sin(APPROACH);       // along the line of travel
  const vx = -uy, vy = ux;                                       // across it
  const along = p => (p[0] - miss[0]) * ux + (p[1] - miss[1]) * uy;
  const near = Math.max(along(TARGET), along(hit)) + BANK;       // < 0: short of the overshoot
  if (near > -2) console.warn('river: the overshoot lands within 2 m of the bank');
  const mid = near + width / 2;
  const cx = miss[0] + ux * mid, cy = miss[1] + uy * mid;
  const corners = [];
  for (const [u, v] of [[-1, -1], [1, -1], [1, 1], [-1, 1]])
    corners.push(toRoom(cx + vx * (length / 2) * u + ux * (width / 2) * v,
                        cy + vy * (length / 2) * u + uy * (width / 2) * v, 0));
  return { corners, centre: toRoom(cx, cy, 0) };
}
