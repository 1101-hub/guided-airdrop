// The site's 6-DOF canopy and brains against the paper's Python (gen6.py).
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import { fly6 } from '../../docs/sixdof.js?v=13';
import { MergedBrain, EkfBrain, FixedBrain } from '../../docs/brain.js?v=13';

const HERE = fileURLToPath(new URL('.', import.meta.url));
const ref = JSON.parse(fs.readFileSync(HERE + 'six.json', 'utf8'));
let worst = 0, n = 0;
for (const c of ref) {
  const o = { target: [20, 10], windTrue: c.wind, height0: c.h, seed: 1,
              gpsNoise: 0, headingNoiseDeg: 0, gyroNoiseDeg: 0 };
  const runs = { ekf: [new EkfBrain(), c.bias], merged: [new MergedBrain(), c.bias],
                 oracle: [new FixedBrain(c.wind), 0], none: [new FixedBrain([0, 0]), c.bias] };
  for (const [k, [brain, bias]] of Object.entries(runs)) {
    worst = Math.max(worst, Math.abs(fly6(brain, { ...o, headingBiasDeg: bias }).miss - c[k]));
    n++;
  }
}
console.log(`6-DOF: ${n} noise-free flights (4 brains x ${ref.length} drops); ` +
            `largest miss difference from the Python ${worst.toExponential(2)} m`);
if (worst > 1e-9) process.exit(1);
