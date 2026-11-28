import fs from 'node:fs';
import { OutAndBackGuidance, WindEKF } from '../../docs/physics.js';
import { fileURLToPath } from 'node:url';
const HERE = fileURLToPath(new URL('.', import.meta.url));
const D = JSON.parse(fs.readFileSync(HERE + 'port.json', 'utf8'));
let same = 0, maxA = 0;
D.states.forEach((st, i) => {
  const g = new OutAndBackGuidance(D.p); g.side = st.side; g.windSigma = st.sig;
  const c = g.command(st.s, [20, 10], st.w, st.h);
  if (c.turn === D.py[i][0] && g.side === D.py[i][2]) same++;
  maxA = Math.max(maxA, Math.abs(c.alpha - D.py[i][1]));
});
console.log(`guidance: turn and side identical in ${same}/${D.states.length}; max |alpha diff| ${maxA.toExponential(1)}`);
let worst = 0, worstS = 0;
D.seqs.forEach(q => {
  const f = new WindEKF(q.va0);
  q.meas.forEach(([hm, vx, vy]) => f.update(hm, [vx, vy], 0.05));
  f.x.forEach((v, i) => { worst = Math.max(worst, Math.abs(v - q.x[i])); });
  worstS = Math.max(worstS, Math.abs(f.windSigma() - q.sig));
});
console.log(`EKF: ${D.seqs.length} sequences of 300 updates; largest state difference ${worst.toExponential(2)}, sigma difference ${worstS.toExponential(2)}`);
