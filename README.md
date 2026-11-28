# Trajectory Optimisation for a Steerable Airdrop in Unknown Wind

### Guiding Packages to a Target for Relief Distribution, with No Wind Sensor on Board

## ▶ [**Try it: 1101-hub.github.io/guided-airdrop**](https://1101-hub.github.io/guided-airdrop/)

Drop a package yourself — set the wind, the height and the weight, and watch it steer itself down.
No install, works on a phone.

📄 [**Read the paper (PDF)**](synopsis.pdf) · 1,000 words, IMRaD ·
[**Technical report (PDF)**](report/report.pdf) · proofs, validation record, robustness study

---

A mathematical model of a self-steering parachute that works out the wind with no wind sensor — and the scaling law that decides how accurately any such system can land.

During monsoon floods, relief supplies are dropped from helicopters that cannot land. The packages
drift with the wind and frequently miss — landing in water, in trees, or on the wrong side of a river
from the people waiting for them.

Guided parafoils solve this. Military systems do it at tens of thousands of dollars per unit, and
**open-source hobbyist projects have already shown it can be done for far less** — see
[Prior art](#prior-art). **This is not the first cheap guided parafoil.**

What this project does is derive the whole system from first principles and then ask a question the
existing projects do not: **how accurately can such a thing possibly work, and what decides that?**
The answer turns out to be a single design number, and above a floor set by the sensors it obeys a
scaling law.

The existing projects are devices that fly. This is an analysis of what determines whether they fly
*accurately*.

**[Full explanation of the project and the maths](EXPLAINER.md)**

![Accuracy against wing loading and wind speed](figures/design_chart.png)

---

## Headline results

Simulated over 150 drops not used for tuning — wind 0–3.2 m/s from any direction, release height
20–60 m, compass bias ±12°, GPS noise 0.25 m/s. Every row flies the same conditions.

| Guidance | Median miss | 90th percentile | Within 5 m |
|---|---|---|---|
| No wind estimate (assumes still air) | 9.98 m | 45.86 m | 33% |
| Original weave, EKF | 0.98 m | 9.85 m | 66% |
| Conventional loiter-exit, EKF | 1.02 m | 18.71 m | 71% |
| Model-predictive control, EKF (benchmark) | 0.14 m | 0.44 m | 100% |
| **Out-and-back weave, EKF** | **0.15 m** | **0.44 m** | **99%** |
| Oracle: handed the true wind and an unbiased compass | 0.05 m | 0.25 m | 100% |

**A proof fixed the guidance.** The weave law provably holds distance ÷ remaining path constant, but
the weave as flown drifts into a holding circle that leaves the target at the centre of the
parafoil's own turning circle. Replacing the circle with an out-and-back leg lands closer than the
original weave in 129 of 150 drops and closer than the textbook loiter-exit pattern in 144, level
with online optimal control. The filter estimates the wind to a median error of **0.068 m/s** from
GPS and a compass; estimating it costs 0.07 m against the oracle.

**Slow turns, and the fix: plan one lag ahead.** Every number above assumes the parafoil turns the
instant it is told to. A 1 s turn lag raises the median miss to 7.06 m. A real canopy keeps doing
what it is doing for about one lag after a new command, so the **predictive** law decides from where
the parafoil *will be* one lag from now — predicted from the flight path's measured turn rate — not
where it is. It needs one measured number, the lag, and nothing tuned:

| Turn lag | Out-and-back | MPC | **Predictive out-and-back** |
|---|---|---|---|
| 0.5 s | 2.83 m (90th pct 4.80) | 0.62 m (3.69) | **0.34 m (1.25)** |
| 1.0 s | 7.06 m (10.09) | 3.28 m (8.14) | **0.81 m (1.49)** |
| 1.5 s | 9.56 m (14.18) | 5.64 m (11.48) | **1.67 m (2.69)** |

Median miss on 150 untuned drops; drop by drop it lands closer than MPC in 122 of 150 at 1 s
([`robust.py`](model/robust.py), report §4.6 and §8). Predicting through a delay is a 1957 idea (the
Smith predictor); applying it to this guidance law is, as far as a limited search found, new for
parafoils. On a six-degree-of-freedom model of a real research parafoil (published coefficients),
which skids so that its path lags its yaw by 1.39 s, it improves the median from 11.2 m to 8.9 m;
there the wind filter, which assumes the canopy moves where it points, becomes the limit.

**The merged algorithm: a filter that knows the canopy skids.** A turning canopy does not fly where
its nose points; on that airframe the air meets it 29.5° off the nose at full brake. The merged
algorithm ([`merged.py`](model/merged.py)) adds that to the filter and combines everything above
into one loop, each step answering one way a real canopy differs from the simple model:

1. **Sense:** GPS velocity and the gyro-fused compass heading.
2. **Estimate:** the direction of travel through the air is modelled as heading + compass bias +
   *k* × turn rate, and the skid coefficient *k* is a filter state, learned in flight.
3. **Adapt:** two such filters run side by side, one for steady air and one that also tracks gusts
   (an Ornstein–Uhlenbeck process); Bayes' rule on each filter's prediction errors weights them.
4. **Forecast:** a gust seen now is expected to die away, so the guidance plans with
   mean + gust × τ(1 − e^(−T/τ))/T, the average wind over the time to go *T*.
5. **Predict:** decide from where the parafoil will be one turn lag from now.
6. **Plan:** the out-and-back law.

| 6-DOF airframe, 150 untuned drops | Steady wind | Gusts + shear |
|---|---|---|
| EKF + predictive law (above) | 8.88 m (90th pct 17.58) | 9.63 m (18.02) |
| Skid-aware filter + predictive law | 4.71 m (11.94) | 6.29 m (14.23) |
| **Merged algorithm** | **4.49 m (11.91)** | **5.32 m (11.92)** |
| Oracle: true wind, steering on the nose | 6.68 m (10.38) | 7.70 m (12.64) |

It lands closer than the EKF in 110 of 150 drops, and a second untuned set of 150 agrees (8.37 →
2.97 m). The two corrections need each other: the skid filter without the predictive law gives
10.94 m, with it 4.71 m. Holding *k* at the sign-reversed value gives 13.45 m, so the learned number
is doing real work. On the kinematic model, which does not skid, the merged algorithm costs nothing
in steady wind (0.17 m against 0.15 m) and cuts the gusty 90th percentile from 4.83 to 3.91 m.

As far as a literature search found, published parafoil wind filters treat sideslip as small; a
filter state for skid per unit turn rate was not found. The caveats are in the
[technical report](report/report.pdf) §9:
- the 29.5° skid comes from published coefficients, not flight data;
- the learned *k* depends on the turn-rate filter, so it is an effective coefficient rather than
  a direct sideslip measurement;
- the gust layer's gain is in the mean and the tail, not the median.

> **Superseded.** Earlier versions of this repository reported a median of 0.53 m. Checking against
> the oracle exposed defects in that version, including a compass correction applied with the wrong
> sign; the [technical report](report/report.pdf) §9 lists them, and each now has a regression test.

---

## The mathematics

### 1. Descent physics — `model/parafoil.py`

A parafoil is a wing, so it glides rather than falling. Its behaviour is set almost entirely by
**wing loading** (payload mass divided by canopy area):

```
airspeed     v ~ sqrt(loading)
turn radius  R ~ v^2 ~ loading        (rises linearly)
sink rate      ~ v ~ sqrt(loading)
```

The hard constraint is **wind penetration**. If airspeed is below wind speed, the parafoil is blown
backwards no matter what the guidance commands. That is geometry, not a software problem.

### 2. Dubins paths — `model/dubins.py`

A parafoil cannot turn sharply, so a straight line to the target is usually unavailable. Dubins
proved in 1957 that the shortest legal route is **always one of exactly six shapes** — turn-straight-turn
in the four left/right combinations, plus two all-curve cases. An infinite-dimensional problem
("what is the best possible curve?") collapses to picking the smallest of six numbers.

All six are implemented and verified against step-by-step integration to **1e-12 m**.

### 3. Guidance — `model/guidance.py`

Sink rate is constant, so **time aloft is fixed the moment it is released**. Two things follow:

- **The wind stops being complicated.** In time `t` the air mass slides downwind by exactly `wind*t`,
  so shifting the target upwind by that much turns it into a no-wind problem. No iteration.
- **Path length is fixed too**, at `airspeed * t`. So the goal is not the *shortest* route — it is a
  route of **exactly the right length**. If the direct path is shorter than the budget, height must
  be deliberately wasted. Real precision airdrop calls this *energy management*.

The controller flies at an angle to the target, chosen so the path stretches by exactly the required
factor:

```
cos(alpha) = distance / budget
```

Need 20% more path? Fly 33.6° off. Held exactly, this law keeps `distance / budget` constant for the
whole descent: alpha never changes and the track is a logarithmic spiral that arrives exactly at
touchdown (`model/spiral.py` proves it). Flown as a swing from side to side, though, it closes at
`sin(alpha)/alpha` instead of `cos(alpha)` and drifts into a holding circle. So when there is too
much height, the flight controller flies straight *away* from the target and back instead, and
aims at a gate three turn radii short of the target to leave a straight final approach. While the
wind estimate is still uncertain it circles rather than start that straight leg, since a straight
leg cannot reveal the wind.

This structure — burn height away from the target, come back on a straight final into the wind — is
the established terminal pattern of guided parafoils (see [Prior art](#prior-art)). What the proof
adds is the reason a simple weave cannot do the same job.

### 4. Wind estimation — `model/ekf.py`

```
ground velocity = air velocity + wind    =>    wind = ground velocity - air velocity
```

An Extended Kalman Filter with state `[wx, wy, airspeed, compass bias]`. The bias term is what makes
it genuinely nonlinear; with a perfectly known heading the problem would be linear. The compass is
fused with a rate gyro before anything uses it, and the filter starts from the first GPS reading.
`windbound.py` derives, in closed form, the best accuracy *any* filter can reach from a given set of
headings, with a known compass, a biased one, or none.

**Observability is the interesting part.** On a single heading, wind and airspeed error are
indistinguishable — a 1 m/s headwind looks exactly like flying 1 m/s slower. Turning separates them,
because the wind stays fixed in the world frame while the airspeed contribution rotates.

And the parafoil is already turning constantly, because that is how the guidance burns excess height.
**The manoeuvre that manages energy is the same one that makes the wind observable.**

### 5. Design chart — `model/design.py`

Combining the wind-penetration floor with the turn-radius accuracy ceiling:

```
loading needed to beat wind W   ~  W^2
best achievable turn radius     ~  W^2
```

Measured in turn radii, the misses across wing loadings agree within a factor of 2 (0.05–0.07 R in
the operating band), against 3–5× in metres; below about 0.15 m a floor set by the sensors takes
over. **Above that floor, accuracy is capped roughly by the square of the wind speed you design
for.** So the correct design is the *lightest* one that still penetrates the expected wind with a
margin — over-building for wind you will not meet costs accuracy on every drop.

Usefully, wing loading is tunable on the day: the canopy is fixed once bought, but ballast is not.

---

## Bugs the checks caught

All were found by checks written to be capable of failing. The four found in November 2026 came
from one question: *why does the oracle, handed the true wind, land further from the target than
the filter that has to guess it?* That should be impossible, and it was.

- **Compass correction applied with the wrong sign.** The filter learned the bias correctly; the
  simulator subtracted it instead of adding it, doubling a 10° compass error to 19°.
- **Touchdown measured one step late,** adding up to 0.25 m — as large as the misses themselves.
- **Raw compass samples in the guidance loop.** Each noisy sample could trigger the weave's turn
  early, so the oracle landed 0.4 m short on average. Fusing the compass with a gyro fixed it.
- **Filter divergence on an early hard turn,** fixed by starting the wind estimate from the first
  GPS reading.

Each has a regression test in [`tests/test_model.py`](tests/test_model.py). The two earlier ones:

- **Dubins LRL.** The closed-form segment lengths were compared against actually stepping along the
  path. The final-arc term had dropped a minus-t and doubled p: a 13 m position error and 120° of
  heading error.
- **Energy management is discontinuous.** Path length versus approach distance *jumps* — by nearly
  one full turning circle — when the optimal Dubins type switches. Bisection was bracketing across
  the cliff and converging on its edge. Candidates are now verified after the root-find, and loiter
  circles fill the gaps.

The flight controller itself took four iterations. Following a precomputed plan open-loop failed
because the loiter circles were computed but never flown. Pure weaving failed with large excess
height — it sailed over the target at 6 s with 20 m still to lose. Adding the orbit phase fixed that,
and charging the alignment turn to the budget (Dubins length rather than straight-line distance)
fixed the rest.

---

## Layout

```
model/
  parafoil.py    descent physics, wing loading, wind penetration
  dubins.py      six shortest-path types, verified exact
  guidance.py    air-frame transform, energy management, the out-and-back flight controller
  sim.py         full descent with realistic sensor noise
  ekf.py         wind, airspeed and compass bias from GPS alone
  spiral.py      proof that the weave holds d/budget constant; the drift; the fix, tested
  windbound.py   the best wind estimate any filter can reach, in closed form
  circlefit.py   compass-free wind estimation by fitting the velocity circle
  montecarlo.py  the paper's results table
  tune.py        the tuning record: every tuned setting, chosen on separate drops
  tracks.py      the paper's Figure 2
  design.py      the design chart (the paper's Figure 3)
  collapse.py    miss distance measured in turn radii, across wing loadings
  optctrl.py     online optimal control (MPC), the benchmark
  sixdof.py      six-degree-of-freedom parafoil (published Snowflake coefficients)
  robust.py      turn lag and the 6-DOF airframe (the paper's Figure 4)
  merged.py      the merged algorithm: skid-aware filter bank, gust forecast (the paper's Figure 5)
report/          the technical report; make_numbers.py fills it from the run logs
tests/           regression tests; tests/port checks the web model against Python
figures/*_run.log  every number in the paper, as printed by the script that made it
```

```bash
pip install -r requirements.txt
cd model && python montecarlo.py 150 1     # the paper's table
cd .. && python -m unittest discover tests # the regression tests
python tests/port/gen.py && node tests/port/check.mjs   # web model == Python
```

## Prior art

Guided parafoils are a solved problem at several price points. Anyone building one should know this
list, and this project makes no claim to be first.

| | What it is |
|---|---|
| **[ParaDrone](https://hackaday.io/project/176779-paradrone-autopilot-for-parachutes)** | Open-source autopilot for parachutes and paragliders. Servos pull the left and right brake toggles, runs on an Arduino-class microcontroller, and **plans with Dubins paths** — the same mechanical and algorithmic approach used here. [Flight manual](https://paradr.one/ParaDrone.pdf). |
| **[R2Home](https://hackaday.com/2021/01/07/gps-guided-parachutes-for-high-altitude-balloons/)** | Open-source GPS-guided parachute for returning high-altitude balloon payloads. Teensy 4.1, GPS, digital compass. |
| **[NPS Snowflake](https://nps.edu/web/adsc/snowflake)** | Naval Postgraduate School research platform for miniature precision airdrop. Slegers & Yakimenko (2009, AIAA 2009-2958) give its 6-DOF model — used here in `sixdof.py` — and fly it on a loiter, downwind leg and into-wind final approach. |
| **Rademacher et al. (2009)** | *J. Guidance, Control, and Dynamics* 32(6). Dubins path planning with altitude as the independent variable and an "altitude margin" of spare energy — the same fixed-path-budget idea as here. |
| **Hollister et al. (1989)** | *Lincoln Laboratory Journal* 2(3). Wind from the circle traced by a turning aircraft's ground velocity — the idea behind `circlefit.py`. |
| **JPADS** | The military systems, at tens of thousands of dollars per unit. |

The mechanical architecture (two servos on the brake lines), Dubins path planning, the fixed path
budget, the out-and-back landing pattern, circle-fit wind estimation and the relief application are
all established. What this project adds is the **analysis**: why a simple weave fails (a proof), how
well the wind can be known at all (closed-form bounds), how accuracy depends on wing loading and wind
speed, how much of it survives a realistic airframe, and a wind filter that learns how much the
canopy skids.

## Status

Model complete. Hardware next — the design chart determines the canopy size, payload mass and
minimum release height, so the parts list follows from the maths rather than from guesswork. The
first flight test should measure the canopy's turn lag, and log GPS velocity and compass heading
through left and right turns, which measures its skid: the robustness study says these two decide
whether the simulated accuracy carries over.

## Licence

Code MIT. Documentation CC BY 4.0.
