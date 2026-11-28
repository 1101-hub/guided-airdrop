# Trajectory Optimisation for a Steerable Airdrop in Unknown Wind

### Guiding Packages to a Target for Relief Distribution, with No Wind Sensor on Board

---

## What this project is, and the maths behind it

Written to be read start to finish. Assumes school algebra and trigonometry — if you can solve a
quadratic and you know what sine and cosine mean, you have enough. Everything else is built up here.

---

## The one-paragraph version

When floods cut villages off, relief supplies are dropped from helicopters that cannot land. The
packages drift with the wind and miss. Guided parafoils fix this — militaries have used them for
decades, and open-source hobbyist projects have already built cheap ones. **This project is not the
first.** What it does is derive the whole system from first principles and then work out something
the existing projects do not publish: **how accurately such a thing can possibly land, and what
decides that.** The answer comes down to one design number and a clean scaling law.

---

# Part 1 — The problem

Every monsoon, parts of Kerala, Assam and Bihar go under water. Roads disappear. Villages are cut off
for days.

Relief flies in by helicopter, but there is often nowhere dry and solid to land. So the crew pushes
the supplies out of the door and hopes.

They miss. Packages land in floodwater, in trees, on the wrong side of a river from the people who
need them. Food is ruined, medicine is lost, and someone has to wade out and risk their life
retrieving it.

The military answer is **JPADS** — a parachute with a GPS and motors that steer it to a target. It
works well and costs tens of thousands of dollars per unit, because it was built for armies.

## What this project is not

It would be tidy to write "and there is no cheap version, so I built one". **That would be false, and
I checked before publishing it.**

Cheap guided parafoils exist and are open source:

- **[ParaDrone](https://hackaday.io/project/176779-paradrone-autopilot-for-parachutes)** pulls the
  brake toggles with servos, runs on an Arduino-class chip, and plans with **Dubins paths** — the
  same mechanical and algorithmic approach used here, arrived at independently.
- **[R2Home](https://hackaday.com/2021/01/07/gps-guided-parachutes-for-high-altitude-balloons/)**
  does the same for returning high-altitude balloon payloads.
- **[NPS Snowflake](https://nps.edu/web/adsc/snowflake)** is the research platform, landing within
  3 m of target from 3,000 ft.

So the hardware idea, the algorithm and the application are all taken.

## What it is

Those projects are **devices that fly**. None of them publishes an answer to the question a designer
actually has to ask first:

> **Given a canopy this size, a payload this heavy, and this much wind — how close can it possibly
> land, and why?**

That is what this project works out. It derives the flight physics, the guidance and the wind
estimation from scratch, and then maps accuracy across the whole design space. The result is a
scaling law:

```
best achievable accuracy  ∝  (design wind speed)²
```

which says something about the *class* of systems rather than about one more instance of one. It also
says something useful and slightly counterintuitive: building for more wind than you will actually
meet makes every drop worse.

Being clear about this matters. A project that claims to be first and is not gets dismantled by the
first person who has heard of ParaDrone. A project that says "here is the prior art, and here is the
question it leaves open" does not.

---

# Part 2 — How a parafoil flies

## It glides, it does not fall

A round parachute just falls slowly. A **parafoil** is a wing made of cloth: two layers sewn into
cells that are open at the front, so air rams in and inflates them into an aerofoil shape.

Because it is a wing, it **glides**. It travels forwards as it comes down. That forward motion is
the entire reason steering is possible — something that only falls straight down cannot be aimed.

Useful fact: a foil kite *is* a parafoil. Same construction, same physics. The only difference is
that a kite is anchored to the ground and a parafoil carries its payload with it. So the thing you
buy is a small foil kite, and you hang your electronics under it.

## Glide ratio

The number that describes how good a wing is:

```
E  =  lift / drag  =  C_L / C_D
```

It is also, and this is the intuitive version, **how far forward it travels per metre it drops**. A
glide ratio of 3 means 3 metres forward for every 1 metre down. Competition sailplanes reach 50.
Small parafoils manage about 3.

So from height `h`, the furthest it can possibly reach is about `E × h`. From 30 m with E = 3, that
is 90 m of range. That circle of reachable ground is what the guidance works inside.

## Wing loading — the one number that decides everything

Here is the most important idea in the hardware design.

The wing has to hold up the weight. Lift is

```
L = ½ ρ v² S C_L
```

where ρ is air density, v is speed, S is canopy area and C_L is the lift coefficient. Setting lift
equal to weight `mg` and solving for speed:

```
v = sqrt( 2 m g / (ρ S C_L) )   =   sqrt( 2 g / (ρ C_L) )  ×  sqrt( m / S )
```

Look at what survives: **only the ratio `m/S`**. Not the mass on its own, not the area on its own.
That ratio is called **wing loading**, in kg/m².

This is a real, checkable prediction, and the model confirms it: a 1 m² canopy carrying 1.2 kg
behaves *identically* to a 0.5 m² canopy carrying 600 g. Both are 1.2 kg/m². Same speed, same sink
rate, same turn radius.

It also means you have a free choice of canopy size, as long as you pick the payload to match.

## The wind triangle

This is just vector addition, but it is worth being explicit because everything later depends on it.

```
velocity over the ground  =  velocity through the air  +  wind
```

The parafoil always moves at speed `v` through the air, in whatever direction it is pointing. The air
itself is moving. Add the two vectors and you get where it actually goes.

Consequence: **the direction it points is not the direction it travels.** Point north in a westerly
wind and you go north-east. All the guidance maths is really about handling this properly.

## Wind penetration — a hard wall

Now the constraint that decides whether the project works at all.

Fly straight into the wind. Ground speed is `v − W`, where W is the wind speed. If `W > v`, that is
**negative**. You are going backwards over the ground while pointing directly into the wind.

There is no steering strategy that fixes this. No control algorithm, no clever filter. It is
geometry: if the air is moving faster than you can move through it, you go where the air goes.

**So airspeed must exceed the wind speed, always.** And since `v ∝ sqrt(m/S)`, that sets a *minimum*
wing loading:

```
loading needed to beat wind W    ∝    W²
```

A 300 g payload on a 1 m² canopy flies at 2.3 m/s and cannot cope with a 3 m/s breeze. A 1.2 kg
payload on the same canopy flies at 4.5 m/s and can. **Heavier is better here** — which is the
opposite of most people's instinct.

---

# Part 3 — The key simplification

This is the idea that makes the whole problem tractable, and it is worth understanding properly
because everything downstream rests on it.

## Time aloft is fixed at the moment of release

A parafoil descends at a constant sink rate — it settles into steady flight almost immediately and
stays there. So

```
time to the ground  t = height / sink rate
```

and **it does not matter how it flies.** Turn, go straight, spiral, weave — it lands at the same
moment. The clock starts at release and cannot be changed.

Two large consequences follow.

## Consequence 1 — the wind stops being complicated

Over time `t`, the whole body of air slides downwind by exactly `wind × t`.

So instead of solving a hard problem with wind in it, do this: **shift the target upwind by
`wind × t`, and solve the easy no-wind problem instead.**

```
target in the air frame  =  real target  −  wind × t
```

Fly to that shifted point through the air, and the drifting air delivers you to the real target. This
is a **change of reference frame** — the same trick as describing a person walking on a moving train
from the train's point of view instead of the platform's.

What makes it clean here is that `t` is known exactly. In most guidance problems the time of flight
depends on the route you choose, so you have to guess, solve, re-guess. Here there is nothing to
iterate.

## Consequence 2 — the path length is fixed too

If time aloft is fixed and airspeed is fixed, then the distance flown *through the air* is fixed:

```
path budget  =  airspeed × t
```

You will fly exactly that far, no more and no less. And that leads somewhere genuinely surprising.

---

# Part 4 — Dubins paths

## The problem

You are at a point, pointing in some direction. You want to reach another point. You can only go
forwards, and you cannot turn tighter than some radius `R`.

What is the shortest route?

A straight line usually is not available — it would require turning on the spot at each end. So the
answer must be some mix of turning and going straight. But there are infinitely many possible curves.
How do you search them all?

## The theorem

In 1957 Lester Dubins proved you do not have to. The shortest path is **always one of exactly six
shapes**:

```
LSL    left turn,  straight, left turn
LSR    left turn,  straight, right turn
RSL    right turn, straight, left turn
RSR    right turn, straight, right turn
RLR    right, left, right      (all arcs, no straight section)
LRL    left, right, left
```

That is the complete list. Not "a curve some optimiser found" — six named shapes, each with a
closed-form formula you can write down.

So the algorithm is: compute all six, throw away the ones that are geometrically impossible for this
pair of points, take the shortest survivor.

**An infinite-dimensional problem collapses to picking the smallest of six numbers.** That is one of
the most satisfying results in the whole project.

## Why only six

The intuition: to be shortest, you should never turn when you do not have to, and you should never
turn more than you have to. That means every segment is either a maximum-rate turn or a straight
line. Then a bit of case analysis shows only these six orderings can ever win.

## How we know the implementation is right

The formulas are fiddly and easy to get wrong. So there is a test:

1. Use the closed-form formulas to get the three segment lengths.
2. Separately, *actually fly the path* — step along it in tiny increments, turning left, going
   straight, or turning right as the plan says.
3. Check that step-by-step flying finishes where the formula said it would.

If the maths and the flying agree, both are almost certainly right.

**On the first run they did not agree.** The error was 13 m in position and 120° in heading. Testing
each of the six types separately showed five were exact and **LRL** was wrong: my formula for the
final arc had dropped a term. Fixed, and all six now agree to `1e-12` m.

That is the whole argument for writing tests that *can* fail. A test that always passes tells you
nothing.

---

# Part 5 — Energy management

## You do not want the shortest path

Here is the twist that makes this more than a textbook Dubins exercise.

Suppose the direct route to the target is 60 m, but your path budget is 100 m. What happens?

You arrive over the target having flown 60 m — with 40 m of flying still left, which means you are
still up in the air. And then you drift while you come down, and you miss.

**You needed a route of exactly 100 m.** The extra 40 m must be deliberately wasted. Real precision
airdrop calls this **energy management**, because height is stored energy and you have too much of it.

## The trick: fly at an angle

Here is the neat bit. If you fly at an angle `α` off the direct line, your path is longer than the
direct line by exactly `1/cos(α)`.

Why: travelling distance `L` at angle α closes only `L·cos(α)` of the gap. To close a gap of `d` you
must fly `d / cos(α)`.

So to stretch a route of length `d` into a budget `B`, choose:

```
cos(α) = d / B          α = arccos( d / B )
```

- Need 20% more path? `cos α = 1/1.2`, so `α = 33.6°`.
- Need double? `α = 60°`.

Then weave from side to side at that angle so you stay roughly on the line while burning the excess.

It is tempting to say that as height runs out `d/B` rises toward 1 and `α` falls to zero, so the
weave straightens into a final approach by itself. **That is false.** [Part 10](#part-10--proof-the-weave-holds-a-ratio-constant)
proves the law holds `d/B` exactly constant, so `α` never changes, and shows what that means for the
weave as it is actually flown.

## When weaving is not enough

If you have a *lot* of spare height, α approaches 90° — flying perpendicular, making no progress. In
practice you have to cap it, and once capped the weave still closes on the target slowly.

That caused a real failure. With the cap at 75°, the parafoil still approached at `cos(75°) = 26%` of
its speed, **reached the target at 6 seconds with 20 m of height still to lose**, sailed over the top,
and spent the rest of the flight chasing it from the far side. Consistent 19 m miss.

The fix is a second mode: when there is too much height even for the steepest weave, **orbit**. Circle
around the target, making exactly zero net progress, until the numbers come good. Then the same
inequality that put you into the orbit takes you out of it:

```
d / budget  <  cos(α_max)     →   orbit
d / budget  ≥  cos(α_max)     →   weave in
```

One comparison, two behaviours, no mode-switching code.

This orbit turned out to be a trap, and the parafoil no longer uses it. [Part 10](#part-10--proof-the-weave-holds-a-ratio-constant)
shows why the weave drifts into the orbit and what replaced it.

## One more subtlety: charge the turn

A last bug worth knowing about. The energy calculation originally used the **straight-line distance**
to the target — which pretends you are already pointing the right way.

You usually are not. If you are released facing the wrong direction you may need most of a half-circle
just to come round, and that turn is path length you have to spend.

So the calculation now uses the **Dubins length** instead, which includes the cost of turning. Before
that fix, the guidance would see a small `d/budget`, conclude it had height to burn, and weave at 63°
while *also* turning 131° to get on the bearing. By the time it was aligned the budget was gone.

## And a genuine mathematical oddity

While building this, something unexpected turned up. Plot path length against how far back you put
the final approach point, and the curve **jumps** — discontinuously, by almost exactly one full
turning circle.

The reason: as the approach point slides backwards past the vehicle, the *type* of Dubins path that
is shortest suddenly switches (LSR to LSL, say), and the new type has to fit in an extra turn.

The consequence is that **some path lengths are simply not achievable** by stretching the approach —
there are gaps. That broke the first root-finder, which bracketed across the jump and converged on the
edge of the cliff instead of a real solution. Loiter circles are what fill the gaps, since each one
shifts the whole reachable set by exactly one loop.

---

# Part 6 — The Kalman filter

This is the mathematically richest part of the project, and it is the part that produced the headline
result. Let me build it from nothing.

## The basic idea

From the wind triangle:

```
ground velocity = air velocity + wind
```

Rearrange:

```
wind = ground velocity − air velocity
```

- **Ground velocity** comes from GPS. It tells you how fast you are moving over the earth.
- **Air velocity** you know from your own design — you fly at speed `v` (from wing loading) in the
  direction the compass says you are pointing.

Subtract them and you have the wind. **No wind sensor required.**

## So why do we need a filter?

Because every term on the right is imperfect:

- **GPS velocity is noisy** — a few tenths of a m/s, jittering constantly.
- **The compass has a bias.** Magnetic declination differs from true north, and there are servos, a
  battery and wiring sitting centimetres away from it. Being 10° out is entirely normal.
- **True airspeed is not exactly the design value.** The canopy stretches, the payload is not exactly
  what you planned.
- **The wind itself gusts** and changes with height.

Subtract two noisy vectors and you get a noisy answer that jumps around uselessly. Worse, a compass
bias produces a *systematic* error that never averages out.

A **Kalman filter** blends many measurements over time — and, crucially, estimates the compass bias
and the true airspeed *at the same time* as the wind.

## What the filter holds

The **state** — the list of things it is trying to know:

```
x = [ wx, wy, va, b ]

wx, wy   the wind vector, m/s
va       true airspeed, m/s
b        compass bias, radians
```

Four unknowns, estimated from a GPS and a compass.

Alongside the state it keeps a **covariance matrix** `P`, which is its own estimate of how wrong it
might be. Large P means "I am not confident"; small P means "I am fairly sure". This is what makes a
Kalman filter different from a simple average: **it tracks its own uncertainty.**

## The two steps

A Kalman filter alternates between two steps forever.

**Predict.** Guess how the state changes over time. Here the model is "everything stays roughly the
same", so the state is unchanged — but the *uncertainty grows*, because time has passed and the wind
may have shifted:

```
P ← P + Q·dt
```

`Q` is the process noise: how fast each quantity genuinely drifts. Wind gets a large value (gusts,
wind shear); airspeed and compass bias get tiny ones, because they are essentially constant. That
choice matters — it is what lets the filter keep refining the bias instead of forgetting it.

**Update.** A GPS reading arrives. Compare it against what the current estimate *predicts* you should
see:

```
predicted ground velocity:
    h(x) = [ va·cos(θ + b) + wx ,
             va·sin(θ + b) + wy ]

innovation:   y = measured − predicted
```

The innovation is the surprise. If it is zero, your estimate already explained the measurement and
nothing changes. If it is large, something is wrong and the state must move.

**How far to move** is the Kalman gain `K`, and this is the heart of it:

```
K = P Hᵀ (H P Hᵀ + R)⁻¹
```

In words: **weigh your own uncertainty against the sensor's.** If you are very unsure (P large) and
the GPS is good (R small), K is large and you jump most of the way to the measurement. If you are
confident and the sensor is noisy, K is small and you barely move. It automatically finds the right
trade-off, and it updates that trade-off every single step.

## Why "extended"

Look at `h(x)` again. It contains `cos(θ + b)` — the state variable `b` sits inside a cosine. That is
**nonlinear**, and the standard Kalman filter assumes everything is linear.

The Extended Kalman Filter handles this by **linearising**: at each step, work out how much the
prediction would change for a small change in each state variable. That is the **Jacobian** — a
matrix of partial derivatives:

```
H = ∂h/∂x =  [ 1  0   cos(θ+b)   −va·sin(θ+b) ]
             [ 0  1   sin(θ+b)    va·cos(θ+b) ]
```

Read the first row: changing `wx` by 1 changes the predicted eastward velocity by 1. Changing `va` by
1 changes it by `cos(θ+b)`. Changing the bias `b` a little changes it by `−va·sin(θ+b)`. Each entry
is "how sensitive is this prediction to this unknown".

Then you use the ordinary Kalman equations with `H` in place of the linear model. It is an
approximation — valid because the errors are small enough that the curve looks straight nearby.

Worth being honest about: with a perfectly known heading, this problem is *linear* and a plain Kalman
filter would do. **The compass bias is what genuinely makes it an EKF** — and the bias is real.

## Observability — the most interesting idea here

Here is a question that looks like it should have an obvious answer, and does not.

Fly on a fixed heading with a 1 m/s headwind. Now instead fly the same heading with no wind, but 1 m/s
slower through the air. **What does the GPS see?**

Exactly the same thing. Ground speed 1 m/s lower than expected, in both cases.

The two explanations are **indistinguishable**. No amount of data collected on that one heading can
separate them, because they produce identical measurements. The system is *unobservable*.

Now **turn**.

The wind stays pointing the same way in the world — it does not care which way you face. But the
airspeed contribution rotates with you. After a 90° turn, a headwind has become a crosswind, while an
airspeed error is still straight ahead. **They now look completely different**, and a few seconds of
data separates all four unknowns.

This is *observability*, and it is a real and important concept in estimation: some quantities are
simply not determinable from certain trajectories, no matter how good your filter or how much data
you collect. You must move in a way that excites them.

**And here is the part that pleases me most about this project.** The parafoil is already turning
constantly — that is how the guidance burns off excess height. The manoeuvre that manages energy is
the *same manoeuvre* that makes the wind observable.

Nothing extra had to be added. The two requirements happen to want the same behaviour.

---

# Part 7 — Testing honestly

## Why one number is a bad result

"The parafoil lands 3 m from the target" is not a result. Which drop? What wind? What height? Pick
your best run and you can claim anything.

So every result here comes from a **Monte Carlo**: run the whole thing hundreds of times with randomly
drawn conditions — wind speed and direction, release height, compass bias, GPS noise — and report the
distribution.

The **median** is the honest headline. The **90th percentile** tells you how bad a bad day is.

## Comparing fairly

To claim the filter helps, you must compare it against the alternative *on identical conditions*:
same wind, same height, same random seed, same everything, changing only what the guidance believes.

There was a subtle unfairness in the first version, worth recording because it is easy to do
accidentally. The **controller was steering using the true heading**, while only the filter saw the
biased compass. That flatters the no-filter case, because it silently gave it a perfect compass it
would not have in reality. Fixed: every run now steers by the compass, as a real vehicle would.

## The result

150 drops. Wind 0–3.2 m/s from any direction, release 20–60 m, compass bias ±12°, GPS noise 0.25 m/s.
These are the paper's numbers (`python model/montecarlo.py 150 1`), flown by the out-and-back weave
of Part 10 on drops that were not used to tune it.

| Guidance knows… | Median miss | Within 5 m |
|---|---|---|
| Nothing (assumes still air) | 9.98 m | 33% |
| **Wind estimated by the EKF** | **0.15 m** | **99%** |
| The true wind, but a compass that is up to 12° out | 0.27 m | 100% |
| The true wind *and* the true heading (the oracle) | 0.05 m | 100% |

**Working out the wind costs 7 cm.** The oracle, handed everything the filter has to guess, lands
0.07 m closer (paired, 95% CI 0.04–0.11 m). Being handed the true wind but not the compass error is
*worse* than estimating both: the filter works out the compass bias too, and knowing the heading turns
out to matter as much as knowing the wind.

Without any wind estimate the miss is far worse (90th percentile 46 m): the out-and-back leg of
Part 10 meets the unknown wind in opposite directions on the way out and the way back. The filter is
not an improvement. It is essential.

Wind estimated to a median error of **0.068 m/s**, from a GPS and a compass.

> **These numbers replace an earlier 0.53 m.** The oracle row was added in November 2026 precisely
> because it should always win. In the earlier code it did not — which exposed four bugs. Part 12
> tells that story.

---

# Part 8 — The design chart

## Two forces pulling opposite ways

Everything about the hardware comes down to wing loading, and it is pulled in both directions:

**Too light** and airspeed falls below wind speed. Blown away. Hard failure, no recovery.

**Too heavy** and the turn radius grows. From the standard turning result:

```
R = v² / (g·tan φ)          and     v ∝ sqrt(loading)
so                                  R ∝ loading
```

**Turn radius rises linearly with wing loading.** And turn radius is an accuracy floor, because *you
cannot correct an error smaller than your own turning circle in the final seconds*. If you are 3 m off
with 4 seconds left and your tightest turn is a 6 m circle, you cannot fix it.

## The governing result

Combine them:

```
loading needed to beat wind W    ∝  W²
therefore best achievable R      ∝  W²
```

**Accuracy is capped, roughly, by the square of the wind speed you design for.** "Roughly" because
miss distance is about 0.05–0.07 turn radii only above a floor of about 0.15 m set by the sensors;
light canopies with tiny turn radii hit that floor instead (`collapse.py`).

Designing for 4 m/s instead of 3 m/s nearly doubles your turn radius — and therefore your miss
distance — on *every* drop, including the calm ones.

So the right design is **the lightest one that still penetrates the wind you actually expect**, with a
margin, not with a factor of ten. Over-building is not a safe default here; it costs accuracy.

| Expected wind | Min loading | With 40% margin | Turn radius |
|---|---|---|---|
| 2 m/s | 0.23 kg/m² | 0.32 | 1.6 m |
| 3 m/s | 0.53 | 0.74 | 3.5 m |
| 4 m/s | 0.94 | 1.32 | 6.3 m |
| 5 m/s | 1.47 | 2.06 | 9.8 m |

And the practical consequence: **wing loading is tunable on the day.** The canopy is fixed once you
buy it; ballast is not. Carry a few small weights, check the wind, set the loading to match.

---

# Part 9 — What gets built and tested

## The hardware, determined by the model

| Part | Spec | Approx. |
|---|---|---|
| Canopy | small foil kite, ~1 m² | ₹800–1,500 |
| Payload | **0.5–0.8 kg** total | — |
| Servos | 2 × MG90S, pulling the brake lines | ₹400 |
| Brain | ESP32 | ₹400 |
| GPS | NEO-6M or M8N | ₹500 |
| IMU | MPU6050 or BNO085 | ₹200–700 |
| Battery | LiPo + holder | ₹400 |

Expected turn radius 2.5–3.5 m, expected miss ~2 m, **minimum useful release height ~20 m**.

Note that these numbers were *derived*, not guessed. That is the point of doing the model first.

## Getting it up there

**Drop by hand** from a rooftop or stairwell for early testing — enough to check the canopy opens, the
servos pull hard enough, and the electronics survive landing.

**Lift it with a kite** for real altitude. Fly a kite to 50–100 m, hang the parafoil on the line with a
servo-operated release, and trigger it. Free, reusable, no regulations — and it makes the earlier kite
work part of the story rather than abandoned.

## What to measure

The model makes predictions that can be *wrong*, which is what makes this an experiment:

1. **Airspeed and sink rate** should match the wing-loading formula.
2. **Turn radius** — time a full circle, check `R = v/ω` against prediction.
3. **The wind estimate** should agree with a ground anemometer, to a few tenths of a m/s.
4. **The miss distance distribution** should look like the Monte Carlo.
5. **Guidance on versus off** should show the predicted separation.

If they disagree, that disagreement is the interesting result — it points at whichever assumption
broke, and the model says exactly which assumptions were made.

---

# Part 10 — Proof: the weave holds a ratio constant

Part 5 sets the weave angle by `cos α = d / B`. What does that law do over a whole descent?

## The proof

Work in the air frame, where the wind has gone and the aim point stands still. Fly at airspeed `V`,
at angle `α` to the line joining you to the aim point. In a short time `Δt`:

```
the distance closes by    V cos α · Δt      only the part of your velocity along the line counts
the budget shrinks by     V · Δt            you fly V·Δt whichever way you point
```

So the ratio `r = d / B` becomes

```
(d − V cos α · Δt) / (B − V · Δt)
```

When does that still equal `d / B`? Cross-multiply:

```
B (d − V cos α Δt)  =  d (B − V Δt)
       B cos α      =  d
            cos α   =  d / B
```

That is exactly what the law sets. So **`r` never changes**, at any step, for the whole flight.

## What follows

- **`α` never changes.** It is fixed at release. Nothing straightens out: distance and budget shrink
  in step.
- **The law is exact.** `d` and `B` reach zero at the same instant, so the parafoil arrives the
  moment its height runs out.
- **The path is a logarithmic spiral**, the curve of a nautilus shell. A path that keeps a fixed
  angle to the line joining it to a point always is one: `d = d₀ · e^(−φ cot α)`, where `φ` is the
  angle swept round the target. Its length to the centre is `d / cos α`, which is the budget. It
  winds round the target infinitely many times, in a finite length.

[`model/spiral.py`](model/spiral.py) checks all three. Flying the law with no limit on turn radius,
the miss shrinks in proportion to the time step (0.089 m, 0.0036 m, 0.00038 m at Δt = 0.1, 0.01,
0.001 s), and `ln d` against `φ` is a straight line of slope −0.58699 where the spiral predicts
−cot α = −0.58703.

## Why the flown weave is different

A real parafoil cannot hold `bearing + α`. The controller swings its heading from one side to the
other at full turn rate and flips the moment it reaches `α`, so the heading error sweeps evenly
back and forth across `−α … +α`. What it closes at is the *average* of `cos` over that sweep:

```
average of cos over −α … +α   =   sin α / α
```

This is called `sinc α`, and it is always bigger than `cos α`:

| α | cos α (intended) | sin α / α (flown) |
|---|---|---|
| 30° | 0.866 | 0.955 |
| 50° | 0.643 | 0.878 |
| 70° | 0.342 | 0.769 |

The flown weave closes on the target faster than the law intended. Redoing the proof with `sinc α`
in place of `cos α` gives the drift:

```
each time the budget shrinks by 1%,  r falls by  (sinc α − cos α) / 100        with cos α = r
```

The parafoil gets close too early, `α` widens to its 70° cap, and it drops into the orbit.
Integrating this equation predicts the simulated `r` to within 0.002, from three different starting
ratios, without ever consulting the simulator.

## Why the orbit is a trap

The orbit is a circle of radius `R` round the target. From any point on it, the target sits at the
centre of the parafoil's own turning circle, and that is the one point it cannot fly straight to:
turning toward it just goes round it. With perfect sensors and no wind at all, the original weave
misses by more than 1 m in 40 of 105 random releases.

## The fix

Two candidates, flown on identical conditions:

1. **Correct the sweep.** Choose `α` so the *average* closing rate is right: `sin α / α = r`. This
   does hold `r` constant. It does not land better; the median miss gets worse. The drift was never
   harmful in itself. The harm was where it led.
2. **Replace the orbit.** Keep the weave exactly as it is and change two things:
   - **Out-and-back instead of the orbit.** When `r` falls below `2/π ≈ 0.64`, fly straight *away*
     from the target. Then `d` grows at `V` while `B` shrinks at `V`, which raises `r` as fast as
     anything can. Once `r` is back above `2/π`, turn and weave in. (`2/π` is `sinc 90°`: below it,
     even a ±90° sweep arrives too early. The original threshold, `cos 70° = 0.34`, was also tried;
     `2/π` lands closer.)
   - **A gate.** Aim at a point `3R` short of the target, using `r = (d − 3R) / (B − 3R)`. The
     parafoil reaches the gate lined up with exactly `3R` of budget left and flies the last `3R`
     straight. The spiral law has no length scale; the parafoil has one, its turn radius, and the
     gate gives it room.

Neither change helps alone. On `spiral.py`'s fresh drops, with the gate but the orbit kept the
median miss is 5.37 m; with out-and-back but no gate, 0.74 m — against 0.16 m with both. Together
they are the flight controller (`guidance.OutAndBackGuidance`, the default in `sim.py` and on the
live page). The paper's results:

| 150 drops not used for tuning | Median miss (95% CI) | 90th percentile | Within 5 m |
|---|---|---|---|
| Steady wind: original weave | 0.98 m (0.71–2.05) | 9.85 m | 66% |
| Steady wind: textbook loiter-exit | 1.02 m (0.82–1.30) | 18.71 m | 71% |
| Steady wind: MPC | 0.14 m (0.13–0.16) | 0.44 m | 100% |
| **Steady wind: out-and-back weave** | **0.15 m (0.13–0.17)** | **0.44 m** | **99%** |
| Gusts and shear: original weave | 5.71 m (4.38–6.50) | 10.97 m | 47% |
| Gusts and shear: loiter-exit | 5.16 m (3.60–7.99) | 15.23 m | 50% |
| Gusts and shear: MPC | 1.86 m (1.39–2.17) | 5.04 m | 89% |
| **Gusts and shear: out-and-back weave** | **1.38 m (1.13–1.59)** | **4.83 m** | **90%** |

Every setting was chosen on one set of 150 drops (`montecarlo.py` seed 0, recorded by `tune.py`);
this table is a different set (seed 1), so it is a fair test. Out-and-back and MPC are level in
steady wind; in gusts out-and-back lands closer in 89 of 150 drops (median 0.37 m).

The out-and-back weave costs one Dubins solve and one `arccos` per step, about an eighth of MPC's
computation in this simulator, which is small enough for the ESP32. Flown with the compass-free
circle filter instead of the EKF it is worse: median 0.58 m against 0.16 m in steady wind on the
same drops. The compass earns its place.

![The weave proof: the spiral, the drift, the fix](figures/spiral.png)

---

# Part 11 — Proof: the best wind estimate any filter can reach

Part 6 says turning makes the wind observable. This part puts a number on it: the smallest wind
error that *any* estimator could reach from a given set of headings, whether it is the EKF, the
circle filter, or something not yet invented.

## The tool

The **Cramér–Rao bound**. Noise limits how precisely an unknown can be pinned down, and the limit
depends on one thing: how strongly the measurements change when the unknown changes. If a small
change in the wind moves the GPS reading a lot, the wind can be found precisely. If it moves nothing,
no estimator can recover it. That sensitivity is called the **Fisher information**, and the smallest
possible variance is its inverse.

## Two numbers that describe a manoeuvre

Write each heading flown as a unit arrow `u = (cos θ, sin θ)` and average all of them.

- **ρ**, the length of the average arrow. On a straight line every arrow agrees and `ρ = 1`. On a full
  circle they cancel and `ρ = 0`. `ρ` measures how much you have *not* turned.
- **The spread** of the arrows about their average. This is what matters with no compass.

## The results

For `N` GPS readings with noise `σ` per axis ([`model/windbound.py`](model/windbound.py) has the
derivation):

| What the parafoil knows | Smallest possible wind variance |
|---|---|
| its heading exactly | along the mean heading `σ² / (N(1 − ρ²))`; across it `σ² / N` |
| a compass with an unknown bias | `σ² / (N(1 − ρ²))` in every direction |
| no compass at all | `σ² / N` × the inverse of the spread |

The first row is Part 6's headwind-or-slow-airspeed confusion as a formula: on a straight line
`ρ = 1` and the along-track error is infinite. The second row says an unknown compass bias spreads
that weakness to *every* direction, because knowing the wind across your track needs your heading,
and your heading needs the bias.

## For a weave

With headings sweeping evenly over `±α`, `ρ = sin α / α`: the same `sinc` as Part 10. For narrow
sweeps:

```
compass with unknown bias:   variance ≈  3 σ² / (N α²)
no compass:                  variance ≈ 45 σ² / (N α⁴)      along the mean heading
```

Dropping the compass multiplies the variance by about `15 / α²`:

| Sweep | ±10° | ±20° | ±30° | ±60° | ±180° |
|---|---|---|---|---|---|
| Variance without compass ÷ with | 493 | 123 | 55 | 14 | 2 |

A narrow weave is close to useless without a compass. The compass-free filter's bad tail on the
original weave fits this, though across individual drops the bound ranks the errors only weakly
(rank correlation 0.28), so it is not the whole story.

## The checks

- The formulas agree with a brute-force inversion of the full information matrix to 1 part in 10¹².
- A best-fit estimator, run on 400 noisy batches for each case, reaches the bound to within 8% for
  every compass case and for no-compass sweeps from ±45° up. Without a compass at ±30° it is 18% above
  the bound. At ±15° the fit diverges, and the bound itself (1.7 m/s) is already useless there.

## The lock-in

On a straight leg the bound with an unknown bias is infinite in every direction: a whole family of
(wind, airspeed, bias) combinations fit the readings equally well, including one with the bias 180°
out. In gusty simulations the EKF occasionally lands on that one in the first seconds. The guidance
then believes it is pointing the opposite way, its corrections fly it straight, and straight flight
is exactly what never reveals the mistake. Those drops land more than 50 m away, most of them
100–200 m: 3 of 300 gusty drops with the original weave, 5 of 300 with the out-and-back weave.
Holding the bias estimate within ±45°, as `ekf.py` already does for airspeed, removed every one,
and in steady wind it did not change a single drop flown by either weave. It is now part of
`ekf.py`.

Since the filter now starts its wind estimate from the first GPS reading (Part 12), it no longer
reaches the reversed solution at all: with or without the guard, no gusty drop misses by 50 m. The
guard is kept because it costs nothing.

![How well the wind can be known](figures/windbound.png)

---

# Part 12 — Checking the checker

Every number in Parts 7 and 10 looked reasonable. The check that broke them was one added on
purpose to be impossible to fail: an **oracle**, handed the true wind *and* an unbiased compass. It
knows everything the filter has to guess, so it must land at least as close. It landed further away.

Chasing that found four bugs, each now pinned by a test in `tests/test_model.py`:

1. **The compass correction had the wrong sign.** The filter models the air direction as
   `measured heading + b`, so its `b` settles on *minus* the compass error. The simulator subtracted
   it again: a 10° compass error became 19°. Every filter result had been flown with it.
2. **Touchdown was measured one step late.** The loop stopped at the first step below the ground,
   adding up to 0.25 m of travel — as big as the misses being measured. Now interpolated to the
   ground.
3. **Raw compass readings went straight into the guidance.** The weave flips direction when its
   heading error passes `α`; with fresh 3° noise every step, that test fires early, the sweeps come
   out narrow, and the oracle landed 0.4 m short on average. A real vehicle fuses its compass with a
   gyro first; so does the simulator now, and the oracle's median fell to 0.05 m.
4. **The filter could diverge.** Starting from "no wind, very uncertain", a hard turn in the first
   second could drive it to a 30 m/s wind it then believed. It now starts from the first reading.

A fifth problem was structural: in gusts, a vehicle that happened to fly straight after release
could learn a fast airspeed instead of a tailwind, fly 100 m downwind on its out-leg and never get
back. A rule to circle until the wind is known was added for it, chosen on the tuning drops. On the
fresh drops it made **no measurable difference** — the fix to bug 4 had already removed most of the
problem — and it costs a little on very low releases. That result is reported, not hidden: it was
fixed in advance, so it stays.

---

# Part 13 — What the model assumes, and what happens when it is wrong

The simulation turns the parafoil the instant the guidance asks. A real canopy does not. Two tests:

**A turn delay** (`robust.py`). Delay every turn by a first-order lag τ:

| τ | Out-and-back | Out-and-back, lag-aware | MPC | Loiter-exit |
|---|---|---|---|---|
| 0 s | 0.15 m | 0.15 m | 0.14 m | 1.02 m |
| 0.5 s | 2.83 m | **0.37 m** | 0.62 m | 6.60 m |
| 1.0 s | 7.06 m | **0.90 m** | 3.28 m | 13.30 m |

The out-and-back law turns back at the last moment its budget allows; a lagging turn carries it on
outward and it comes round short. One fix is to tell it a turn costs more: use `R + ½ v τ`. That
works on the median, but the ½ had to be tuned, and the worst drops stay bad.

**The better fix: decide from where you will be.** A canopy keeps doing what it is doing for about
one lag after any new command. So the guidance should not decide from where the parafoil *is*, but
from where it *will be* one lag from now — predicted from the flight path's current turn rate,
which relaxes toward the last command:

```
turn rate(t) = last command + (turn rate now − last command) · e^(−t/τ)
```

Integrate that for `τ` seconds (plus the wind drift), and hand the guidance the predicted position,
heading and height. This is a **Smith predictor** (O. J. M. Smith, 1957), the standard way to control
a system with a delay. Its only input is `τ`, measured once by commanding a turn and timing the
response. On the 150 untuned drops:

| τ | Out-and-back | Lag-aware `R` (tuned) | **Predictive** | MPC |
|---|---|---|---|---|
| 0.5 s | 2.83 m | 0.37 m | **0.34 m** | 0.62 m |
| 1.0 s | 7.06 m | 0.90 m | **0.81 m** | 3.28 m |
| 1.0 s, 90th percentile | 10.09 m | 7.65 m | **1.49 m** | 8.14 m |

Same median as the tuned fix, a fifth of its worst-case spread, nothing tuned, and closer than MPC
in 122 of 150 drops at a 1 s lag. Two honest limits: MPC could also be given the lag in its own
model (not tried here), and the prediction must use the *flight path's* turn rate, not the compass:
on a skidding canopy the nose turns first and would mislead it.

**A real airframe** (`sixdof.py`). A six-degree-of-freedom model of the Naval Postgraduate School's
Snowflake, with the coefficients published by Slegers & Yakimenko (2009), scaled to this project's
wing loading. It turns by *skidding* — 30° of sideslip, 5° of bank — so its flight path lags its yaw
by 1.39 s, and it sinks 15% faster in turns. The predictive law improves its median miss from
11.2 m to 8.9 m (6.7 m if handed the true wind); the textbook pattern misses by 20 m. Here the
limit is the filter, whose model assumes the parafoil travels where it points — a 30° skid breaks
that.

So the first job for hardware is to measure the canopy's turn delay, and fly the predictive law
with it. If the canopy skids, the filter also needs a sideslip term: Part 14 adds it.

![Miss distance against turn delay](figures/robust.png)

---

# Part 14 — The merged algorithm

Part 13 found two ways a real canopy differs from the simple model. One is in **time**: the flight
path answers a command 1.39 s late. The predictive law handles that. The other is in **angle**: in
a turn the canopy skids, so the air meets it up to 30° off its nose. It does not fly where it
points, and the Kalman filter of Part 6 assumes it does.

## Teaching the filter that the canopy skids

The filter's measurement model was

```
GPS velocity = airspeed × (direction the nose points, corrected for compass bias) + wind
```

A skidding canopy moves along a direction that differs from its nose, and the difference grows with
how hard it is turning. So replace the direction with

```
direction of travel = compass heading + bias + k × turn rate
```

and make `k` one more unknown in the filter, next to the wind, the airspeed and the bias. Nothing
new has to be measured: the turn rate comes from the compass and gyro the filter already reads. The
guidance then steers on the estimated direction of travel, not on the nose.

**Can the filter actually find `k`?** This is the observability question of Part 6 again. On a
straight line the turn rate is zero, so `k` has no effect and cannot be seen. In a turn at one
steady rate, `k × turn rate` is a fixed offset, and the bias can absorb it. The two only come apart
when the turn rate *changes*. A left turn gives an offset of `bias + k × rate`; a right turn gives
`bias − k × rate`; the difference is `k`. The weave turns left and right all the time, so once
again the manoeuvre that burns height is the one that reveals the unknown.

## Gusts: two filters and Bayes' rule

The wind model's gusts are an **Ornstein–Uhlenbeck process**: a random push that is pulled back
toward zero, so a gust lasts a couple of seconds and fades. That has a useful consequence. If a gust
`g` is blowing now, the best guess for later is `g × e^(−s/τ)`, decaying with time `s`. Averaged over
the time left to fly, `T`:

```
planning wind = mean wind + g × τ (1 − e^(−T/τ)) / T
```

High up, with a long time to go, the gust is mostly ignored; near the ground it counts in full.

A filter can track the gust as a state of its own. But on the tuning drops, a filter that always did
this got *worse* in steady air: it mistook GPS noise for gusts. So the merged algorithm runs **two**
filters at once, one that assumes steady air and one that tracks gusts, and lets the data decide.
Each filter predicts the next GPS reading; Bayes' rule turns how well each one predicts into a
weight, with a memory of about five seconds. In steady air the steady filter wins; in gusts the
gust filter wins. This is a **multiple-model adaptive estimator** (Magill, 1965).

## The whole loop

Every 0.05 s:

1. **Sense:** read GPS velocity and the gyro-fused compass heading.
2. **Estimate:** update both filters (wind, gust, airspeed, bias, skid `k`).
3. **Adapt:** weight them by how well each predicted the reading.
4. **Forecast:** work out the planning wind (the gust fading over the time to go) and the
   direction of travel.
5. **Predict:** move the state one turn lag ahead (the Smith predictor of Part 13).
6. **Plan:** the out-and-back law decides the turn.

## Did it work?

Settings were chosen on the tuning drops; these are the 150 untouched ones (`merged.py`):

| 6-DOF airframe | Steady wind | Gusts + shear |
|---|---|---|
| Filter + predictive law (Part 13) | 8.88 m | 9.63 m |
| Skid-aware filter + predictive law | 4.71 m | 6.29 m |
| **Merged algorithm** | **4.49 m** | **5.32 m** |
| True wind, but steering on the nose | 6.68 m | 7.70 m |

It lands closer than before in 110 of the 150 drops. A second set of 150 untouched drops agrees
(8.37 → 2.97 m). In the typical drop it even beats being handed the true wind: knowing the wind is
not enough if you do not know which way you are moving through it. (The true-wind version's worst
drops are still better: 90th percentile 10.38 m against 11.91 m.)

Three checks that it is real rather than lucky:

- **The two fixes need each other.** The skid filter alone, without the predictive law, gives
  10.94 m, almost no better than nothing; together they give 4.71 m.
- **The sign of `k` matters.** Hold `k` at the reversed value and the miss jumps to 13.45 m.
- **It does no harm where there is no skid.** On the simple model it lands at 0.17 m against 0.15 m
  in steady wind, and trims the worst gusty drops (90th percentile 4.83 → 3.91 m).

And the honest limits:

- The 30° skid comes from published coefficients, not from a real flight.
- The `k` the filter learns depends on how much the turn rate is smoothed, so it is an effective
  number rather than a direct measurement of sideslip.
- The gust part helps mostly in the worst drops, not the typical one.
- The airframe still misses by 4–5 m, against 0.17 m on the simple model.

As far as a literature search found, published parafoil wind filters treat sideslip as small; a
filter that learns the skid per unit turn rate in flight was not found. That is the new piece. The
pieces it is built from — the Kalman filter, the gust model, the bank of filters, the Smith
predictor — are all decades old.

![The merged algorithm](figures/merged.png)

---

# Glossary

| Term | Meaning |
|---|---|
| **Parafoil** | A parachute shaped like a wing, so it glides forward instead of just falling |
| **Glide ratio E** | Lift ÷ drag. How far forward per metre down |
| **Wing loading** | Payload mass ÷ canopy area, kg/m². Sets airspeed, sink rate and turn radius |
| **Wind penetration** | Whether airspeed exceeds wind speed. If not, you are blown backwards |
| **Wind triangle** | ground velocity = air velocity + wind. Vector addition |
| **Air frame** | Reference frame moving with the air. Makes the wind vanish from the problem |
| **Path budget** | Distance flown through the air, = airspeed × time aloft. Fixed at release |
| **Energy management** | Deliberately wasting excess height so you arrive on target, not above it |
| **Dubins path** | Shortest route for a vehicle with a minimum turn radius. Always one of six shapes |
| **Kalman filter** | Estimator that blends noisy measurements while tracking its own uncertainty |
| **State** | The list of quantities being estimated |
| **Covariance P** | The filter's estimate of how wrong it might be |
| **Innovation** | Measured minus predicted. The surprise |
| **Kalman gain K** | How far to move toward a measurement, balancing your uncertainty against the sensor's |
| **Jacobian** | Matrix of partial derivatives. How sensitive each prediction is to each unknown |
| **EKF** | Kalman filter that linearises a nonlinear model using the Jacobian |
| **Observability** | Whether a quantity can be determined at all from the data you are collecting |
| **Monte Carlo** | Running many randomised trials and reporting the distribution |
| **Logarithmic spiral** | A curve that keeps a fixed angle to the line joining it to a centre. What the weave law flies |
| **sinc α** | sin α ÷ α. The average of cos over a sweep from −α to +α |
| **Out-and-back** | Flying straight away from the target to burn excess height, then turning back |
| **Gate** | A point 3 turn radii short of the target, where the straight final approach begins |
| **Fisher information** | How strongly the measurements change when an unknown changes |
| **Cramér–Rao bound** | The smallest error any unbiased estimator can reach: the inverse of the Fisher information |
| **Oracle** | A version of the system handed the true answers. It must always win; if it does not, something is broken |
| **Turn lag** | The delay between commanding a turn and the parafoil's path actually curving |
| **Sideslip** | The angle between where the canopy points and where it moves through the air |
| **Skid coefficient k** | Sideslip per unit turn rate, in seconds. Learned in flight by the merged algorithm's filter |
| **Ornstein–Uhlenbeck process** | Random noise that is pulled back toward zero: a gust that fades over a few seconds |
| **Multiple-model estimator** | Several filters, each assuming something different, weighted by Bayes' rule on how well each predicts |
| **Smith predictor** | Controlling a delayed system by deciding from the state predicted one delay ahead |
| **6-DOF** | Six degrees of freedom: a model that tracks rotation (roll, pitch, yaw) as well as position |
| **JPADS** | The military guided-airdrop systems this is a cheap answer to |
