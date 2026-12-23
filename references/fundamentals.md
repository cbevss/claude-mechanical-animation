# Fundamentals

Formulas used by the scripts. Angles in radians unless stated; counter-clockwise positive; lengths in any one unit.

- [Spur gears](#spur-gears)
- [Planetary sets](#planetary-sets)
- [Screen time and aliasing](#screen-time-and-aliasing)
- [Four-bar linkage](#four-bar-linkage)
- [Slider-crank](#slider-crank)
- [Cams](#cams)
- [Springs, damping and stops](#springs-damping-and-stops)
- [Pivots from geometry](#pivots-from-geometry)

## Spur gears

With module `m`, teeth `z`, pressure angle `α` (20° unless the model says otherwise), standard unshifted teeth:

| Quantity | External | Ring (internal) |
|---|---|---|
| Pitch radius | `m z / 2` | `m z / 2` |
| Tip radius | pitch + `m` | pitch − `m` |
| Root radius | pitch − `1.25 m` | pitch + `1.25 m` |
| Base radius | pitch × `cos α` | pitch × `cos α` |
| Centre distance to mate | `m (z1 + z2) / 2` | `m (z_ring − z_pinion) / 2` |

Measure the module of an existing model as `outer diameter / (z + 2)`.

**Flank.** The involute of the base circle. At radius `r`, `α_r = acos(r_base / r)`, `inv α = tan α − α`, and the tooth half-angle is `s / (2 r_pitch) + inv α − inv α_r`, with `s = π m / 2 − backlash/2` the thickness at the pitch circle.

**Ratio.** External: `ω2 = −ω1 z1 / z2`. Pinion and ring: `ω2 = +ω1 z1 / z2`. Same shaft: `ω2 = ω1`. Down a train, multiply; idlers cancel.

**Phase.** Let `β` be the direction from gear 1 to gear 2, `θ` the rotation of tooth 0, `p = 2π / z`, and `u = frac((contact direction − θ) / p)` the position of the contact in tooth pitches. External gears mesh when `u1 + u2 ≡ 0.5 (mod 1)` with contact directions `β` and `β + π`. Pinion and ring mesh when `u_pinion − u_ring ≡ 0.5`, both measured in the direction from ring centre to pinion centre. Both sums stay constant under the correct ratio, so phasing once at rest holds for the whole animation.

**Contact ratio** (average number of tooth pairs touching; keep 1.2 or more):

`ε = (√(ra1² − rb1²) + √(ra2² − rb2²) − a sin α) / (π m cos α)`; for a ring, the second root is subtracted and `a sin α` added.

Standard 20° gears give 1.514 at 17/17 and 1.557 at 20/20 (KHK Table 10.1).

**Undercut.** Below `2 / sin² α` teeth (17.1 at 20°) a cut gear is undercut; real designs use profile shift. For animation, prefer 17 teeth or more.

**Internal gears.** Keep `z_ring − z_pinion` at 10 or more (trochoid interference, KHK §4.2). With 20° standard teeth the ring's tip circle is outside its base circle only from 34 teeth.

**Backlash.** Circumferential play `j` at the pitch circle lets the driven gear lag by `j / r_pitch` radians on reversal. With the default `j = 0.04 m` that is `0.08 / z` rad, 0.19° for 24 teeth: invisible unless deliberately exaggerated.

## Planetary sets

Willis equation: `ω_sun z_sun + ω_ring z_ring = ω_carrier (z_sun + z_ring)`.

| Fixed | Driven | Output per input turn |
|---|---|---|
| ring | sun | carrier `z_s / (z_s + z_r)` |
| sun | ring | carrier `z_r / (z_s + z_r)` |
| carrier | sun | ring `−z_s / z_r` |

Planet, absolute: `ω_p = ω_c − (z_s / z_p)(ω_s − ω_c)`. When the planet is a child of the carrier, its local speed is `ω_p − ω_c`.

Three conditions for equally spaced standard gears:

1. `z_ring = z_sun + 2 z_planet`
2. `(z_sun + z_ring) / N` is an integer
3. `z_planet + 2 < (z_sun + z_planet) sin(180° / N)`

## Screen time and aliasing

A toothed wheel looks identical after one tooth pitch, so frames sample it like any periodic signal.

| Tooth pitches per frame | Reads as |
|---|---|
| 0.25 or less | rotation, clearly directed |
| 0.25 to 0.5 | flicker; direction weak |
| 0.5 | ambiguous |
| 0.5 to 1 | backwards |
| 1 | stationary |

`teeth per frame = rpm × z / (60 × fps)`. At 24 fps a 24-tooth gear must stay under 30 rpm to avoid reversal and under 15 rpm to read cleanly. Every gear in a simple mesh chain has the same value (`ω z` is conserved); a compound stage changes it, so check the fast output, not the input.

## Four-bar linkage

Ground `g` from crank pivot A to rocker pivot D, crank `a`, coupler `b`, rocker `c`, crank angle `t`.

```
B = (a cos t, a sin t)
L = |D − B| = √(g² + a² − 2 g a cos t)
coupler angle = atan2(−a sin t, g − a cos t) ± acos((b² − c² + L²) / (2 b L))
rocker angle  = π + atan2(−a sin t, g − a cos t) ∓ acos((c² − b² + L²) / (2 c L))
```

The sign is the assembly branch and never changes in motion. The leading `π +` keeps the rocker angle continuous when `g > a` (a plain `atan2` from D to B wraps at ±π and breaks motion blur and baked curves).

**Grashof.** With shortest `s`, longest `l`, others `p`, `q`: some link turns fully only if `s + l ≤ p + q`. If `s + l < p + q`: shortest is ground, double crank; shortest is a side link, crank-rocker; shortest is the coupler, double rocker. Equality is a change point where the linkage can fold either way: avoid it, the branch is undefined there.

**Transmission angle** `μ`, between coupler and rocker: `cos μ = (b² + c² − L²) / (2 b c)`. Extremes at crank 0 and 180°. Keep `|μ − 90°|` under 40 to 50° (METU mechanism notes).

**Reachable crank angles.** The loop assembles only while `|b − c| ≤ L ≤ b + c`, so `cos t` must lie between `(g² + a² − (b + c)²) / (2 g a)` and `(g² + a² − (b − c)²) / (2 g a)`. When that range does not cover −1 to 1 the crank rocks inside an arc (`crank_range_deg`), as in most stands, hatches and folding arms. At the ends of the arc coupler and rocker are in line and the rocker speed is unbounded, so key 5% inside them.

## Slider-crank

Slide along `y = e`, crank `a`, rod `l`: `x = a cos t + √(l² − (e − a sin t)²)`, rod angle `asin((e − a sin t) / l)`. Stroke `√((l + a)² − e²) − √((l − a)² − e²)`. Full rotation needs `l ≥ a + |e|`.

## Cams

Normalised rise over `u` in 0..1; multiply velocity by `h/β` and acceleration by `h/β²` (β = segment angle in radians).

| Law | Displacement | Peak v | Peak a | Use |
|---|---|---|---|---|
| harmonic | `(1 − cos πu)/2` | 1.57 | 4.93 | only with no dwell on either side; acceleration jumps at the ends |
| cycloidal | `u − sin(2πu)/2π` | 2.00 | 6.28 | default between dwells |
| 3-4-5 polynomial | `10u³ − 15u⁴ + 6u⁵` | 1.88 | 5.77 | lower peaks than cycloidal |
| 4-5-6-7 polynomial | `35u⁴ − 84u⁵ + 70u⁶ − 20u⁷` | 2.19 | 7.51 | zero jerk at the ends |

**Pressure angle** for a translating roller follower offset `e`, roller centre height `y = √((r_base + r_roller)² − e²) + s`: `tan φ = (ds/dθ − e) / y`. With the cam turning counter-clockwise, positive `e` (follower to the right) reduces it on the rise. Keep 30° or less: the usual limit for loaded cams, and also where the side push starts to look implausible.

**Profile** is the pitch curve (roller centre in the cam's frame) offset inward by the roller radius. Where the pitch curve's radius of curvature is not larger than the roller radius, the surface cannot be made and the follower would jump: enlarge the base circle.

## Springs, damping and stops

Squared, unground compression spring with `n` active coils: total `n + 2`, solid length `(n + 3) d`, free length `n × pitch + 3 d`, rate `G d⁴ / (8 D³ n)`, index `D / d` normally 4 to 12. Force is linear in compression, so a part pushed by a spring accelerates hardest at full compression.

Damped settle with ratio `ζ` and natural frequency `ω`:

- peak overshoot `exp(−π ζ / √(1 − ζ²))`; inverse `ζ = −ln OS / √(π² + ln² OS)`
- damped frequency `ω √(1 − ζ²)`
- settle time scales as `1/ω` for a given `ζ`, which is how `spring.py` hits an exact frame count

| Overshoot | ζ | Looks like |
|---|---|---|
| 0 | 1.00 | damped hinge, soft-close lid |
| 0.05 | 0.69 | heavy, well-damped metal part |
| 0.15 | 0.52 | light plastic part on a spring |
| 0.35 | 0.32 | loose, cheap or cartoon |

The last column is an art-direction starting point, not a measurement.

**Hard stop.** Rebound speed is `e ×` impact speed. Under constant force the first impact is at `T`, each following flight lasts `2 e^k T`, and everything is at rest after `T (1 + e) / (1 − e)`.

## Pivots from geometry

Any rigid motion between two poses is a rotation about some line plus a slide along it (Chasles). `pivot.py` finds the rotation by the Kabsch method, takes the axis from it, and solves `(I − R) p = t − (t·n) n` for a point on the axis. Three non-collinear points suffice; more averages out noise. A rotation near 0° is reported as a slide. At exactly 180° the axis sign is arbitrary, so capture a smaller step.
