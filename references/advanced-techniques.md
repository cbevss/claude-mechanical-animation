# Advanced techniques

What makes solved motion read as a real object. Apply after the kinematics verify, and re-verify.

## Order of additions

| Layer | What | Typical size | Rule |
|---|---|---|---|
| 1 Kinematics | solved positions | exact | never altered by later layers |
| 2 Actuation character | resistance, snap, spring return | 2 to 6 frames | on the input channel only |
| 3 Terminal behaviour | settle or rebound at stops | 3 to 15 frames | on the input channel or a free part |
| 4 Tolerance | backlash, rattle, loose parts | exaggerate to be seen | on parts that really have play |
| 5 Reaction | housing nudge, camera micro-shake | 0.2 to 1% of the product's width | opposite to the accelerating mass |

The sizes are starting values from practice, not measurements.

## Put character on the input

A settle added to a driven part breaks its contact with the driver. Add it to `CTRL`: the whole train then overshoots together and stays meshed. Start the settle with the speed the part already has; a step response starts from rest and would stop the train dead for a frame. Example: a motor running at constant speed, caught by a detent.

```python
import spring
fps, run = 24, [0.1 * i for i in range(25)]                 # input angle per frame, radians
feel = spring.design_settle(0.08, 10, fps)                  # damping ratio and frequency for the look
speed = (run[-1] - run[-2]) * fps
values = run + [spring.response(f / fps, feel["zeta"], feel["omega"], x0=run[-1], v0=speed, target=2.6)
                for f in range(1, 13)]
```

The arrival speed adds to the overshoot (the 8% describes a start from rest), so read the peak of `values` and move the target or raise the damping if it is too much.

## Backlash on reversal

`gear_train.with_backlash(input_angles, play)` is a play operator: the output holds until the input has taken up `play` radians. Use it for the driven gear when a knob or crank reverses, key the result, and remove that gear's driver. Real play (`0.08 / z` rad) is invisible; 1 to 3° reads on a close-up as a loose toy, so use the smallest value the shot shows. Note that visible backlash suggests a cheap product; ask before adding it to a premium one.

It depends on the previous frame, so it must be baked, never written as a driver: a driver is evaluated with no history and gives different results when you scrub.

## Sell mass

- **Start late, stop hard.** A heavy part driven by a spring starts slowly only if something resists it; released latches start at full force.
- **Anticipation belongs to people, not mechanisms.** A finger may rise before a press. A gear does not wind up backwards.
- **One frame of contact.** At an impact, put the part exactly on the stop on a whole frame, then rebound. `spring.bounce` makes the first impact land on a frame for this reason.
- **Sound frame.** Report the impact and actuation frames to whoever places audio.

## Readability on camera

- Show cause before effect: frame the input first, or delay the camera's arrival on the output until it starts to move.
- Mark rotation on smooth or highly symmetric wheels with holes or a flat, and count its symmetry for aliasing.
- Front-on views make meshing legible; a tilt of 10 to 20° adds depth without hiding the contact. Put the plane you care about in front and keep arms and brackets behind it.
- Use a section view (omit the near half of the housing) instead of a transparent shell: transparency renders slower, noisier and reads ambiguously.
- Contrast adjacent gears in material or value, or their teeth merge into one disc.
- Motion blur: use a 180° shutter (0.5 in Blender) on toothed parts. Longer shutters erase teeth above about 0.25 pitch per frame.

## Loops

A loop closes when every part ends in a pose indistinguishable from its start. For gears, the input turn per loop must give each gear a whole number of its symmetry steps. For planetary sets this is often a very long loop; prefer a cut or a camera move to forcing it.

## Couple mechanisms honestly

`examples/advanced/reducer_switch.py` chains sun to carrier to cam to follower to switch. Each link reads the output of the one before (`SHAFT["angle"]` is a driver on the control; the switch plunger takes `max(rest, collar)`), so no timing has to be matched by hand. The switch's own state uses separate make and break heights.

## When to leave kinematics

Use simulation for parts whose motion nobody dictates: a dropped cover, a chain, a pile. Use it to generate, bake, then clean up. Never simulate gear teeth for a shot: mesh collision at gear scale is slow and jittery, and the result must still be the exact ratio.
