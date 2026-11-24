# Joint check

A first-run check for a new arm. From the pose the arm is in, each joint turns 2 degrees and comes
back, one at a time, from the wrist to the base, slowly, every other joint held. After each move the
app reads the joints back and says how far the joint ended from its target. At the end it says
which joints answered. The arm ends on the pose it started in.

Each joint turns the way that keeps the tool at least as high, by the arm's own description, as for
an arm standing on a table. A joint too near its limit turns the other way, or is left out.

## What it runs on

- Universal Robots: UR3e, UR5e, UR10e, UR16e, UR20, UR30, and the CB3 UR3, UR5 and UR10.
- Kinova Gen3, with 7 or 6 joints.
- Franka Panda and Franka FR3 (Linux on x86_64 only).

## Before you run it

- Keep the arm's emergency stop within reach.
- Leave at least 10 cm of free space around the arm and its tool.
- The arm's base must stand level on a table or the floor. The way each joint turns is chosen to
  keep the tool up for an arm standing upright; mounted on a wall, a ceiling or at an angle, "up"
  is wrong.
- The height it keeps is the flange's, not your tool's tip. A long tool, or one off to the side,
  can still come down a little.
- The base joint turns the whole arm sideways: 2 degrees moves the tool about 45 mm on a UR10e
  stretched out, less on smaller arms or a folded one.
- Franka Panda and FR3: the arm is compliant, so a move can end a hair short of its target. Within
  1 degree the check goes on and reports how far off the joint ended; further than that, it ends.
- Universal Robots: power the arm on and release its brakes on the teach pendant first, and on an
  e-Series arm switch the pendant to Remote Control.

## Run it from Robot App Store

Find Joint check in Discover, install it, choose your arm, and click Run. Read the log: one line
per joint, then a summary.

## Run it from a terminal

```
monorobot pull grand-wizard-create/joint-check
monorobot robot bind universal_robots_ur10e --kwarg host=<address>
monorobot start joint-check
```

For another arm, name it in a run settings file, such as `gen3.yaml`:

```yaml
run:
  robot_type: kinova_gen3_7dof
robots:
  kinova_gen3_7dof:
    kwargs: {host: <address>}
```

Then run `monorobot start joint-check --binding gen3.yaml`.

## Stop it

In Robot App Store, press Space or Esc: the arm stops where it is. In a terminal, press Ctrl+C:
the arm finishes its 2-degree move, then goes back to where it started. Press Ctrl+C a second time
to stop it where it is.

## License

Apache License 2.0. See `LICENSE`.
