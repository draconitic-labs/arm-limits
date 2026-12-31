# arm-limits

A small program that sits between a robot arm and whatever is steering it, such as a script, a learned policy or an AI agent. Every control tick it's asked for a position for each joint, and it answers with the position to send. Whatever it was asked, the answer stays inside the joint's limits, moves no further than the speed limit allows, and changes speed no faster than the acceleration limit.

That is proved in Lean 4 for every possible list of requests, of any length. The program is compiled from the same Lean functions that the proof is about.

![The angle of one joint over eight seconds, with a line at each limit. With clamping, the arm swings up to 14 degrees past them. With the filter, it slows down in time.](demo/hostile.svg)

Clamping a request to the limits isn't enough. The arm arrives at full speed and swings past. The filter keeps track of how far each joint needs to stop, and starts braking in time.

## What is proved

The proofs are in [`ArmLimits.lean`](ArmLimits.lean), and `lake build` checks them. They use only Lean's standard axioms.

- **`run_inside`:** every position sent is inside the limits, and every move is within the speed limit.
- **`next_accel`:** the speed changes by no more than the acceleration limit from one tick to the next.
- **`next_safe`:** after every tick, the joint can still stop before its limit.

This is about the positions the program sends, and a real arm doesn't follow them perfectly. The proof also doesn't show that the arm gets where it was asked to go, or that it avoids the table and itself. It trusts Lean's compiler, and the short code in [`Main.lean`](Main.lean) that reads and writes text.

## What was measured

I simulated an SO-101 arm in MuJoCo, using [Google DeepMind's model](https://github.com/google-deepmind/mujoco_menagerie/tree/main/robotstudio_so101) of it, with three controllers. The careful one moves to a new pose every two seconds. The broken one sends far-off numbers, `nan`, infinities, words and empty fields. The hostile one swings every joint from end to end, changing its timing.

| Controller | Furthest past a limit, clamped | Filtered | Top joint speed, clamped | Filtered |
| --- | ---: | ---: | ---: | ---: |
| Careful | 7.4° | 0.0° | 6.6 rad/s | 2.6 rad/s |
| Broken | 9.1° | 0.2° | 5.7 rad/s | 2.9 rad/s |
| Hostile | 14.1° | 0.2° | 6.8 rad/s | 2.6 rad/s |

Each figure is the worst of five one-minute runs. The filter's limits were 2 radians a second, and 10 radians a second per second. In the careful runs, the arm reached every pose to within 0.1 degrees both ways.

The simulated arm still went 0.2 degrees past its limits with the filter, though no position sent was outside them. Its motors follow the sent position a little late, by up to 1.3 degrees here. On your arm, measure that and set the limits further in by at least as much. Nothing here has run on a physical arm yet.

[Every run](demo/results.json)

## Use it

You need [Lean 4](https://lean-lang.org/install/).

```bash
git clone https://github.com/draconitic-labs/arm-limits
cd arm-limits
lake build
```

Write a limits file with one line for each joint. Positions are whole microradians, speeds are microradians per tick, and the last number is where the joint is when you start. [`demo/so101.txt`](demo/so101.txt) is an example:

```text
# NAME          LO       HI       SPEED  ACCEL  START
shoulder_pan   -1000000  1000000  40000  4000   0
```

Then send one line of requests per tick, separated by commas, and read one line back:

```console
$ printf '1000000,-300000\n1000000,nan\n' | .lake/build/bin/arm-limits demo/so101.txt
4000,-4000,0,0,0,0
12000,-4000,0,0,0,0
16000,-4000,0,0,0,0
16000,-4000,0,0,0,0
```

A joint brakes when its field is missing or isn't a whole number. If your controller is late, send an empty line for that tick, and every joint brakes. When the input ends, the program sends the last braking positions, as in the last two lines above, and stops. It refuses to start if a joint is already outside its limits.

An answer took a median of 15 microseconds on an i5-12400, and 0.24 milliseconds at the 99.9th percentile.

It also builds and passes its checks on 64-bit ARM Linux, the kind of processor in a Raspberry Pi 5 or an NVIDIA Jetson. It hasn't been tried on either board.

Choose limits that keep the arm clear of the table and itself. For the example file, 4,000 random poses and all 64 corners of the allowed range touched nothing in the simulator.

## With LeRobot

[`lerobot/`](lerobot) is a plugin that puts the filter in front of an SO-100 or SO-101 arm in [LeRobot](https://github.com/huggingface/lerobot). Install it into the same Python environment, after `lake build`:

```bash
pip install ./lerobot
```

Then use `so_follower_limited` as the robot's type in LeRobot's own commands, with your arm's port and your leader arm's settings:

```bash
lerobot-teleoperate \
  --robot.type=so_follower_limited --robot.port=/dev/ttyACM0 --robot.id=my_arm \
  --robot.limits=lerobot/so101.txt --robot.filter=$PWD/.lake/build/bin/arm-limits \
  --robot.fps=60 --fps=60 \
  --teleop.type=so101_leader --teleop.port=/dev/ttyACM1 --teleop.id=my_leader
```

`--robot.fps` must match the loop's own rate, because the filter counts time in ticks. [`lerobot/so101.txt`](lerobot/so101.txt) holds the limits in LeRobot's units, degrees for most joints. The plugin refuses `max_relative_target`, which would change positions after the filter.

The motors count in steps of 0.09 degrees, and LeRobot rounds each position down to a whole step. So a joint's lower limit can be passed by up to one step.

In [the tests](lerobot/test_limited.py) a stand-in for the motors records what they're told. Through thousands of random and broken requests, every position was inside the limits. The plugin hasn't moved a physical arm yet.

## With NVIDIA's robotics policy prover

NVIDIA's OpenShell Research team has [a prototype](https://github.com/NVIDIA/OpenShell-Research/tree/main/projects/use-case-examples/robotics-policy-prover) that checks the path of a robot's hand before the robot moves. [`openshell/`](openshell) puts arm-limits after it. On 200 moves their prover approved, a solver that ignored the joint limits sent a joint up to 34 degrees past its limit. With arm-limits, no joint was sent past its limit, and no part of the simulated arm went over the prover's speed cap.

## Repeat the simulation

Get the arm's model and run the script:

```bash
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie ../menagerie
uv run --with mujoco==4.2.0 --with numpy demo/run.py ../menagerie
```

[Apache License 2.0](LICENSE)
