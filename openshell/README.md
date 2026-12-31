# From an approved path to the joints

NVIDIA's OpenShell Research team built [a policy prover for robot moves](https://github.com/NVIDIA/OpenShell-Research/tree/main/projects/use-case-examples/robotics-policy-prover). An AI planner proposes a path for the tool head and a speed, and the prover allows it, denies it or allows it with a lower speed, all before the robot moves. [Their post](https://nvidia.github.io/OpenShell-Research/dev-notes/posts/2026-08-07-formal-methods-ai-generated-robot-actions/) says it doesn't cover full-body geometry, kinematics or dynamics yet.

An arm needs joint angles. A solver works them out from the approved path, after the prover has given its answer. `run.py` takes moves the prover has approved, runs them on a simulated SO-101 arm with and without arm-limits after that solver, and then sends the path the hand really took back to the prover.

![A yellow SO-101 arm over a small table. The approved path, in blue, goes around a red block that marks the restricted zone.](cell.png)

*Their workcell at 0.12 of its size, with the restricted zone in red and the approved path in blue.*

## The demo's own approved move

In its default mode, their demo ends with one approved move, held to 0.08 m/s because a person is near.

| Joint solver | Then | Furthest a joint is sent past its limit | Fastest point on the arm, as sent | Fastest, simulated | Move |
| --- | --- | ---: | ---: | ---: | --- |
| Ignores joint limits | sent as is | 24.5° | 0.349 m/s | 0.494 m/s | finished in 7.3 s |
| Knows them | sent as is | 0° | 0.103 m/s | 0.127 m/s | finished in 7.3 s |
| Ignores joint limits | arm-limits | 0° | 0.015 m/s | 0.015 m/s | stopped after 1.2 s |
| Knows them | arm-limits | 0° | 0.021 m/s | 0.029 m/s | finished in 66.1 s |

The prover gives the same answer in all four rows, because the joints aren't part of what it's asked.

The second row is a careful setup, and it still goes over the speed cap. The hand keeps to 0.08 m/s, but part of the upper arm is sent at 0.103 m/s to get it there.

## 200 random approved moves

Each goes through four to six random points. A person is near in half of them, so 100 have the cap.

| Joint solver | Then | Moves with a joint sent past its limit | Worst, sent and simulated | Capped moves over the cap, as sent | Fastest point, simulated | Path taken, denied by the prover | Moves finished |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Ignores joint limits | sent as is | 192 | 34.2°, 4.0° | 100 of 100 | 0.893 m/s | 27 | 200 |
| Knows them | sent as is | 0 | 0°, 1.7° | 100 of 100 | 0.262 m/s | 0 | 200 |
| Ignores joint limits | arm-limits | 0 | 0°, 0.1° | 0 of 100 | 0.069 m/s | 0 | 14 |
| Knows them | arm-limits | 0 | 0°, 0.0° | 0 of 100 | 0.069 m/s | 0 | 200 |

With the careful solver, the fastest point on the arm is sent at 1.3 times the cap in the median move and 1.8 times in the worst. It's more than a tenth over in 90 of the 100.

Holding the cap has a price: the capped moves took about 8 times as long with arm-limits, and the others about twice as long.

[Every run](results.json)

## How it works

- **Joint limits.** They're the ones in the arm's model, less 3 degrees at each end. That sent positions stay inside them is what arm-limits proves.
- **The speed cap.** A point on the arm moves no faster than the sum, over the joints, of its distance from each joint times that joint's speed. `run.py` uses the furthest distance any pose allows, and picks joint speeds whose sum stays under the cap. arm-limits then holds those speeds, which it proves. The arithmetic before it is in `run.py`, and isn't part of the proof. It assumes the worst pose at all times, which is why capped moves are slow.
- **Stopping.** The hand has to reach each step of the path before the next one is asked for. If the joints can't get there, the move stops and the arm brakes. When the solver ignores the limits, arm-limits holds the wrist and most moves end this way.

## What this leaves out

- It's a simulation. Nothing here has run on a physical arm.
- The workcell is 2.6 m wide, and an SO-101 reaches about 0.4 m. At 0.12 of its size, the arm can reach every point of it within its limits. Speeds are used as written.
- The solver keeps the gripper pointing down where it can, as you would to pick up a block. The prover's request has no field for the tool's direction. The arm has different joint angles for the same path if it's free to tilt.
- The simulation has no table to hit, and the prover's rule to pause when a person comes within 0.5 m isn't played out.
- The prover looks at 33 points on each segment, so a path can cut a zone's corner between two of them. The random moves were chosen to stay 0.1 m clear of the zone.

## Repeat it

You need arm-limits built as in [the main README](../README.md#use-it), Rust, CMake, a C++ compiler and [uv](https://docs.astral.sh/uv/). Start their service from the folder that holds `arm-limits`. The first build compiles the Z3 solver and took 10 minutes here.

```bash
git clone https://github.com/NVIDIA/OpenShell-Research
cargo run --release --manifest-path OpenShell-Research/projects/use-case-examples/robotics-policy-prover/policy-prover-service/Cargo.toml
```

In another terminal, from the same folder:

```bash
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie
cd arm-limits
uv run --with mujoco==4.2.0 --with mink==1.5.0 --with daqp==0.12.1 openshell/run.py ../mujoco_menagerie
```

It took about 6 minutes on an i5-12400. Add an output file and a number of moves for a shorter run: `openshell/run.py ../mujoco_menagerie out.json 10`. These results are from OpenShell-Research at `f3b362d` and mujoco_menagerie at `75baad4`. The joint solver is [mink](https://github.com/kevinzakka/mink), whose `limits=[]` setting leaves the joint limits out.
