# Bipedal Robotics: Servo Modeling with BAM

Our team is building a small walking (bipedal) robot. Before a robot learns to walk in a computer simulation, the simulated motors have to behave like the real ones. If they don't, a walk that works in simulation falls over in real life.

This project makes the simulation of our motor, the **Feetech STS3215** servo, match the real thing. It uses [BAM (Better Actuator Models)](https://github.com/Rhoban/bam), an open-source tool from the Rhoban robotics team that models motor friction much more accurately than standard simulators.

*by Aarin Karamchandani*

## Biped simulation experiments

We built a small simulated biped (6 joints, one STS3215 at each) and asked: **does the motor model change how the robot moves?** All results below are simulation only.

![Fast walk with three servo models](biped_results/showdown/fast_walk.gif)

**1. Motor model showdown.** The same walk, three ways: MuJoCo's default servo, BAM's simple model and BAM's detailed model. The default servo is ideal: no friction, no gearbox and no speed limit, so it snaps to every command. BAM's servos lag behind the commands like a real geared motor. In the fast walk, the default sim says the joints are about 4× more accurate than BAM predicts.

![Left knee during the fast walk](biped_results/showdown/knee_fast_walk.png)

**2. Sim-to-real gap.** We don't have the robot yet, so the "real robot" is a **simulated stand-in**: the same biped with worn-servo changes (more friction, weaker motor). Each sim got the same commands, and we measured how far it ended up from the stand-in.

| Fast walk | Joint difference from stand-in | Distance walked vs. stand-in |
|---|---|---|
| Default MuJoCo servo | 7.41° | 9% short |
| BAM simple (m1) | 0.71° | 8% too far |
| **BAM detailed (m6)** | **0.45°** | **2% too far** |

BAM's detailed model is about **17× closer** to the stand-in than the default sim. Takeaway for the team: tune or train walking with BAM servos in the sim, not the default ones.

![Sim-to-real gap per motion](biped_results/sim_to_real/gap_per_motion.png)

Full numbers: [showdown report](biped_results/showdown/report.md) · [sim-to-real report](biped_results/sim_to_real/report.md)

> The biped in [biped/biped.xml](biped/biped.xml) is a placeholder until the team's SolidWorks model is exported. Its torso rides on a guide rail (it stays upright but can move forward and up/down), so we can study the motors before we have a balance controller.

## What we've done so far

| Week | What we did |
|---|---|
| 1–2 | Read the BAM paper and code. Learned its six friction models (m1 is the simplest, m6 the most detailed). |
| 3 | Ran our first simulation: one STS3215 lifting a 100 g weight on a 15 cm arm. |
| 4–5 | Tested 35 arm-length and weight combinations in simulation to plan our test rig. |
| 6 | Built a one-command pipeline that checks a servo model against recordings and fits a better one. |
| 7 | Wrote a script to record our real servos safely, plus a practice mode that works without hardware. |
| 8 | Built a tool that compares a whole robot to its simulation, joint by joint. |
| 9+ | Built a simulated biped and ran two experiments: a motor model showdown and a sim-to-real gap test. |

The full week-by-week notes are in [docs/progress-log.md](docs/progress-log.md).

![The simulated STS3215 holding its arm](images/simulation.jpg)

## Key results

**1. Test-rig sizing.** We simulated how much the servo sags when it holds its arm flat with different weights. It handles almost everything. Only 1 kg on a 25 cm arm is a problem (9.6° of sag). Our recommended rig uses **10–20 cm arms with 100–750 g weights**.

![Rig sweep heatmap](rig_sweep_heatmap.png)

**2. Model check on practice recordings.** We made 12 practice recordings and ran them through the pipeline. It correctly picked BAM's detailed model as the best match. Error is the average distance, in degrees, between where the simulated arm is and where the recorded arm is.

| Model | Average error |
|---|---|
| BAM simple model (m1) | 1.70° |
| BAM detailed model (m6) | **0.42°** |
| Our fitted simple model (m1) | 0.64° |

**3. Whole-robot check on a fake 3-joint arm.** BAM's detailed model matched about **twice as well** as the simple one (0.21° vs. 0.43° average error). The tool also catches setup mistakes: when we set the elbow 4° off on purpose, it noticed and suggested the fix.

## What's in this repo

| File | What it does |
|---|---|
| `test_sts3215.py` | Simulates one servo lifting a weight and plots the result |
| `test_sts3215_live.py` | Same, but opens a live 3D viewer |
| `rig_sweep_sts3215.py` | Tries many arm lengths and weights to plan the test rig |
| `bam_pipeline.py` | One command: check BAM's models on recordings, fit a new one, write a report |
| `record_sts3215.py` | Records a real STS3215 on the test rig (or a simulated one with `--practice`) |
| `robot_compare.py` | Compares a whole robot to its simulation, joint by joint |
| `make_fake_robot.py` | Makes a fake 3-joint arm and recording for testing `robot_compare.py` |
| `experiment_motor_showdown.py` | Biped: same motions with the default servo, BAM m1 and BAM m6 |
| `experiment_sim_to_real_gap.py` | Biped: how far each sim is from a simulated stand-in "real" robot |
| `biped/` | The biped model, shared simulation code and chart style |
| `servo_models.py` | Loads the STS3215 models (BAM m1–m6 and the stand-in) in one place |
| `tests/` | Automated tests (`uv run pytest`) |
| `biped_results/` | GIFs, charts and reports from the biped experiments |
| `results/`, `robot_results/` | Reports and charts from our test runs |
| `data_raw/` | The 12 practice recordings |

## How to run it

You need [uv](https://docs.astral.sh/uv/). It installs Python 3.12 and BAM for you.

```bash
uv sync

# Simulate one servo
uv run python test_sts3215.py

# Plan the test rig
uv run python rig_sweep_sts3215.py

# Make practice recordings, then check and fit models on them
uv run python record_sts3215.py --practice --mass 0.2 --length 0.15 --arm-mass 0.02
uv run python bam_pipeline.py --raw data_raw

# Compare a (fake) robot to its simulation
uv run python make_fake_robot.py
uv run python robot_compare.py --robot fake_robot.xml --recording fake_robot_recording.csv

# Biped experiments (a few seconds each) and tests
uv run python experiment_motor_showdown.py
uv run python experiment_sim_to_real_gap.py
uv run pytest
```

To record a real servo, install the hardware extra first: `uv sync --extra hardware`.

## Next steps

- Build the physical test rig and record our real STS3215 servos.
- Run the pipeline on those real recordings.
- Turn our robot's SolidWorks design into a simulation file and compare it to the real robot.

## Credits

- BAM is by Marc Duclusaud and Grégoire Passault (Rhoban), released under the Apache 2.0 license: [github.com/Rhoban/bam](https://github.com/Rhoban/bam).
- Paper: [*Extended Friction Models for the Physics Simulation of Servo Actuators*](https://arxiv.org/abs/2410.08650).
