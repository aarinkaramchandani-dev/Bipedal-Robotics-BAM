# Sim-to-real gap test (simulation)

The "real robot" is a **simulated stand-in** (BAM m6 with worn-servo changes), not hardware.

## Average joint difference from the stand-in (degrees)

| Motion | Default MuJoCo servo | BAM simple (m1) | BAM detailed (m6) |
|---|---|---|---|
| squat | 1.17 | 0.10 | 0.06 |
| step in place | 1.72 | 0.32 | 0.10 |
| walk | 2.60 | 0.41 | 0.15 |
| fast walk | 7.41 | 0.71 | 0.45 |

## Distance walked (cm)

| Motion | Stand-in 'real' servo (sim) | Default MuJoCo servo | BAM simple (m1) | BAM detailed (m6) |
|---|---|---|---|---|
| walk | 134.2 | 134.7 (+0.3%) | 136.4 (+1.6%) | 133.5 (-0.5%) |
| fast walk | 154.2 | 140.3 (-9.0%) | 167.0 (+8.4%) | 156.8 (+1.7%) |

## What this means

- In the fast walk, the default MuJoCo sim is off from the stand-in robot by **7.4°** on average. BAM's detailed model is off by only **0.45°**, about **17x closer**.
- BAM's model still isn't perfect, because the stand-in's servos are more worn than BAM's model assumes. This is the gap that fitting our own model (bam_pipeline.py) on real recordings is meant to close.
- The default sim also got the fast-walk distance wrong by 9%, while BAM m6 was within 2%.
- Takeaway for the team: train or tune walking in a sim with BAM servos, not the default ones. Otherwise the real robot's joints will lag behind and drift from what the sim promised.

## Files

- `fast_walk.gif` - stand-in robot vs. default sim vs. BAM m6
- `gap_per_motion.png` - sim-to-real gap for each motion and sim
- `knee_vs_standin.png` - left knee: each sim vs. the stand-in robot
