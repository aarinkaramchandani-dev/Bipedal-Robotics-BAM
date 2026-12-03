# Motor model showdown (simulation)

The same biped and the same commands, with three different servo models.

## Average joint error (degrees)

| Motion | Default MuJoCo servo | BAM simple (m1) | BAM detailed (m6) |
|---|---|---|---|
| squat | 0.23 | 1.13 | 1.05 |
| walk | 0.64 | 2.75 | 2.41 |
| fast walk | 1.55 | 7.63 | 6.80 |

## Distance walked (cm)

| Motion | Default MuJoCo servo | BAM simple (m1) | BAM detailed (m6) |
|---|---|---|---|
| walk | 134.7 | 136.4 | 133.5 |
| fast walk | 140.3 | 167.0 | 156.8 |

## What this means

- In the fast walk, BAM's detailed model says the joints lag **6.8°** behind their commands. The default MuJoCo servo says only 1.5°, about **4x too optimistic**.
- The default servo has no friction, no back-EMF and no gearbox inertia, so it snaps to every command. A walking controller tuned on it would expect the real servos to be faster and more precise than they are.
- The knee chart shows the difference: the default servo overshoots and wobbles around every command (MuJoCo's position servo has no damping by default), while BAM's models lag smoothly behind it, as a real geared servo does.
- The gap grows as the motion speeds up (squat -> walk -> fast walk), which is exactly when a walking robot needs its model to be right.
- The robot collapsed in: none of the runs.

## Files

- `fast_walk.gif` - the three models side by side
- `tracking_error.png` - average joint error for each motion and model
- `knee_fast_walk.png` - left knee: command vs. each model
- `distance.png` - how far the robot walks with each model
