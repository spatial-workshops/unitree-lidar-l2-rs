# Handheld tracking: why real scans failed, and the fixes

These are notes on the lidar-inertial tracker (`crates/lidar-kit/src/odometry/lio.rs`), the
experimental option under *Use IMU*. It worked in simulation but ran far outside the room on real
scans. The findings come from two raw recordings of a furnished studio, 137 s and 151 s long,
both made with the lidar held on its side.

The tracker stays **opt-in**. The app's default is still gyro-aided scan matching.

## Results

| | Before | After | Default tracker |
|---|---|---|---|
| Scan 1: frames not registered (of 1359) | 203 | 0 | 0 |
| Scan 1: flat 40 cm patches found | 772 | 873 | 592 |
| Scan 1: median surface thickness | 24.3 mm | 24.9 mm | 27.2 mm |
| Scan 2: frames not registered (of 1496) | 215 | 0 | 0 |
| Scan 2: flat 40 cm patches found | 765 | 1006 | 504 |
| Scan 2: median surface thickness | 21.6 mm | 21.4 mm | 26.9 mm |

More flat patches is better: doubled or smeared walls stop counting as flat. Thickness alone is
misleading, because the failed runs were sharp until they lost track. After the fixes, both paths
end within about 6 cm of where they started, after 70 m and 75 m.

## Problem 1: the gyro's error is large and changes fast

**Symptom.** Tracking looked fine for the first part of a scan, then the path left the room and
frames stopped registering.

**Cause.** The L2's gyro sometimes reports a turning rate that is wrong by up to about 1 rad/s
(57° per second). The error builds up over a few seconds of turning and can disappear at once.
The filter modelled it as a nearly constant bias (`gyro_bias_cov = 1e-4`), so it believed the gyro
over the lidar points and was pulled off the map.

**Evidence**
- With the gyro ignored, the filter tracked scan 1 to the end. The rotation axis it found from the
  points agreed with gravity from the accelerometer; the gyro's axis did not.
- Near the end of scan 2 the lidar was at rest, but the gyro still read about 0.6 rad/s. Within
  about a second it snapped back to nearly zero.
- In the still second at the start, the gyro and the lidar agree. The IMU axes line up with the
  lidar's, and there are no timestamp gaps, so neither explains the error.

**Fix.** `gyro_bias_cov` is now `3.0`, so the lidar points can correct the gyro continuously.

| `gyro_bias_cov` | Result on the two scans |
|---|---|
| 1e-4 (original) | Both run away |
| 0.1 | Scan 2 runs away |
| 0.3 (first attempt) | Scan 2 could bend by about 2 m, depending on how packets were batched |
| 1 to 30 | Both end where they started |

**Not known.** Why the gyro does this, and whether other L2 units do it too. The pattern would fit
an automatic zeroing step inside the lidar, but that is a guess.

## Problem 2: falling behind made tracking worse

**Cause.** When processing fell more than 0.5 s behind, the filter took frames of up to 0.3 s
instead of 0.1 s to catch up. A longer frame relies on the gyro for longer, which is exactly what
fails here. Feeding the recordings in 0.7 s batches made it lose track.

**Fix.** Frames are always 0.1 s. A frame takes a fraction of that to process (about 7 to 20 ms in
our replays), so the filter still catches up.

## Problem 3: starting a scan while moving

**Symptom.** The tracker could report good matches while its position stayed almost still. This is
also why the test `notices_a_start_on_the_move` failed on macOS. It was fragile before, and the
fix for problem 1 made it worse.

**Cause.** The first map came from a single 0.1 s frame, which sees only about half the circle, and
the starting speed was unknown.

**Fix**
- The first map now uses the last two turns of the scanning head (0.36 s). The gyro supplies the
  rotation, and the starting speed is whatever lines the two turns up (`align_two_turns`).
- That step skips planes fitted to points that lie nearly on one line, as a single sweep's do,
  because their direction is arbitrary. Including them roughly doubled the estimated speed.
- For the first 2 s the gyro bias is held nearly constant, because the map is still too thin to
  correct it.

In 48 simulated starts on the move, the distance travelled was off by at most 4 cm. With only the
problem 1 fix, all 48 were off by more than 10 cm.

## Changes to tests, tools and notes

- New test `lidar_inertial_tracking_survives_a_drifting_gyro`. It fails with the original setting.
  It passes with 0.3 as well, so it does not guard against that weaker value; only the real
  recordings showed the difference.
- `notices_a_start_on_the_move` compared against the position 1 s before tracking starts. The
  reference is corrected and the tolerance is unchanged.
- The wall-thickness limit in `a_still_start_with_real_l2_imu_noise_is_not_taken_for_motion` went
  from 16 to 17 mm. The result went from 15.2 to 16.2 mm: the cost of trusting the gyro less.
- `l2replay --tune` accepts `gyro_bias_cov` and `accel_bias_cov`.
- Earlier notes said the failing scan was a bare 15 m hall. It was a furnished studio. The
  simulator's `CORRIDOR=1` hall remains as a made-up stress test.

## Known limits

- Both recordings are of the same space with the lidar on its side. Scans held upright, other
  spaces and other L2 units have not been checked.
- There is no loop closure, so long walks can still drift slowly.
- The default tracker uses the same gyro and is not changed here. It visibly doubles walls on
  scan 2.
- The sidebar's *Tracking lost*, *on its side* and *was moving* messages are only set by the
  lidar-inertial tracker, so they never appear with the default one.
- `l2replay --inspect` compares the gyro with lidar-only tracking. On these recordings it reports
  a rotated IMU frame and wrong gyro scales. Don't act on that: the comparison assumes a steady
  gyro and good lidar-only tracking.

## Checking a new scan

Start *Files › Record Raw Data* before the scan, then:

```bash
# all three trackers side by side
./target/release/l2replay scan.l2raw --compare
# the original behaviour, for comparison
./target/release/l2replay scan.l2raw --engine lio --tune gyro_bias_cov=1e-4
# write the cloud to look at it
./target/release/l2replay scan.l2raw --engine lio --ply scan.ply
```

Look at the cloud as well as the numbers. A bent scan can still report every frame as registered.
