# League results, 12 December 2026: GPS drift

How the global EKF copes with the car's NEO-M9N drifting, in Ravensim ([the world-systems design](../designs/2026-12-12_world-systems.md), W1e). The older scores: [2 Dec](league-results-2026-12-02.md).

The world-systems design's league (W1e, G2): Ravensim's GPS as the car's NEO-M9N
(`sensor_noise:=measured`: white 0.05 m, a drift of 0.49 m per axis over 300 s), the
campus and University Drive tours, `mppi_lag`, on Ben's MacBook. Scored from each run's
`results.json`: the global EKF against Ravensim's truth.

| Choice | How | Runs | Legs reached | EKF off: mean | 95 % | worst | over 1 m |
|---|---|---|---|---|---|---|---|
| A | today: NDT and the GPS into the EKF (`ndt_ekf:=auto`) | 5 | 24/30 | 0.03 m | 0.06 m | 0.29 m | 0 s |
| B | NDT leads, the GPS checks (`--ndt-leads`) | 5 | 24/30 | 0.03 m | 0.06 m | 0.25 m | 0 s |
| C | A, the GPS trusted 3 times less (`gps_cov_scale:=3`) | 5 | 27/30 | 0.03 m | 0.07 m | 0.29 m | 0 s |
| A0 | the GPS alone (`ndt_ekf:=false`) | 3 | 18/18 | 0.51 m | 0.79 m | 0.85 m | 0 s |
| C0 | A0, the GPS trusted 3 times less | 3 | 18/18 | 0.50 m | 0.76 m | 0.86 m | 0 s |

What it says:

- **NDT in the EKF is what keeps the car where it is**: 0.51 m off with the GPS alone,
  0.03 m with NDT. A, B and C can't be told apart: in Ravensim NDT's map is the world's own
  (5 cm off), so the GPS hardly counts.
- **Trusting the GPS less doesn't help** (A0 0.51 m, C0 0.50 m): the drift is slow
  (minutes), so the EKF can't average it away, only follow it more slowly.
- So the car's 6 Dec drive (the EKF 1.4-1.8 m off with NDT 5 cm off) points at NDT not
  feeding the EKF there, not at the GPS's weight. On the car, check `ndt_ekf` and its map.
- **Every leg missed (6 in A, 6 in B, 3 in C) was the sensor watchdog**, not the GPS:
  `odom DISAGREE`, the wheels and the IMU 0.5 m/s apart over 1.5 s, latched before the goal.
  The measured IMU's accelerometer bias (`imu_yahboom.yaml`, a GUESS) drifts its speed.
  The threshold is unchanged; the IMU model needs the stand recording (physics and sensor
  parts, step 0).
- Not run: the reruns at tau 60 s and 900 s (the design's). With NDT in, tau can't show.
