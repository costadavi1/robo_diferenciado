# Odometry comparison

Values are the mean over runs; the sample standard deviation is in parentheses. "failed" means the estimator published no usable data.

## ATE RMSE (m)

| world | wheels | stereo VO | ORB VO |
|---|---|---|---|
| textured | 0.237 | 0.034 | 0.626 |
| low_texture | 0.237 | 13.763 | 6.297 |
| repetitive | 0.237 | 0.264 | 2.115 |
| dynamic | 0.237 | 0.055 | 0.835 |
| dark | 0.236 | 0.049 | 2.142 |
| slippery | 1.286 | 0.037 | 0.516 |

## yaw RMSE (deg)

| world | wheels | stereo VO | ORB VO |
|---|---|---|---|
| textured | 0.84 | 0.28 | 9.23 |
| low_texture | 0.85 | 104.75 | 118.79 |
| repetitive | 0.85 | 1.72 | 16.74 |
| dynamic | 0.85 | 0.37 | 11.24 |
| dark | 0.83 | 0.40 | 33.20 |
| slippery | 12.60 | 0.33 | 8.12 |

## final error (m)

| world | wheels | stereo VO | ORB VO |
|---|---|---|---|
| textured | 0.399 | 0.073 | 1.799 |
| low_texture | 0.399 | 25.764 | 9.706 |
| repetitive | 0.399 | 0.404 | 2.272 |
| dynamic | 0.399 | 0.099 | 2.315 |
| dark | 0.398 | 0.095 | 2.544 |
| slippery | 2.462 | 0.080 | 1.565 |

## drift (%)

| world | wheels | stereo VO | ORB VO |
|---|---|---|---|
| textured | 1.11 | 0.20 | 4.99 |
| low_texture | 1.11 | 71.52 | 26.94 |
| repetitive | 1.11 | 1.12 | 6.31 |
| dynamic | 1.11 | 0.27 | 6.43 |
| dark | 1.10 | 0.26 | 7.06 |
| slippery | 6.83 | 0.22 | 4.34 |

## Distance traveled (ground truth)

- textured: 36.02 (0.00) m
- low_texture: 36.02 (0.00) m
- repetitive: 36.02 (0.00) m
- dynamic: 36.02 (0.00) m
- dark: 36.02 (0.00) m
- slippery: 36.03 (0.00) m
