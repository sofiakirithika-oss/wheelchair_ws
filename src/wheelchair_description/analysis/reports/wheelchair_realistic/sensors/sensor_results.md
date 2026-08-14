# Realistic model - LIVE stationary sensor capture (Gazebo)

## LiDAR
- total beams: 2000
- FOV: 360 deg, resolution 0.180 deg/beam
- range: 0.30 - 12.0 m
- **valid returns (usable): 100.0%**
- blocked/inside-min-range: 4.6%
- no-return (max range): 0.0%
- mean valid range: 3.10 m

## ToF (should read real distance if clear; ~min if self-occluded)
- rear_left: mean 0.379 m, min 0.367, max 0.391  (50 samples)
- rear_right: mean 0.378 m, min 0.368, max 0.385  (50 samples)
- back_left: mean 0.239 m, min 0.226, max 0.251  (50 samples)
- back_right: mean 0.240 m, min 0.231, max 0.253  (50 samples)
