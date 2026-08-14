# Navigation-efficiency vs sensor placement

| config | verdict | tripped | collided | reverse_distance_m | stop_margin_m | min_rear_tof_m | margin_at_trip_m |
|---|---|---|---|---|---|---|---|
| baseline | SAFE STOP | True | False | 0.0 | 1.15 | 0.02 | 1.15 |
| tof_high | SAFE STOP | True | False | 0.0 | 1.15 | 0.02 | 1.15 |
| tof_rear_back | SAFE STOP | True | False | 0.0 | 1.15 | 0.02 | 1.15 |
| tof_rear_fwd | SAFE STOP | True | False | 0.0 | 1.15 | 0.22 | 1.15 |
