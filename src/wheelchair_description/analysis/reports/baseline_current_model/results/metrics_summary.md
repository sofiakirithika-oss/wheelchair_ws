# Characterisation metrics: baseline_current_model.csv

| phase                    |   n_samples |   duration_s | type    |   target |   ss_actual |   ss_error |   ss_error_pct |   rise_time_s |   overshoot_pct |   settle_time_s |   nominal_r |   kinematic_r |   geometric_r |   r_error_pct |
|:-------------------------|------------:|-------------:|:--------|---------:|------------:|-----------:|---------------:|--------------:|----------------:|----------------:|------------:|--------------:|--------------:|--------------:|
| lin_0.10                 |         301 |         6    | linear  |      0.1 |      0.0979 |     0.0021 |           2.1  |         2.98  |            1.63 |           3.598 |       nan   |       nan     |           nan |        nan    |
| lin_0.20                 |         300 |         5.98 | linear  |      0.2 |      0.1996 |     0.0004 |           0.22 |         0.16  |            4.54 |           0.28  |       nan   |       nan     |           nan |        nan    |
| lin_0.30                 |         300 |         5.98 | linear  |      0.3 |      0.2995 |     0.0005 |           0.17 |         0.32  |            0    |           0.38  |       nan   |       nan     |           nan |        nan    |
| lin_0.40                 |         300 |         5.98 | linear  |      0.4 |      0.283  |     0.117  |          29.24 |         0.281 |            0    |           5.98  |       nan   |       nan     |           nan |        nan    |
| lin_0.50                 |         301 |         6    | linear  |      0.5 |      0.0006 |     0.4994 |          99.87 |       nan     |            0    |           5.997 |       nan   |       nan     |           nan |        nan    |
| lin_0.60                 |         300 |         5.98 | linear  |      0.6 |     -0.0004 |     0.6004 |         100.06 |       nan     |            0    |           5.98  |       nan   |       nan     |           nan |        nan    |
| ang_0.20                 |         251 |         5    | angular |      0.2 |      0.0674 |     0.1326 |          66.28 |       nan     |            0    |           4.999 |       nan   |       nan     |           nan |        nan    |
| ang_0.40                 |         250 |         4.98 | angular |      0.4 |      0.3306 |     0.0694 |          17.35 |         2.04  |           20.93 |           4.98  |       nan   |       nan     |           nan |        nan    |
| ang_0.60                 |         250 |         4.98 | angular |      0.6 |      0.5199 |     0.0801 |          13.35 |         2.44  |            0    |           3.96  |       nan   |       nan     |           nan |        nan    |
| ang_0.80                 |         250 |         4.98 | angular |      0.8 |      0.5601 |     0.2399 |          29.99 |         1.44  |            1.84 |           4.98  |       nan   |       nan     |           nan |        nan    |
| circle_v0.30_w0.30_r1.00 |        1257 |        25.12 | nan     |    nan   |    nan      |   nan      |         nan    |       nan     |          nan    |         nan     |         1   |         2.975 |             0 |        -99.97 |
| circle_v0.30_w0.50_r0.60 |         754 |        15.06 | nan     |    nan   |    nan      |   nan      |         nan    |       nan     |          nan    |         nan     |         0.6 |         0.045 |             0 |        -99.98 |
| circle_v0.30_w0.75_r0.40 |         503 |        10.04 | nan     |    nan   |    nan      |   nan      |         nan    |       nan     |          nan    |         nan     |         0.4 |         0.536 |             0 |        -99.96 |
| circle_v0.20_w0.50_r0.40 |         755 |        15.08 | nan     |    nan   |    nan      |   nan      |         nan    |       nan     |          nan    |         nan     |         0.4 |         1.023 |             0 |        -99.95 |
| spin_0.50                |        1257 |        25.12 | angular |      0.5 |      0.3604 |     0.1396 |          27.91 |         1.84  |           17.65 |          25.118 |       nan   |       nan     |           nan |        nan    |

Whole-run odometry-vs-ground-truth position RMSE: 0.0000 m
(Near zero means the diff-drive plugin is using odometrySource=world. Switch to 'encoder' to study real wheel-odometry drift.)
