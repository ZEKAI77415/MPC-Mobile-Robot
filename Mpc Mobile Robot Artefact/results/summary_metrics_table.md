| scenario   | controller   |   rms_error |   max_error |   mean_compute_time |   p95_compute_time |   control_smoothness |   success_rate |
|:-----------|:-------------|------------:|------------:|--------------------:|-------------------:|---------------------:|---------------:|
| straight   | mpc          |      0.1248 |      0.6403 |              0.0031 |             0.004  |               1.3827 |              1 |
| straight   | pure_pursuit |      1.2728 |      3.3099 |              0      |             0      |               0.2074 |              1 |
| circle     | mpc          |      0.2181 |      0.4191 |              0.0016 |             0.0037 |               1.2544 |              1 |
| circle     | pure_pursuit |      0.4021 |      0.6596 |              0      |             0      |               0.3973 |              1 |
| figure8    | mpc          |      0.013  |      0.0748 |              0.0015 |             0.0036 |               0.3941 |              1 |
| figure8    | pure_pursuit |      1.8957 |      3.4226 |              0      |             0      |               0.5386 |              1 |