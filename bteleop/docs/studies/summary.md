# Simulation studies

## Surfaces x methods, scripted operator: peak true normal force [N] (x = fail)

| surface | baseline | A | B | C | X | Xfixed | Xoracle | Xguide |
|---|---|---|---|---|---|---|---|---|
| plate | 109.5 x | 25.3 x | 25.3 x | 12.3 | 8.9 | 8.7 | 8.7 | 8.9 |
| slope | 109.4 x | 25.2 x | 25.2 x | 12.3 | 8.9 | 8.8 | 8.8 | 8.9 |
| cylinder | 171.2 x | 50.5 x | 50.5 x | 35.0 x | 9.1 | 9.1 | 8.7 | 9.1 |
| dome | 130.4 x | 31.0 x | 31.0 x | 14.0 | 8.8 | 8.8 | 8.9 | 8.7 |
| sshape | 202.3 x | 68.3 x | 68.3 x | 50.2 x | 10.4 | 12.8 | 10.2 | 10.4 |
| wall | 109.2 x | 25.3 x | 25.3 x | 12.3 | 9.0 | 8.8 | 8.8 | 9.0 |

## Surfaces x methods, reactive operator: peak true normal force [N] (x = fail)

| surface | baseline | A | B | C | X | Xfixed | Xoracle | Xguide |
|---|---|---|---|---|---|---|---|---|
| plate | 109.5 x | 13.7 | 14.9 | 12.3 | 8.9 | 8.7 | 8.7 | 8.9 |
| slope | 109.4 x | 13.7 | 14.9 | 12.2 | 8.9 | 8.8 | 8.8 | 8.9 |
| cylinder | 171.2 x | 27.1 x | 27.1 x | 27.1 x | 9.1 | 9.1 | 8.7 | 9.1 |
| dome | 130.4 x | 14.4 | 15.7 | 12.8 | 8.8 | 8.8 | 8.9 | 8.7 |
| sshape | 202.3 x | 41.0 x | 41.0 x | 41.0 x | 10.4 | 12.8 | 10.2 | 10.4 |
| wall | 109.2 x | 13.8 | 14.9 | 12.2 | 9.0 | 8.8 | 8.8 | 9.0 |

## Gain study (plate, scripted operator, R2 fully pressed = 20 mm)

| method | K_P | K_D | zeta | peak [N] | mean [N] | std [N] | result |
|---|---|---|---|---|---|---|---|
| A | 500 | 63.2 | 1.0 | 10.963 | 9.696 | 0.994 | pass |
| C | 500 | 63.2 | 1.0 | 10.963 | 9.696 | 0.994 | pass |
| A | 1000 | 89.4 | 1.0 | 18.246 | 17.683 | 1.793 | pass |
| C | 1000 | 89.4 | 1.0 | 12.945 | 9.926 | 0.489 | pass |
| A | 1500 | 109.5 | 1.0 | 25.255 | 24.418 | 2.731 | fail |
| C | 1500 | 109.5 | 1.0 | 12.251 | 9.836 | 0.442 | pass |
| A | 3000 | 154.9 | 1.0 | 41.034 | 39.533 | 5.005 | fail |
| C | 3000 | 154.9 | 1.0 | 13.749 | 9.679 | 0.448 | pass |
| A | 6000 | 219.1 | 1.0 | 59.7 | 57.33 | 7.857 | fail |
| C | 6000 | 219.1 | 1.0 | 12.868 | 9.465 | 0.366 | pass |
| A | 1500.0 | 32.9 | 0.3 | 127.588 | 66.744 | 42.454 | fail |
| C | 1500.0 | 32.9 | 0.3 | 45.161 | 26.158 | 14.004 | fail |
| A | 1500.0 | 54.8 | 0.5 | 25.375 | 24.321 | 3.045 | fail |
| C | 1500.0 | 54.8 | 0.5 | 11.371 | 9.86 | 0.422 | pass |
| A | 1500.0 | 76.7 | 0.7 | 25.27 | 24.36 | 2.905 | fail |
| C | 1500.0 | 76.7 | 0.7 | 10.936 | 9.932 | 0.388 | pass |
| A | 1500.0 | 109.5 | 1.0 | 25.255 | 24.418 | 2.731 | fail |
| C | 1500.0 | 109.5 | 1.0 | 12.251 | 9.836 | 0.442 | pass |
| A | 1500.0 | 164.3 | 1.5 | 25.256 | 24.515 | 2.469 | fail |
| C | 1500.0 | 164.3 | 1.5 | 14.937 | 9.841 | 0.64 | pass |

Theory for A: f = K_eq x depth, K_eq = K_P K_e/(K_P + K_e), K_e = 5000 N/m.

## R2 press speed vs transient overshoot (scripted, R2 fully pressed)

| surface | method | press time constant [s] | peak [N] | mean [N] | result |
|---|---|---|---|---|---|
| plate | A | 0.05 | 39.145 | 25.21 | fail |
| plate | A | 0.1 | 26.318 | 25.052 | fail |
| plate | A | 0.15 | 25.255 | 24.894 | fail |
| plate | A | 0.2 | 25.255 | 24.736 | fail |
| plate | A | 0.3 | 25.255 | 24.419 | fail |
| plate | A | 0.5 | 25.255 | 23.786 | fail |
| plate | A | 1.0 | 25.234 | 22.205 | fail |
| plate | C | 0.05 | 24.81 | 9.639 | fail |
| plate | C | 0.1 | 22.988 | 9.688 | fail |
| plate | C | 0.15 | 19.512 | 9.739 | pass |
| plate | C | 0.2 | 16.138 | 9.769 | pass |
| plate | C | 0.3 | 12.274 | 9.836 | pass |
| plate | C | 0.5 | 12.037 | 9.887 | pass |
| plate | C | 1.0 | 10.861 | 9.812 | pass |
| wall | A | 0.05 | 39.088 | 25.22 | fail |
| wall | A | 0.1 | 26.288 | 25.177 | fail |
| wall | A | 0.15 | 25.245 | 25.134 | fail |
| wall | A | 0.2 | 25.243 | 25.091 | fail |
| wall | A | 0.3 | 25.243 | 25.005 | fail |
| wall | A | 0.5 | 25.242 | 24.832 | fail |
| wall | A | 1.0 | 25.241 | 24.399 | fail |
| wall | C | 0.05 | 24.774 | 9.603 | fail |
| wall | C | 0.1 | 22.961 | 9.662 | fail |
| wall | C | 0.15 | 19.504 | 9.722 | pass |
| wall | C | 0.2 | 16.13 | 9.761 | pass |
| wall | C | 0.3 | 12.266 | 9.845 | pass |
| wall | C | 0.5 | 12.066 | 9.933 | pass |
| wall | C | 1.0 | 10.899 | 9.936 | pass |

## Controller on the ideal force vs on the joint-torque estimate (scripted)

| surface | method | peak ideal | peak est. | mean ideal | mean est. | est. RMS err [N] |
|---|---|---|---|---|---|---|
| plate | A | 25.104 | 25.255 | 24.25 | 24.419 | 0.28 |
| plate | C | 12.195 | 12.274 | 9.712 | 9.836 | 0.302 |
| plate | X | 7.021 | 8.914 | 5.068 | 5.043 | 0.238 |
| slope | A | 25.087 | 25.235 | 24.248 | 24.417 | 0.266 |
| slope | C | 12.195 | 12.261 | 9.71 | 9.826 | 0.3 |
| slope | X | 7.027 | 8.943 | 5.068 | 5.042 | 0.233 |
| cylinder | A | 50.28 | 50.486 | 40.398 | 40.591 | 0.309 |
| cylinder | C | 34.853 | 35.056 | 26.045 | 26.24 | 0.327 |
| cylinder | X | 7.704 | 9.109 | 4.962 | 4.929 | 0.232 |
| dome | A | 30.936 | 30.97 | 28.889 | 28.913 | 0.296 |
| dome | C | 13.846 | 13.999 | 13.656 | 13.814 | 0.296 |
| dome | X | 6.831 | 8.833 | 4.707 | 4.701 | 0.186 |
| wall | A | 25.088 | 25.243 | 24.85 | 25.005 | 0.314 |
| wall | C | 12.197 | 12.266 | 9.722 | 9.845 | 0.22 |
| wall | X | 7.043 | 8.955 | 5.0 | 5.014 | 0.148 |

## Force-estimate robustness: wrong robot model (all link masses and inertias scaled)

| method | surface | mass error [%] | est. RMS err [N] | peak [N] | mean [N] | result |
|---|---|---|---|---|---|---|
| C | plate | -10 | 1.396 | 12.981 | 10.654 | pass |
| X | dome | -10 | 1.004 | 8.948 | 4.96 | pass |
| C | wall | -10 | 0.353 | 12.916 | 10.134 | pass |
| C | plate | -3 | 0.496 | 12.412 | 10.076 | pass |
| X | dome | -3 | 0.347 | 8.935 | 4.791 | pass |
| C | wall | -3 | 0.221 | 12.506 | 9.939 | pass |
| C | plate | -1 | 0.324 | 12.345 | 9.925 | pass |
| X | dome | -1 | 0.21 | 8.862 | 4.732 | pass |
| C | wall | -1 | 0.218 | 12.327 | 9.884 | pass |
| C | plate | 0 | 0.302 | 12.274 | 9.836 | pass |
| X | dome | 0 | 0.186 | 8.833 | 4.701 | pass |
| C | wall | 0 | 0.22 | 12.266 | 9.845 | pass |
| C | plate | 1 | 0.341 | 12.2 | 9.758 | pass |
| X | dome | 1 | 0.215 | 8.805 | 4.668 | pass |
| C | wall | 1 | 0.227 | 12.202 | 9.819 | pass |
| C | plate | 3 | 0.538 | 12.046 | 9.607 | pass |
| X | dome | 3 | 0.358 | 8.85 | 4.599 | pass |
| C | wall | 3 | 0.251 | 12.07 | 9.762 | pass |
| C | plate | 10 | 1.451 | 11.624 | 9.085 | pass |
| X | dome | 10 | 1.023 | 8.736 | 4.309 | pass |
| C | wall | 10 | 0.403 | 11.67 | 9.573 | pass |

## Force-estimate robustness: torque noise vs contact threshold

| method | surface | noise [Nm] | contact thr. [N] | est. RMS err [N] | peak [N] | mean [N] | result |
|---|---|---|---|---|---|---|---|
| C | plate | 0.0 | 0.5 | 0.302 | 12.274 | 9.836 | pass |
| X | dome | 0.0 | 0.5 | 0.186 | 8.833 | 4.701 | pass |
| C | wall | 0.0 | 0.5 | 0.22 | 12.266 | 9.845 | pass |
| C | plate | 0.0 | 1.5 | 0.3 | 12.465 | 9.85 | pass |
| X | dome | 0.0 | 1.5 | 0.183 | 8.638 | 4.702 | pass |
| C | wall | 0.0 | 1.5 | 0.221 | 12.449 | 9.858 | pass |
| C | plate | 0.1 | 0.5 | 0.395 | 12.38 | 9.909 | pass |
| X | dome | 0.1 | 0.5 | 0.312 | 9.044 | 4.732 | pass |
| C | wall | 0.1 | 0.5 | 0.375 | 12.278 | 9.953 | pass |
| C | plate | 0.1 | 1.5 | 0.392 | 12.561 | 9.942 | pass |
| X | dome | 0.1 | 1.5 | 0.311 | 8.851 | 4.732 | pass |
| C | wall | 0.1 | 1.5 | 0.375 | 12.433 | 9.953 | pass |
| C | plate | 0.3 | 0.5 | 0.699 | 0.0 | 0.0 | fail: no contact |
| X | dome | 0.3 | 0.5 | 4.025 | 0.0 | 0.0 | fail: timeout; no contact; joint limit |
| C | wall | 0.3 | 0.5 | 0.868 | 0.0 | 0.0 | fail: no contact |
| C | plate | 0.3 | 1.5 | 0.797 | 12.688 | 10.033 | pass |
| X | dome | 0.3 | 1.5 | 0.759 | 9.072 | 4.774 | pass |
| C | wall | 0.3 | 1.5 | 0.937 | 12.619 | 10.146 | pass |

## Observer gain K_O vs torque noise (C on the plate, contact threshold 1.5 N)

| K_O [1/s] | noise [Nm] | est. RMS err [N] | est. max err [N] | peak [N] |
|---|---|---|---|---|
| 20 | 0.0 | 0.883 | 6.09 | 15.795 |
| 20 | 0.3 | 1.034 | 6.955 | 16.238 |
| 60 | 0.0 | 0.3 | 2.703 | 12.465 |
| 60 | 0.3 | 0.797 | 3.351 | 12.688 |
| 200 | 0.0 | 0.031 | 0.393 | 12.357 |
| 200 | 0.3 | 1.537 | 4.33 | 0.0 |

## Curved surfaces: paper method vs extension (scripted)

| surface | method | peak [N] | mean [N] | RMS err to 5 N | normal err [deg] | path err [mm] | result |
|---|---|---|---|---|---|---|---|
| cylinder | C | 35.049 | 26.231 | 22.514 | 11.506 | 2.359 | fail |
| cylinder | X | 9.108 | 4.929 | 0.597 | 1.91 | 1.963 | pass |
| cylinder | Xfixed | 9.099 | 5.433 | 1.928 | 11.039 | 2.024 | pass |
| cylinder | Xoracle | 8.742 | 4.963 | 0.326 | 0.0 | 0.295 | pass |
| dome | C | 13.999 | 13.814 | 8.841 | 16.68 | 1.917 | pass |
| dome | X | 8.833 | 4.701 | 0.431 | 2.059 | 1.887 | pass |
| dome | Xfixed | 8.833 | 5.307 | 0.472 | 16.512 | 1.911 | pass |
| dome | Xoracle | 8.872 | 4.933 | 0.261 | 0.0 | 1.222 | pass |
| sshape | C | 50.215 | 23.7 | 23.608 | 26.404 | 5.432 | fail |
| sshape | X | 10.423 | 5.124 | 0.939 | 3.354 | 3.875 | pass |
| sshape | Xfixed | 12.79 | 6.547 | 4.436 | 23.425 | 4.525 | pass |
| sshape | Xoracle | 10.177 | 5.021 | 0.75 | 0.0 | 0.081 | pass |

## Path guidance (shared control): X vs Xguide, operator with sideways drift (3 seeds)

| surface | drift | method | path err RMS [mm] | path err max [mm] | peak [N] | time [s] | pass |
|---|---|---|---|---|---|---|---|
| dome | 0.0 | X | 1.9 | 8.9 | 8.8 | 14.1 | 3/3 |
| dome | 0.0 | Xguide | 0.9 | 2.3 | 8.7 | 14.0 | 3/3 |
| dome | 1.0 | X | 11.4 | 21.2 | 8.9 | 11.9 | 3/3 |
| dome | 1.0 | Xguide | 1.8 | 4.5 | 8.7 | 13.0 | 3/3 |
| dome | 2.0 | X | 20.6 | 34.6 | 8.9 | 10.3 | 0/3 |
| dome | 2.0 | Xguide | 2.9 | 7.6 | 8.7 | 11.6 | 3/3 |
| wall | 0.0 | X | 1.9 | 4.6 | 9.0 | 26.2 | 3/3 |
| wall | 0.0 | Xguide | 1.2 | 3.5 | 9.0 | 27.2 | 3/3 |
| wall | 1.0 | X | 10.1 | 24.2 | 9.0 | 19.7 | 3/3 |
| wall | 1.0 | Xguide | 2.0 | 4.9 | 9.0 | 26.0 | 3/3 |
| wall | 2.0 | X | 18.8 | 40.9 | 9.0 | 15.1 | 2/3 |
| wall | 2.0 | Xguide | 3.0 | 6.6 | 9.0 | 22.2 | 3/3 |
