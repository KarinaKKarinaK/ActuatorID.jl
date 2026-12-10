| Arm | Joints | Dynamics check | `kp` | `kv` | `damping` | `friction` | `limit` | `armature` | Error left | Fit time |
|---|---|---|---|---|---|---|---|---|---|---|
| so100 | 6 | 9e-11 | 4.4% (6) | 3.1% (6) | n/a | 80.0% (6) | 3.3% (6) | 1.5% (6) | 0.6 to 1.1 mrad | 26 s |

First 4 seconds of the log (`ZOO_SECONDS=4`). Each cell is the largest difference from
the true value over the joints, with the number of joints it covers in brackets.
The industrial arms are not listed: their motor models are stiff and a fit takes many
minutes per arm with the explicit solver.
