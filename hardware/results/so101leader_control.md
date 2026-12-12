Commands designed in MuJoCo with each fit of the SO-101 leader arm, played on the leader (`ARM=leader sh hardware/sim_to_real_policy.sh`). Error to the reference path, mrad RMS, 3 runs each.

## Fits on two logs

| Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| plain (3 runs) | 26.4 | 18.2 | 57.5 | 34.2 | 23.3 | 12.2 | 32.1 |
| official (3 runs) | 25.8 | 16.0 | 62.6 | 32.7 | 22.0 | 10.7 | 32.9 |
| mujoco_sysid (3 runs) | 9.8 | 7.7 | 53.3 | 14.5 | 7.9 | 5.8 | 23.5 |
| actuatorid (3 runs) | 15.6 | 8.6 | 78.2 | 18.4 | 17.7 | 5.0 | 34.4 |

## Fits on three logs (one random move added; both tools)

| Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| plain (3 runs) | 27.8 | 18.4 | 57.8 | 33.7 | 23.9 | 12.0 | 32.4 |
| official (3 runs) | 27.2 | 16.2 | 60.1 | 33.1 | 22.3 | 11.3 | 32.5 |
| mujoco_sysid (3 runs) | 9.7 | 7.5 | 73.3 | 16.5 | 8.5 | 5.5 | 31.4 |
| actuatorid (3 runs) | 12.6 | 8.7 | 67.2 | 16.7 | 18.2 | 5.3 | 30.0 |

Every set of commands leaves 53 to 78 mrad at the leader's elbow, more than sending the path
itself (57). On the other joints the two tools trade
places, and `mujoco.sysid` is clearly closer on the wrist roll. Fitted on two logs our values
had implausible spots (wrist roll gain 293, friction 6 N m) and our commands lost (34.4
against 23.5); on three logs those are gone and the totals are level (30.0 against 31.4).
Inconclusive: no claim either way for control on the leader. In replay against held-out logs
ours is closer with both training sets (13.7 against 17.3, 12.8 against 15.3).

## The six-log fit (added after the release)

| Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| actuatorid_6logs (3 runs) | 16.7 | 13.6 | 110.2 | 21.9 | 19.5 | 4.7 | 47.4 |

Worse, mostly at the elbow. Replay on held-out logs (11.0 mrad with six logs) is the
leader result to trust.

## The same path, twice as slow (`SLOW=2`)

| Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| plain (3 runs) | 28.7 | 7.9 | 62.7 | 31.4 | 22.2 | 10.2 | 32.7 |
| official (3 runs) | 30.1 | 7.3 | 65.5 | 30.3 | 22.6 | 9.1 | 33.6 |
| mujoco_sysid, three logs (3 runs) | 22.9 | 28.9 | 146.2 | 88.6 | 38.0 | 5.7 | 73.1 |
| actuatorid, three logs (3 runs) | 37.8 | 17.8 | 141.4 | 53.9 | 54.5 | 5.2 | 67.8 |
| actuatorid, six logs (3 runs) | 34.1 | 17.4 | 152.2 | 74.0 | 57.1 | 3.9 | 74.6 |

Speed is not the problem: sent as it is, the path leaves the same error at the elbow slow
(62.7) as fast (57.8). The leader's elbow sags by a steady amount, and the command design
(`design` in `hardware/sim_to_real_policy.py`) fails to make up for it even in simulation
(64 to 74 mrad in each tool's own model), so every model-based set does worse than none. A
fault of the test's designer on this arm, shared by both tools, not of the fits.
