Where the servos' acceleration limit comes from. Registers of both SO-101 arms, read 2026-12-14, servos 1 to 6:

| Register | Follower | Leader |
|---|---|---|
| 41, Acceleration | set by whoever drives the arm, 0 after a power cycle | the same |
| 85, Maximum_Acceleration | 254 on all | 254 on all |
| 86, Acceleration_Multiplier | 1 on all | 100, **1**, 100, 100, 100, 100 |

[BAM](https://github.com/Rhoban/bam) documents the rule: one unit is 100 counts/s^2, and Acceleration = 0 stands for
multiplier times maximum. 254 units are 39 rad/s^2.

- Follower: 0 and 254 mean the same limit, so the arm moves alike at both ([check](so101_ramp_check.md)), and the limit
  measured here, 39 to 40 rad/s^2, is the one the registers give.
- Leader at 0: 39 rad/s^2 on the shoulder lift and practically none elsewhere. `fit_acceleration` had found this from
  motion alone, before the registers were read: 40 on the shoulder lift, no limit on the other five
  ([fit](so101leader_per_joint_limit.md)).
- Leader at 254: the registers say 39 everywhere. Up to 0.15.0 the fit of the `--record` logs found 80 on five joints:
  its 8-iteration screen ranked 80 ahead of 40, and the fit made up for the higher limit with extra delay. Peak
  accelerations measured from the positions are 37 to 47 rad/s² (median), as a 39 ramp gives. Since 0.16.0 the two
  best candidates are fitted to the end, and the fit finds 40 on every joint (held out 9.3 to 9.0 mrad).

So record an arm with the Acceleration it will run with. LeRobot writes 254, and so does `--record`. The leader logs in
`logs_leader2` were recorded at 0 and the control runs played at 254: fits of those logs, of either tool, describe a
slightly different arm. The comparisons on the `--record` logs ([table](head_to_head.md)) do not have this mismatch.
