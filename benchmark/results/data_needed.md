# How much to record, and how long the fit takes

Both SO-101s of 2026-12-15, scored on the locked test logs (`more/<arm>_heldout_b`, six 15 s random
moves, never fitted). Score: mrad RMS per log over all joints, mean over the six logs. Library
entries on the same logs, unfitted: follower `sts3215-follower` 4.62, leader `sts3215-leader` 17.56,
`sts3215-community` 24.32 (follower) and 28.38 (leader).

    cd python && python ../benchmark/data_needed.py --out OUT --jobs 3 --stock-model so101_new_calib.xml
    cd python && python ../benchmark/data_needed.py --out OUT --cli --threads 3
    cd python && python ../benchmark/data_needed.py --out ../benchmark/results/data_needed.jsonl --table

2026-12-24, ActuatorID main (0.21.0), Julia 1.13.5, mujoco 3.10, Mac mini M4 (10 cores, 16 GB).
Every fit and its values are in `data_needed.jsonl`.

## Answer

- **Record:** the default `--record` routine (about two minutes of motion) is enough. On the
  follower 1 minute of random moves already lands at 4.40 to 4.54 mrad, 0.5 minute at 4.46 to 5.03;
  more data than 2 minutes gains under 0.05 mrad.
- **Fit:** the whole `actuatorid-calibrate` command on the routine's logs took 74 to 75 s on 3
  threads (Julia start, fit, per-log fits, files). Fit time grows about in line with the minutes fitted.
- **Start:** keep the neutral start. `library:sts3215-community` is no faster (97 s for the same
  command) and on the follower it is worse on the routine's own logs (5.02 against 4.61 mrad, past the
  0.2 mrad rule) and twice ended in a bad fit (10.04 and 10.58, against 4.45 and 4.61 from neutral on
  the same logs). The stock model's values are no better at any amount and spread up to 7.25.
- **Iterations:** 20 instead of 40 gives the same error within 0.2 mrad from the neutral start
  (record routine: follower 4.60 against 4.61, leader 19.26 both) and saves 6 to 32% of the fit time.
  Not changed: the saving is small next to the recording.

## Caveats

- The locked logs are random moves only. Fits on random-move subsets match them better than fits that
  include the routine's steps and small moves, most of all on the leader: its 0.5 minute subsets
  score 7.1 to 20.0 mrad and the routine 19.3, against 17.6 for the library entry fitted on all
  26 logs. That says more about the test than about how much to record, so the routine is not cut.
- The pool beyond the routine's own logs is random moves (2 minutes from `manual/<arm>_logs`, the
  rest from the held-out folders a and c and the cold and warm ones), so the 4 and 6.5 minute sets
  are mostly random moves.
- Fit times in the table are one Julia thread per fit, three fits at a time, while other jobs
  loaded the machine heavily (load average up to several hundred). Compare them with each other only.
  The command time above was taken on a quiet machine.

## Whole command, follower `--record` logs (9 fitted, mid_random2 kept out)

| Command | Threads | Wall time |
|---|---|---|
| neutral start (default), two runs | 3 | 74, 75 s |
| `--start` sts3215-community, two runs | 3 | 97, 97 s |

## Every set

"0.5 min" to "4 min": 5 random subsets of the pool each (seeds 1 to 5). "quick": the 3 logs of
`--quick`'s plan. "record": the 9 logs the `--record` run fitted. "all": the whole pool.

### Follower

| Data | Minutes | Start | Iterations | mrad, median | min to max | fit s, median | min to max |
|---|---|---|---|---|---|---|---|
| 0.5 min | 0.50 | neutral | 40 | 4.56 | 4.46 to 5.03 | 55 | 40 to 72 |
| 0.5 min | 0.50 | neutral | 20 | 4.57 | 4.53 to 5.04 | 41 | 32 to 60 |
| 0.5 min | 0.50 | community | 40 | 4.62 | 4.46 to 4.95 | 59 | 42 to 90 |
| 0.5 min | 0.50 | community | 20 | 4.59 | 4.56 to 4.96 | 40 | 39 to 75 |
| 0.5 min | 0.50 | stock | 40 | 5.46 | 4.48 to 7.25 | 49 | 43 to 101 |
| 1 min | 1.08 | neutral | 40 | 4.50 | 4.40 to 4.54 | 128 | 109 to 137 |
| 1 min | 1.08 | neutral | 20 | 4.51 | 4.44 to 4.56 | 100 | 94 to 117 |
| 1 min | 1.08 | community | 40 | 4.55 | 4.40 to 4.69 | 158 | 131 to 205 |
| 1 min | 1.08 | community | 20 | 4.60 | 4.43 to 4.74 | 117 | 100 to 158 |
| 1 min | 1.08 | stock | 40 | 4.99 | 4.42 to 6.36 | 176 | 129 to 189 |
| 2 min | 2.08 | neutral | 40 | 4.48 | 4.38 to 4.51 | 223 | 175 to 267 |
| 2 min | 2.08 | neutral | 20 | 4.50 | 4.39 to 4.58 | 208 | 164 to 218 |
| 2 min | 2.08 | community | 40 | 4.53 | 4.38 to 4.62 | 299 | 169 to 396 |
| 2 min | 2.08 | community | 20 | 4.56 | 4.39 to 4.69 | 256 | 146 to 293 |
| 2 min | 2.08 | stock | 40 | 4.53 | 4.40 to 7.19 | 298 | 292 to 379 |
| 4 min | 4.08 | neutral | 40 | 4.47 | 4.39 to 4.61 | 471 | 401 to 498 |
| 4 min | 4.08 | community | 40 | 4.50 | 4.38 to 10.58 | 498 | 237 to 694 |
| quick | 0.58 | neutral | 40 | 4.66 |  | 65 |  |
| quick | 0.58 | neutral | 20 | 4.65 |  | 57 |  |
| quick | 0.58 | community | 40 | 4.67 |  | 107 |  |
| quick | 0.58 | community | 20 | 4.86 |  | 74 |  |
| quick | 0.58 | stock | 40 | 4.68 |  | 77 |  |
| record | 1.75 | neutral | 40 | 4.61 |  | 160 |  |
| record | 1.75 | neutral | 20 | 4.60 |  | 150 |  |
| record | 1.75 | community | 40 | 5.02 |  | 228 |  |
| record | 1.75 | community | 20 | 5.01 |  | 196 |  |
| record | 1.75 | stock | 40 | 4.65 |  | 220 |  |
| all | 6.50 | neutral | 40 | 4.45 |  | 783 |  |
| all | 6.50 | community | 40 | 10.04 |  | 321 |  |

### Leader

| Data | Minutes | Start | Iterations | mrad, median | min to max | fit s, median | min to max |
|---|---|---|---|---|---|---|---|
| 0.5 min | 0.50 | neutral | 40 | 10.78 | 7.12 to 19.96 | 75 | 42 to 94 |
| 0.5 min | 0.50 | neutral | 20 | 10.78 | 7.12 to 19.96 | 46 | 38 to 79 |
| 0.5 min | 0.50 | community | 40 | 9.75 | 7.11 to 19.93 | 70 | 57 to 76 |
| 0.5 min | 0.50 | community | 20 | 9.75 | 7.12 to 19.49 | 49 | 44 to 59 |
| 0.5 min | 0.50 | stock | 40 | 14.54 | 8.00 to 20.45 | 58 | 54 to 84 |
| 1 min | 1.08 | neutral | 40 | 12.05 | 8.75 to 14.72 | 165 | 152 to 195 |
| 1 min | 1.08 | neutral | 20 | 12.00 | 8.61 to 14.72 | 135 | 118 to 155 |
| 1 min | 1.08 | community | 40 | 12.35 | 8.72 to 14.87 | 140 | 128 to 247 |
| 1 min | 1.08 | community | 20 | 11.96 | 8.72 to 14.87 | 115 | 111 to 159 |
| 1 min | 1.08 | stock | 40 | 14.24 | 8.87 to 16.22 | 165 | 99 to 228 |
| 2 min | 2.08 | neutral | 40 | 11.53 | 10.47 to 15.72 | 379 | 278 to 522 |
| 2 min | 2.08 | neutral | 20 | 11.30 | 10.23 to 15.72 | 284 | 256 to 392 |
| 2 min | 2.08 | community | 40 | 12.18 | 11.02 to 15.46 | 429 | 185 to 624 |
| 2 min | 2.08 | community | 20 | 12.02 | 11.02 to 15.92 | 282 | 178 to 360 |
| 2 min | 2.08 | stock | 40 | 15.81 | 10.68 to 17.65 | 255 | 165 to 391 |
| 4 min | 4.08 | neutral | 40 | 15.32 | 11.48 to 16.00 | 754 | 666 to 876 |
| 4 min | 4.08 | community | 40 | 13.03 | 10.84 to 15.83 | 568 | 455 to 778 |
| quick | 0.58 | neutral | 40 | 21.81 |  | 78 |  |
| quick | 0.58 | neutral | 20 | 21.80 |  | 71 |  |
| quick | 0.58 | community | 40 | 20.40 |  | 89 |  |
| quick | 0.58 | community | 20 | 20.33 |  | 72 |  |
| quick | 0.58 | stock | 40 | 22.55 |  | 75 |  |
| record | 1.75 | neutral | 40 | 19.26 |  | 314 |  |
| record | 1.75 | neutral | 20 | 19.26 |  | 213 |  |
| record | 1.75 | community | 40 | 19.37 |  | 317 |  |
| record | 1.75 | community | 20 | 19.38 |  | 240 |  |
| record | 1.75 | stock | 40 | 20.96 |  | 236 |  |
| all | 6.50 | neutral | 40 | 14.96 |  | 1325 |  |
| all | 6.50 | community | 40 | 11.83 |  | 399 |  |

194 fits. Julia start and first compile, once per worker: 9 s, not in the fit times.
