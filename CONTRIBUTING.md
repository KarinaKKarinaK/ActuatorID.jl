# Contributing

Bug reports, logs from real arms and pull requests are welcome.

## Reporting a problem

Open an issue with:

- what you ran and what you expected
- the Julia version (`julia --version`) and the package versions (`] status`)
- the log file if the problem is a bad fit, or a few lines that reproduce it

A log from real hardware is the most useful thing you can send. Say which arm and
servo it came from, the log rate, and whether the joint carried a load.

## Making a change

1. Fork the repository and create a branch.
2. Run the tests before and after your change:

   ```sh
   julia --project -e 'using Pkg; Pkg.test()'
   ```

3. Add a test for anything you fix or add. Tests use fixed random seeds
   (`StableRNGs`) so they give the same result on every machine.
4. Keep the change small and say in the pull request what it does and how you checked it.

## Style

- Plain names over short ones: `command`, not `u`.
- Angles in radians, times in seconds, everything divided by the joint inertia.
- A comment says why, not what.
- No new dependency for something a few lines can do.

## Adding a servo or an arm

The model is not specific to one motor. To add reference values or a logger for
another servo, put the logger under `hardware/`, state in its docstring whether it
has run on real hardware, and add the values with their source to the README.
