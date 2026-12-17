# References

The methods in ActuatorID.jl come from published work. This page lists each source
and says what the package takes from it.

## Actuator and friction models

- S. Duclusaud, G. Passault, V. Padois, O. Ly. *Extended Friction Models for the Physics
  Simulation of Servo Actuators.* 2024. [arXiv:2410.08650](https://arxiv.org/abs/2410.08650).
  Friction that grows with the load a gearbox transmits. Used for `load_friction`.
  The accompanying software, [BAM](https://github.com/Rhoban/bam), is the closest
  existing tool.
- C. Canudas de Wit, H. Olsson, K. J. Åström, P. Lischinsky. *A New Model for Control of
  Systems with Friction.* IEEE Transactions on Automatic Control 40(3), 1995.
  [doi:10.1109/9.376053](https://doi.org/10.1109/9.376053).
  The LuGre model and the Stribeck effect: friction is highest as motion starts. The
  learned friction term is tested on a joint with this behaviour. A sign function is
  smoothed here, as there, so that the model stays differentiable.
- M. Nordin, P.-O. Gutman. *Controlling Mechanical Systems with Backlash: A Survey.*
  Automatica 38(10), 2002. [doi:10.1016/S0005-1098(02)00047-X](https://doi.org/10.1016/S0005-1098(02)00047-X).
  Backlash as a dead zone between a motor side and a load side. Used for `backlash`,
  and for the caution that backlash is hard to observe with one sensor.

## Learned models

- C. Rackauckas, Y. Ma, J. Martensen, C. Warner, K. Zubov, R. Supekar, D. Skinner,
  A. Ramadhan, A. Edelman. *Universal Differential Equations for Scientific Machine
  Learning.* 2020. [arXiv:2001.04385](https://arxiv.org/abs/2001.04385).
  Keep the known physics and let a neural network learn only what is missing. This is
  the design of `fit_friction`.
- J. Hwangbo, J. Lee, A. Dosovitskiy, D. Bellicoso, V. Tsounis, V. Koltun, M. Hutter.
  *Learning Agile and Dynamic Motor Skills for Legged Robots.* Science Robotics 4(26), 2019.
  [arXiv:1901.08652](https://arxiv.org/abs/1901.08652).
  A learned actuator model closes much of the gap between simulation and hardware.
- J. Tan, T. Zhang, E. Coumans, A. Iscen, Y. Bai, D. Hafner, S. Bohez, V. Vanhoucke.
  *Sim-to-Real: Learning Agile Locomotion for Quadruped Robots.* Robotics: Science and
  Systems, 2018. [arXiv:1804.10332](https://arxiv.org/abs/1804.10332).
  An identified actuator model with latency matters for transfer. Motivates fitting `delay`.

## Robot identification

- C. G. Atkeson, C. H. An, J. M. Hollerbach. *Estimation of Inertial Parameters of
  Manipulator Loads and Links.* International Journal of Robotics Research 5(3), 1986.
  [doi:10.1177/027836498600500306](https://doi.org/10.1177/027836498600500306).
  Only some combinations of inertial parameters can be identified from motion.
- M. Gautier, W. Khalil. *Direct Calculation of Minimum Set of Inertial Parameters of
  Serial Robots.* IEEE Transactions on Robotics and Automation 6(3), 1990.
  [doi:10.1109/70.56655](https://doi.org/10.1109/70.56655).
  Fit what the data determines and fix the rest. This is why `fit_arm` takes link
  masses as known and reports `Inf` for a value the log does not determine.
- J. Swevers, C. Ganseman, D. B. Tükel, J. De Schutter, H. Van Brussel. *Optimal Robot
  Excitation and Identification.* IEEE Transactions on Robotics and Automation 13(5), 1997.
  [doi:10.1109/70.631234](https://doi.org/10.1109/70.631234).
  The motion used for identification should be designed. Used for `design_signal`.
- P. M. Wensing, S. Kim, J.-J. E. Slotine. *Linear Matrix Inequalities for Physically
  Consistent Inertial Parameter Identification.* IEEE Robotics and Automation Letters 3(1),
  2018. [arXiv:1701.04395](https://arxiv.org/abs/1701.04395).
  Identified inertias must stay physical. Here the rotor inertia is searched in log
  space so that it cannot become negative; full inertia tensors are not fitted.

## Numerical methods

- R. Featherstone. *Rigid Body Dynamics Algorithms.* Springer, 2008.
  The recursive Newton-Euler algorithm in `src/arm.jl`.
- R. Featherstone's book above also gives the composite rigid body algorithm used for
  the mass matrix.
- W. K. Newey, K. D. West. *A Simple, Positive Semi-Definite, Heteroskedasticity and
  Autocorrelation Consistent Covariance Matrix.* Econometrica 55(3), 1987.
  [doi:10.2307/1913610](https://doi.org/10.2307/1913610).
  Error bars that stay valid when neighbouring residuals are correlated.
- K. Levenberg. *A Method for the Solution of Certain Non-Linear Problems in Least Squares.*
  Quarterly of Applied Mathematics 2(2), 1944.
  D. W. Marquardt. *An Algorithm for Least-Squares Estimation of Nonlinear Parameters.*
  Journal of the Society for Industrial and Applied Mathematics 11(2), 1963.
  The optimizer in `src/optimize.jl`.
- Ch. Tsitouras. *Runge-Kutta Pairs of Order 5(4) Satisfying Only the First Column
  Simplifying Assumption.* Computers and Mathematics with Applications 62(2), 2011.
  The adaptive solver in `src/tsit5.jl`.
- C. Rackauckas, Q. Nie. *DifferentialEquations.jl: A Performant and Feature-Rich Ecosystem
  for Solving Differential Equations in Julia.* Journal of Open Research Software 5(1), 2017.
  `src/tsit5.jl` takes the same steps as its Tsit5.
- J. Revels, M. Lubin, T. Papamarkou. *Forward-Mode Automatic Differentiation in Julia.*
  2016. [arXiv:1607.07892](https://arxiv.org/abs/1607.07892).

## Simulators, models and tools

- E. Todorov, T. Erez, Y. Tassa. *MuJoCo: A Physics Engine for Model-Based Control.*
  IEEE/RSJ International Conference on Intelligent Robots and Systems, 2012.
  Used as the independent reference in all validation. Its way of stepping, with
  velocity terms taken implicitly, is the model for `solver = :semi_implicit`.
- [`mujoco.sysid`](https://github.com/google-deepmind/mujoco/tree/main/python/mujoco/sysid),
  the system identification module of MuJoCo. Gauss-Newton with finite-difference
  Jacobians; the reason this package moved to a Gauss-Newton type optimizer, and the
  tool it is compared with in `benchmark/mujoco_sysid.py`.
- [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) by TheRobotStudio, Apache-2.0.
  The official SO-101 model, `Simulation/SO101`, commit `141aea7`.
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), Apache-2.0 for
  the model used. The Koch low-cost robot arm, `low_cost_robot_arm`, commit `526cc49`,
  after the design by Alexander Koch.
- [LeRobot](https://github.com/huggingface/lerobot) by Hugging Face, for the dataset
  layout read by `hardware/lerobot_to_csv.py`.
