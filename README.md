# Hardware-Safe Adaptive PI Auto-Tuning (ATSE)

MATLAB/Simulink implementation of the auto-tuning method from our published paper:

> T. Swami, **V. Nandanwar**, A. Wangikar, D. Kanade, A. Chopde, "Hardware-Safe Adaptive PI Auto-Tuning Using ATSE for Solenoid-Based Pressure Control Systems," *IJRASET*, vol. 14, no. V, pp. 5956–5963, May 2026. DOI: [10.22214/ijraset.2026.82848](https://doi.org/10.22214/ijraset.2026.82848)

A model-free, rule-based tuner finds PI gains for a solenoid-valve pressure loop. It never pushes the gains outside limits the hardware can safely take.

## My part
I did the plant modelling (lag, friction, transport delay) and the auto-tuning algorithm. The team project was sponsored by VIT Pune and guided by Dr. Abhay Chopde.

## Files
| File | What it is |
|---|---|
| `pid_testing.slx` | Simulink model: PI controller and the solenoid pressure plant. Logs `outPlant` and `setpoint`. |
| `PID_Autotuning.m` | The tuner. It runs the model in a loop, scores each run and updates Kp and Ki. |

## How the tuner works
Each iteration of `PID_Autotuning.m`:
1. **Simulate:** push the current `kp` and `ki` into the workspace and run `pid_testing` for 100 s.
2. **Measure:** steady-state error, percent overshoot, 2% settling time, and the cost `J = ∫ t·e(t)² dt`. Weighting by time penalises error that persists late in the response.
3. **Adapt the step size:** if the cost fell, grow the steps by 20%; if it rose, halve them and step back.
4. **Move the gains by rule:**
   - large steady-state error → raise both gains
   - overshoot above 5% → lower Kp, raise Ki
   - small steady-state error → mainly raise Ki
   - good response → fine-tune both
5. **Stay hardware-safe:** clamp gains to 0.1 ≤ Kp ≤ 500 and 0.1 ≤ Ki ≤ 50, and keep the best gains seen so far.
6. **Stop** when the cost rises 3 times in a row, when 5 iterations pass with no real improvement (after iteration 10), when both gains hit their limits, or at 50 iterations.

At the end it re-runs the model with the best gains, then plots the response and the tracking error.

## Run it
Open MATLAB in this folder, then run `PID_Autotuning`. You need Simulink.
