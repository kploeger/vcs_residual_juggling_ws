# Known bugs

Bugs noticed but deliberately not fixed yet. Each entry cites `file:line`,
describes the problem, proposes a fix, and says why it was deferred.

---

## A failed solve replays the learner's previous trajectory even when it goes somewhere else

`juggling_residual_learning/jugglers/throw_scheduler.py:1332` (jrl main 938c2ca9), `_trajectory_after_planning_failure`: when the solve for
a beat raises `PlanningFailure`, the arm executes this learner's previous trajectory open loop, for at most
`safety.max_consecutive_planning_fallbacks` (2) beats in a row. Since 8ef52c22 the other fallback (too little time for a solve, the `"reuse"` gate near line 1770)
first asks `_reuse_misses_the_beat` whether that trajectory goes to this beat's catch and release points. This one does not ask. Both
columns of the (4,4) columns share a learner, so the hand can go up to 34 cm beside the ball, on the real robot too. The gap is older than
8ef52c22 (code review 2026-12-26). It has not happened on the robot: none of the 163,421 throws in the 1,325 attempts recorded on Ball from October to 2026-12-23 has
a failed plan (`planning_failed`, `planning_attempts`; searched 2026-12-29).

**Fix:** call `_reuse_misses_the_beat` before `_reusable_trajectory_for`; if the points moved, return None, which ends the attempt as when there is
nothing to re-use. Done with a test on jrl branch `failed-plan-checks-distance` (958ebedf), not merged. It also ends a direct-sim walk at such a beat.

**Why deferred:** it changes what the robot does after a failed plan (attempt ends instead of one or two wrong beats). Kai decides.

---

## A fallback catch records the previous throw's replan prediction as its own

`juggling_residual_learning/jugglers/catch_pipeline.py:1653` (jrl main 9bf7b65; the same code at
provenance/robot-ch1-noise-propagation-2026-09-17, `catch_pipeline.py:1494`):
`_adapted_targets_from_prediction` writes `self._last_catch_predicted[target_hand]` on EVERY call,
the mid-cycle replans included (source="replan"). Only `_schedule_throw` pops it
(`throw_scheduler.py:1920`, `pred_record = ..._last_catch_predicted.pop(arm_name)`), and
`_fallback_to_nominal` does not clear it. So after a replanned catch, the NEXT same-arm throw that
falls back to nominal (`catch_fallback_reason = no_usable_prediction`) has the previous throw's last
replan prediction in its `catch_x_predicted`, `catch_dx_predicted` and `catch_t_predicted`. Its
`catch_delta_*` and `catch_applied_*` are its own, so the record is inconsistent. In the 17 Sep
error-propagation recordings, 10 such records match the previous throw's R2 exactly (found by
replaying the tracker stream, experiments/analysis/error_propagation/cancellation_history.py; code
review 2026-11-04). All have `catch_adapted False`, and none are in the canonical pair tables.

**Fix:** pop `_last_catch_predicted[target_hand]` at the top of `_resolve_catch_targets` (or in
`_fallback_to_nominal`), or have the replan path skip the stash.

**Why deferred:** found in an offline analysis that must not touch robot code. It is a recording-only
defect: the plan itself is right, since it uses the nominal target. Analyses already filter on
`catch_adapted` (cancellation_history marks these `not_adapted`; cancellation_ablation masks their
prediction features).

## The multi-start placement program's reported objective reads low

`juggling_residual_learning/jugglers/horizon_placement.py:390` (jrl side-search f017601; main d870050,
the same line in `Problem.solve`): the program's cost includes `S.penalty * ca.sum1(sl)` with
`penalty = 1e4` and `sl >= 0`, and `Problem.solve` returns `float(get(cost))` as the objective. IPOPT
relaxes bounds by `bound_relax_factor` (1e-8), so each slack ends near -1e-8 and the objective comes
out about 1e-4 low per slack: 8e-4 below the cost of the same plan on a 3-ball N 4 window (beat 97,
seed 0; /retain/random_walk/pp_review/debug_exact.py), up to ~1e-3 on larger windows. The shortfall
(`max(sl, 0)`) and the plans are right; only the number logged as `objective` is off, and it is
off by about the same amount for every start of one program, so start selection is not affected.
The sweeps (horizon_sweep.py) recompute the cost from the offsets and are not affected.

**Fix:** return the cost without the penalty term plus `penalty * short` (short already clips at 0),
or set IPOPT's `bound_relax_factor` to 0 for the slacks.

**Why deferred:** found while checking the exact side search against it; nothing reads the logged
objective for a decision, and `search: exact` replaces the program for the walks.

## The even-ball qualify outward seed reaches the online walk's bank keys

**Where:** `juggling_residual_learning/juggling_residual_learning/jugglers/siteswap_juggler.py:1676`
(jrl main 59be140)

```python
if throw_type.startswith(("sstrans_", "sscyclic_")):
    return None            # the siteswap pattern itself: no bias
```

`_qualify_initial_offset` gives an even-ball siteswap's QUALIFY learners
an outward +-`pattern.qualify_outward_vy` (0.1 m/s), so that a learning
fountain does not collapse into one column. Its docstring scopes it to the
inherited qualify keys (`throw_<i>_<arm>`, `catch_and_throw_<arm>`). The
exclusion list predates the similarity bank (Oct), so `ssbank_*` /
`ssbeat_*` keys get the seed too. Every throw of a 4- or 6-ball online walk
then flew 0.1 m/s outward: the opening catches were 6.7 cm (4 balls) and
11.2 cm (6 balls) off, and the strict catch range stopped all 8 planner-only
seeds before throw 5 / 7 (`/retain/random_walk/online_hpbi{4,6}b7_s*`,
2026-10-30). `sschain_b*` keys are not excluded either.

**Proposed fix:** bias only the qualify key shapes (or add `ssbank_`,
`ssbeat_` and possibly `sschain_` to the exclusion), with a test on an
online-walk bank key.

**Why deferred:** it changes every even-ball LEARNING run that goes through
the bank or a chain (1be2fe6 seeded the robot's 534 on purpose), which is
Kai's call. The planner-only random walks set `qualify_outward_vy: 0.0`
(`experiments/random_walk/configs/online_walk.yaml`), the documented
setting for zero-residual runs.

---

## `release_fit_min_fit_points` is silently clamped to 6

**Where:** `juggling_residual_learning/juggling_residual_learning/label_generator.py:275`

```python
min_pts = max(int(self.release_fit_min_fit_points), 6)
```

`_keep_ballistic_inliers` floors the configured minimum at 6, so a config
asking for 4 silently gets 6. Nothing warns, so a tuned-looking config is
not the config in force. This is the same family as the `--learner-type`
override and the render-preset override: an explicit setting discarded
without a word.

It currently breaks one test.
`tests/test_early_flight_fallback.py::test_velocity_offset_learner_uses_fallback_when_descent_data_is_missing`
configures `release_fit_min_fit_points=4` and supplies 7 samples; the trim
loop drops 2 outliers, leaving 5, and `5 < 6` rejects the window, so
`evaluation_method` comes back `None` instead of `"release_fit"`. This is a
REGRESSION, not a stale test: the test dates from 911fcdf (2026-05-08) and
the floor arrived in 527c004 (2026-08-12), a large mixed commit.

**But the floor may well be right.** Reproducing the trim loop on that
measurement set:

    min_pts=4: 5 survivors, rmse=0.00350, recovered g=-7.834 -> accepted
    min_pts=6: 5 survivors, rmse=0.00615, recovered g=-7.846 -> rejected

At 5 points the fit recovers gravity as -7.83 against a true -9.81 — 20%
off, passing only because the gate tolerates 25%. Fitting 3 coefficients
through 5 points after trimming 2 is thin, and rejecting it is defensible.

**Proposed fix**, once someone decides which behaviour is wanted:

* If 6 is a genuine floor: validate `release_fit_min_fit_points` at
  construction and raise (or warn once) when a smaller value is configured,
  instead of clamping in silence — then update the test to supply enough
  samples for the early-flight fallback it is actually about.
* If the config should win: drop the `max(..., 6)` and rely on the RMSE and
  gravity gates, possibly tightening the gravity tolerance from 25%, which
  is loose enough to admit the -7.83 fit above.

**Why deferred:** this is the label-generation path that every learner's
evaluation depends on, and the choice is a research judgement about how much
early-flight data the fallback must tolerate — not a call to make while
working on something else. Flagged to Kai 2026-08-24.

## Intermittent heap corruption / core dump in long chain runs

**Status:** open. Observed 2026-08-25, five occurrences in one night.

`learn_40__siteswap.py` on segment chains intermittently dies with
`corrupted size vs. prev_size` followed by `timeout: the monitored command
dumped core`. Affected logs that night: `chain45lowdrop`, `chain345ol30`,
`chain345recheck`, `chain345gate`, `chain345ros_reset`.

**Not resource pressure.** It happens with ~31 GB of 62 GB used and load
well under the 24 cores; it also happened on an otherwise idle machine, not
just during the 3-4 way parallel sweeps.

Two flavours, and the difference matters when reading results:

- **at teardown**, after the run's own success summary has printed. The
  result is complete and valid (e.g. `chain345gate` reported 6/30 and then
  dumped core). Easy to mistake for a failed experiment.
- **mid-run**, losing the remaining attempts (`chain345ol30` died after 5 of
  30). The harness reports whatever attempts completed, so a truncated run
  can be silently under-powered -- check the attempt count against what was
  requested before quoting a rate.

`corrupted size vs. prev_size` is glibc detecting heap metadata damage, so
the corruption happens earlier than the abort and the stack at death is not
the culprit. Suspects worth eliminating: the MuJoCo python bindings under
repeated model/data construction across attempts, and the solver subprocess
backend's teardown path (`solver_worker.py`).

**Partial mitigation landed** (`learn_40__siteswap.py`, via
`runners/learner_args.truncation_report`): the runner now compares completed
attempts against `attempts x runs` and exits 2 with a message naming both
counts, so a truncated run can no longer be quoted as a complete one. A
deliberate interrupt reports the shortfall but stays exit 0. The cascade
runners (`learn_30/31/32`) print the same style of success rate and should
adopt it too.

**The crash itself is unfixed** -- the guard only stops it corrupting
results silently.

---

## `robot_control` uses the full crba mass matrix without symmetrising

`robot_control/robot_control/control.py:225` does

```python
M = pin.crba(self.model, self.data, q)
... nan_to_zero(M @ ddq_des) ...
```

and consumes the **full** matrix. Historically `crba` fills only the UPPER
triangle of `data.M` and leaves the lower triangle undefined, which is why
`juggling_residual_learning/model_consistency.py:188` symmetrises
explicitly with the comment "crba fills upper only".

**Currently harmless, and measured to be so.** On the pinocchio this
workspace pins (3.4.0), the Python binding returns a fully symmetric
matrix: `max |M - M^T| = 0.0` across 50 random configurations of the sample
manipulator and 20 of the sample humanoid, and the lower triangle is
populated. So `M @ ddq_des` is correct today and adding a symmetrisation
would be a pure no-op cost inside a 1 kHz control loop.

**Why it is still worth recording:** the correctness of that line is a
property of the pinocchio version, not of the code. On any pinocchio where
`crba` fills upper-only, `M @ ddq_des` silently uses undefined values below
the diagonal — wrong torques, no crash, no warning. The neighbouring
`jax_juggling_ros_ws` session measured exactly that asymmetry from the
**C++** side of `robot_controllers`
(`detail/robot_model-inl.hpp:61`, `massMatrix()` returning `crba(...)` raw):
`max |M - M^T| = 6.71` on pinocchio's sample manipulator at q = 0. Same
library, same call, opposite result — so the two language bindings and/or
the two containers' pinocchio versions do not agree, and one of them fills
upper-only.

**Proposed fix (deferred):** either symmetrise at the call site

```python
M = np.triu(M) + np.triu(M, 1).T
```

or, better and free, assert the symmetry ONCE at controller construction
rather than per control step, so a pinocchio upgrade that reintroduces
upper-only fails loudly at startup instead of quietly producing wrong
torques for a whole campaign.

**Why deferred:** no defect exists at the pinned version, the hot path
should not pay for a no-op, and the real question — which pinocchio fills
upper-only — is still open with the neighbouring workspace.

**Note — CORRECTED 2026-09-07.** `robot_controllers` (C++, generic
package) has the same pattern at `detail/robot_model-inl.hpp:61` and
`:153`, and the claim that previously stood here — that residual_ws has no
caller, only the package's own test — **was wrong**. It has five **on
`master`** (`robot_controllers @ 0dbbb30`):

- `detail/low_level_controllers-inl.hpp:232` —
  `PIDMassGravityController::computeDiagnosticFields` computes
  `modelTorqueScale * massMatrix(q) * reference.acc`. This has always been a
  caller; it was missed because the grep that produced the original note
  searched for the class name rather than the method.
- `detail/observers-inl.hpp:96, 128, 176, 212` — four `massMatrixInverse`
  calls in the momentum-based observers.

The count is branch-specific, so read it with the branch attached. On
`tll-planner` there is a **sixth**: `ADRCController` at
`low_level_controllers-inl.hpp:514` takes the same `massMatrix` path. That
branch's line numbers for the observer calls are 112, 147, 219 and 276 —
the same four call sites, shifted by comment blocks inserted above them.
Anyone carrying "five" from here onto that branch would be one short.
Neither count changes the repair: the fix lives at the model level in
`RobotModel` / `FocusedRobotModel`, not at any call site, so it covers
however many callers a branch happens to have.

Measured from the C++ side over 50 random configurations:
`max |M − Mᵀ| = 6.71`, `max |Minv − Minvᵀ| = 33.68`,
`max |M·Minv − I| = 250.93`. So on that binding the matrices really are
upper-triangle-only and any of those five call sites would produce wrong
torques with no crash and no warning.

**Nothing in this workspace is actually affected, and that was checked
rather than assumed:** `PID_MassGravity` appears in exactly one place, a
comment in `wam_controllers/config/wam4_controllers.yaml:194` listing the
available controller types, and is selected by no config; every
`observer_type` in the shipped configs is `"Identity"`, which takes none of
the `massMatrixInverse` paths. A scan of the recorded runs under `/retain`
found no run that selected it.

**Confirmed on a LIVE stack, 2026-09-08** (previously this rested on
reading config files, which report what the config *says* rather than what
the controller *received*). TLL_planner's preflight, run against the
running controller on `ball`, reports `controller_type: PID_FeedForwardID`
and `observer_type: Identity` — so neither the `massMatrix` call site in
`PIDMassGravityController` nor the four `massMatrixInverse` call sites in
the momentum observers are on the executed path. That is the stronger form
of the same negative result.

**So the risk is forward-looking, and it is the reason this note matters:**
selecting `PID_MassGravity` — a documented, one-line config change —
silently produces wrong torques. Fixed on `robot_controllers @
tll-planner`, commit `1216a16`, with a symmetry test that fails before the
fix (found by the `TLL_planner` session, which also found that the
package's C++ tests had never linked at all, so "the tests pass" there was
never a true statement).

---

## Killed runs leak zombie processes in the `rwam` container

Observed 2026-08-25: **177 defunct `python3` processes** in `rwam`, all with
PPID 1, accumulated over a day of starting and killing experiment runs.

They cost no CPU and no memory -- a zombie is just an exit status waiting to
be reaped -- so they are not a performance problem. They consume PID slots,
and the count only grows.

**Cause.** The solver backend spawns subprocess workers
(`solver_backend`/`solver_worker.py`, "solves routed: {'subprocess': N}").
When a run is killed rather than exiting cleanly, those children are orphaned
and reparented to PID 1. The container's PID 1 is not an init that reaps, so
they stay defunct forever.

**Why it matters, mildly:** a long-lived container plus many killed runs will
eventually exhaust the PID namespace. At 177 after one heavy day it is not
close, but nothing clears them short of a container restart, and `rwam` is
deliberately long-lived (up 24h+).

**Fixes, none applied:**
* run the container with `--init` (or `--pid=host`), so PID 1 reaps orphans;
* or have the solver pool install a SIGTERM handler that terminates its
  workers before exiting, so they are never orphaned in the first place.

**Why deferred:** the first is a container-lifecycle change and Kai owns
that; the second is a real fix but touches the solver backend, which is on
the hot path for every run, and the symptom is currently benign. Worth doing
the SIGTERM handler when the solver backend is next touched for another
reason.

## Dead optional hook: `_update_desired_ball_mocaps`

`juggling_residual_learning/jugglers/launchers.py:696-700` calls
`self._update_desired_ball_mocaps(t_launch_time)` behind a
`hasattr(self, ...)` guard. Nothing in the workspace defines that method, so
the guard is always False and the block never runs — the launcher never
updates desired-ball mocaps at release, and no caller can tell.

Found by `tests/test_no_calls_to_removed_methods.py` (2026-08-28), which
scans for `self._foo()` with no definition anywhere. The test exempts
hasattr-guarded calls, since that is the legitimate optional-hook pattern —
so this one is exempt and will stay invisible to it.

**Proposed fix:** either implement the hook, or delete the guarded block and
the log message that goes with it. Deciding needs to know whether desired-ball
mocap visualisation at launcher release was ever wanted; that is a
visualisation concern, not a correctness one.

**Why deferred:** harmless (it is a no-op, not a wrong result), unrelated to
the ROS execution work in flight, and removing it would touch the launcher
path during an active investigation of launcher-fed catches.

## `_ballistic_inlier_trim` min-point floor defeats the trim it exists to perform

`juggling_residual_learning/juggling_residual_learning/label_generator.py:277`

```python
min_pts = max(int(self.release_fit_min_fit_points), 6)
```

The hard floor of 6 is applied to the number of samples SURVIVING the outlier
trim, but the routine's whole purpose is to discard corrupted early samples and
fit what remains. With a short early-flight window the floor makes that
impossible: drop two bad points from seven and five survive, which is below the
floor, so the routine returns `(None, None)` and reports "no usable
measurement" for data it successfully cleaned.

**Symptom.** `tests/test_early_flight_fallback.py::test_velocity_offset_learner_uses_fallback_when_descent_data_is_missing`
fails with `assert None == 'release_fit'` and logs

    no ballistic-consistent measurement subset in the flight window
    (tracker association likely mixed balls); 5 of 7 samples survived

The test constructs exactly the case the fallback is for — seven ascending
samples with the first two perturbed — and asserts
`ls_fit_trimmed_start_points >= 1`, i.e. that trimming happened and the fit
still succeeded. The floor makes those two assertions mutually unsatisfiable
for any window shorter than 8 samples.

Note the warning text blames "tracker association likely mixed balls", which
sends a reader after a perception problem when the cause is a configuration
constant. On real data this would silently discard good throws and attribute it
to the tracker.

**Introduced by** `527c004` (model consistency check / planner telemetry /
solver subprocess backend), which added the surrounding gravity-plausibility
check. The floor arrived with it.

**Proposed fix.** Apply the floor to the number of samples ENTERING the trim,
not to those surviving it, and let the caller decide whether a 5-point ascending
fit is acceptable — a gravity-constrained quadratic needs 3 points, and the
routine already validates the recovered gravity against `g_ref` within 25%, so
the fit cannot silently pass on garbage. Failing that, make the floor
`min(release_fit_min_fit_points, len(ts) - 2)` so a short window can still trim.
Either way the warning should distinguish "too few samples to begin with" from
"trim removed too many", since only the second implicates the tracker.

**Why deferred.** Not my area and not on the ISRR rerun's path — this is the
real-robot / ROS label-generation path, and the sim runs the rerun uses do not
hit it. Confirmed pre-existing: it fails identically at `f2ca6bb`, the commit
before the `isrr-rerun-fixed-model` branch starts, so no rerun number depends
on it. Whoever owns `527c004` should decide whether the floor or the test
encodes the intended contract. (Kai, 2026-08-26)

## `solver_backend: "auto"` routes in-process under ROS, contradicting its own documentation

`juggling_residual_learning/juggling_residual_learning/jugglers/config.py:1028`
and `.../jugglers/planner_bank.py:207,234`

`cfg.solver_backend` defaults to `"auto"`, documented at config.py as
subprocess under ROS and in-process for direct MuJoCo, with a measured
rationale (IPOPT releases the GIL, rospy callback threads then deschedule it:
5.5 ms without rospy threads, 10.0 ms with).

Reported by the residual-ws session 2026-08-27: a ROS siteswap chain logged
`solves routed: {'inprocess': 163, 'subprocess': 0}` under `auto`. Forcing
`solver_backend: subprocess` took worst-case planning from **342 ms to 115 ms**
— which matters because the ROS control loop is a hard 1 kHz deadline and a
blown trajectory-start deadline aborts the attempt.

**What I verified in this checkout** (I did not reproduce their run; my sweeps
are direct MuJoCo, where `auto` correctly chooses in-process):

* Two docstrings disagree. config.py:1024-1028 says auto means subprocess under
  ROS. The `solver_backend` property at planner_bank.py:207 says *"Defaults to
  in-process (today's behaviour)"* and unconditionally constructs an
  `InProcessSolverBackend` when none is set.
* The property is **lazy**, and `activate_solver_backend()` — the only thing
  that can select subprocess — has exactly one caller (planner_bank.py:625).
  Any solve issued before that call materialises the in-process backend and
  caches it on `_solver_backend`.
* `activate_solver_backend()` also contains a fallback that returns in-process
  when any NLP is "built outside the recorded build plan", which its own
  docstring says happens for a siteswap with holds building `cyclic_from_rest`
  / `cyclic_stop` by calling the planner directly. It logs a warning, not an
  error, and then proceeds — so a run that quietly lost its subprocess backend
  looks normal.

**Proposed fix.** Make the routing decision observable and unambiguous:
report the resolved backend once at startup in the same place the run reports
its config, rather than leaving it to a mid-log warning; and reconcile the two
docstrings so the property does not claim in-process is "today's behaviour"
while the config claims otherwise. If the lazy-property-before-activation
ordering is real, activation should happen before any planner call rather than
relying on nothing having solved yet.

**Why deferred.** Not on this workspace's path — the ISRR rerun is direct
MuJoCo throughout, where `auto` resolves correctly and the subprocess backend
would pay IPC for nothing. Belongs with whoever owns the ROS planning path.
Diagnostic for anyone hitting it: the run log's `solves routed:` line states
what actually happened; do not infer it from the config. (Kai, 2026-08-27)

---

## The seed lookup's `symmetric` branch is dead code

**Where:** `juggling_residual_learning/juggling_residual_learning/domain_randomization.py:253`
(`run_seed_from_cfg`), and the copy inlined as `_run_seed_from_cfg` in
`jugglers/throw_scheduler.py` on `main` (commit `5df8b66`).

```python
for arm in ("right", "left", "symmetric"):
    lc = getattr(blk, arm, None)
    seed = getattr(lc, "seed", None)
```

`symmetric` is not a data field on `ArmedLearnerCfg` — it is a **classmethod**
constructor. `getattr(blk, "symmetric")` therefore returns a bound method, and
`getattr(<method>, "seed", None)` is `None`, so that iteration can never
contribute a seed. Verified by loading `bo_vanilla_squared.yaml` (which writes
`symmetric:` in YAML) through `ArmedLearnerCfg.from_dict`: the resulting object
exposes `right` and `left` as `BoCfg`, and `symmetric` as
`<bound method ArmedLearnerCfg.symmetric>`.

**Impact: none today, and the reason is worth stating** — `from_dict` expands a
`symmetric:` block into populated `right` and `left` fields, and those are tried
first, so the seed is always found before the dead branch is reached. The bug is
that the branch *reads* as the fallback for symmetric configs while doing
nothing, so anyone reasoning about "what happens if only symmetric is set"
concludes it is handled.

**Fix:** drop `"symmetric"` from the tuple, or, if a genuine symmetric-only cfg
shape can exist, look it up by the field it actually lands in. Do not
"fix" it by making `symmetric` a field — that would collide with the
constructor of the same name.

**Watch the truthiness when fixing** (raised by the session on
`ball-growth-siteswap-chains`): a bound method is **truthy**. The current code
is safe only because it tests `seed is not None` after `getattr(lc, "seed",
None)`, which a bound method fails. Rewriting the loop in the natural-looking
form `if lc:` — or any guard that tests the cfg object rather than the seed —
turns `symmetric` from an inert branch into an actively harmful one: it would
match, look like a found arm, and mask the real fallback. So this is not a
"delete one string" fix to do absent-mindedly while touching the function for
another reason.

**Deferred because** it changes no behaviour, and the two copies of this
function should be collapsed into one first (see the guard in
`tests/test_no_global_numpy_rng.py::test_run_seed_lookup_has_a_single_definition`,
which fails the build when the `isrr-rerun-fixed-model` branch merges). Fixing
it in one copy and not the other is precisely the drift that guard exists to
prevent. (Claude, 2026-09-02)


---

## MuJoCo and ROS launchers anchor a delayed callback to different clocks

`juggling_residual_learning/environment/mj_env.py:_drop_ball` schedules the
optional delayed callback at

    self._env.current_time + callback_delay

while its ROS twin, `environment/ros_env.py:~3084`, schedules the same
callback at

    absolute_time + callback_delay

`absolute_time` is the PLANNED launch instant. `current_time` is the sim
time at which the launch actually fired, and those are not equal:
`_process_scheduled_events` (mj_env.py:450) runs AFTER `mj_step` and fires
every event with `current_time >= trigger_time`, so the firing sample is the
first one at or past the plan and overshoots by up to one control period.
The error is one-sided — always late, never early — and the callback is then
itself scheduled, so it quantises again.

So the two backends compute the same quantity from different origins, and
the gap SCALES WITH THE CONTROL PERIOD: ~1 ms at 1 kHz, 4 ms at 250 Hz.
At any single rate it reads as noise, which is why it has not surfaced.

**Proposed fix:** pass the planned `absolute_time` through `_fire()` into
`_drop_ball` and anchor the MuJoCo callback to it, matching ROS. ROS has the
better convention: anchoring to the plan makes the callback independent of
scheduler jitter.

**Why deferred:** not yet measured, only read from the code — the magnitude
above is derived from the dispatch condition, not observed. It is bounded by
one control period (<=1 ms at the 1 kHz this repo runs), it changes recorded
numbers, and the launcher path is under active investigation for the
cross-init and 744 work. Worth doing with a test that varies the control
period, since a rate sweep is what distinguishes a sampling term from
everything else; at a single rate all readings look like noise.

Found 2026-09-04 by checking the two launcher twins for corrections applied
to one and not the other, after `wam_sysid` hit that class three times. The
cancellation fix itself (`PendingLaunches`, f9115ee) IS symmetric across the
twins -- both issue a token, both check it before firing, both guard the
delayed callback. This anchor difference is the one asymmetry found.

## optitrack_ball_tracker: three gtest failures predating the velocity merge (2026-09-10)

`test_multi_ball_tracker_unit`: `MultiBallTrackerTest.BallPositionTracking`,
`MultiBallTrackerTest.ApplicationIDDynamicsModelUpdate`.
`test_kalman_filter_unit`: `KalmanFilterTest.ConstantPositionPrediction`.

`test/unit/test_multi_ball_tracker_unit.cpp:48` expects z = 0.0999 and gets
-0.9752, a 1.075 m discrepancy. That is 0.5*g*t^2 for t ~= 0.47 s, i.e. the
filter integrated GRAVITY where the test expected none — so these look like
tests written against CONSTANT_VELOCITY dynamics now running under a
constant-acceleration default, not a tracking regression.

**Why deferred:** established as pre-existing, not caused by the merge of
`velocity-direction-association` into `update-timestamp-retrodiction`
(49f4510). Verified by checking out the pre-merge parent 6924437, rebuilding,
and running the same binaries: the identical three tests fail there, and the
per-binary failure counts match exactly. Recorded rather than fixed so the
merge is not credited with breaking them, and so the next person does not
re-derive this.

**Proposed fix:** decide whether each test intends CONSTANT_VELOCITY (set the
dynamics model explicitly in the fixture) or CONSTANT_ACCELERATION (update the
expected values to include gravity). Do not simply widen the tolerance — the
0.5 tolerance is already wide and the error is 1.08.

## trajectory_planning: `test_kinematics.py::TestKinematics::test_ikin` fails on a 1e-6 tolerance (2026-09-11)

**Where:** `python_packages/trajectory_planning/tests/test_kinematics.py` (`test_ikin`),
against `trajectory_planning/kinematics.py::ikin`.

**Symptom.** `np.allclose(x_, x)` with the default `atol=1e-8` compares the
IK result to the requested tool position and fails by ~1e-6 m:
`Expected [0, -1.14e-07, 1.946], got [9.3e-07, -1.7e-09, 1.94599995]`.
Seen in the full suite on 2026-09-11 (1 failed, 154 passed); the kinematics
module and the test are unchanged since `3f9239d`, and the last edit to
`ikin` is `5d748fa` ("joint limit fading"), so it predates the AOT work that
was running the suite. The rest of the package is green.

**Proposed fix.** Decide whether 1e-6 m is the intended IK accuracy (then
the assertion needs `atol=1e-5`) or whether the joint-limit fading in
`5d748fa` loosened convergence (then `ikin`'s stopping criterion is the
bug). The planner's own IK step (`ikin_step_size`) runs through the same
function and its tracking is fine at the mm level, so this is a test
tolerance question first.

**Why deferred.** Not in the path of the current chain work; `ikin` is shared
generic code (`trajectory_planning`), so the decision belongs with whoever
touched the limit fading.

---

## The QUALIFY outward bias is probably discarded on the learner's first ask

**Where:** `juggling_residual_learning/juggling_residual_learning/jugglers/siteswap_juggler.py:1071`
(`SiteswapJuggler._qualify_initial_offset`), consumed at
`jugglers/evaluation.py:184-186`, defeated at
`learners/newton_raphson.py:446-508`.

`_qualify_initial_offset` seeds the qualify learners of an EVEN-ball siteswap
outward (`+-0.1 m/s` in y) so the two-arm fountain does not collapse into a
column. It delivers that seed as a constructor `initial_offset`, which lands
in `last_velocity_offset`.

Newton's `_propose_candidate` then does this on the learner's FIRST ask:

```python
should_query_previous = (self.use_previous_initial
                         and self.previous_learner is not None
                         and (self.ask_counter == 0 or ...))
...
self.last_velocity_offset = prev_offset.copy()
```

`LearnerCfg.use_previous_initial` defaults to **True** (`learners/_cfg_base.py:180`)
and `previous_learner` is whatever `_find_previous_arm_learner` registered last
on that arm. So for every qualify learner that is not the first one built for
its arm -- `catch_and_throw_<arm>`, `throw_1_<arm>`, ... -- the outward bias is
overwritten by an unrelated key's offset before `compute_next_offset` runs.
The FIRST learner of each arm (`throw_0_<arm>`) has no predecessor and keeps
its bias, which is why the effect is partial and easy to miss.

This is the same mechanism recorded in `learners/base.py:219-246`, where it
made every `pattern.learner_init` strategy numerically identical (5640
commanded offsets, zero differing between `hybrid` and `zero`) until
`warm_start_with` started setting `use_previous_initial = False`. Pickling
drops `previous_learner`, so a saved run cannot show it -- it has to be caught
live.

**Proposed fix:** route the qualify seed through the same claim the per-key
reload uses -- `SiteswapJuggler._claim_reloaded_offset` on `lab/freeze-reload`
calls `learner.warm_start_with(offset)` and clears `use_previous_initial` --
or set `use_previous_initial=False` on any learner constructed with an
explicit `initial_offset`.

**Why deferred:** it changes the commanded offsets of every even-ball siteswap
run that has a qualify prologue, i.e. it moves recorded numbers, and we are in
the pre-real-robot phase where defaults stay put. `lab/freeze-reload` fixed it
only for keys named by `pattern.initial_offsets_file`, which is opt-in and
therefore a no-op by default. Confirm with a LIVE run before changing it.

*(Noticed 2026-09-15 while building the per-key freeze/reload; the reload hit
the identical bug and the fix is in `siteswap_juggler._claim_reloaded_offset`.)*

---

## The release-velocity fit runs on into the catching hand's contact

**Where:** `juggling_residual_learning/juggling_residual_learning/analyze_ball_trajectory.py:344`
(`fit_early_flight_velocity`, jrl main 6ebc429)

```python
if apex_idx + 1 >= min_fit_points:
    end_idx = apex_idx
```

A throw's cost is the norm of the release-velocity error, estimated from a
parabola fit to the flight from release to the observed apex (window kind
`ascending`). Nothing ends the window early when the ball is touched before
its apex. For a tossed 2 (flight 0.22 s, apex ~110 ms after release) the hand
that catches it can get there first. In the a_min sweep of the margin-free
carry cone (2026-11-02, `experiments/random_walk/README.md`, section
"2026-11-01: margin-free cone + a_min") that happens in 44 of 53 outgoing 2s at
a_min 5, 14 at a_min 3 and 0 under the old margin. The outgoing-2 cost median
goes 0.0032 -> 0.0039 -> 0.0076. s8 throw 45 costs 0.0018 / 0.0111 / 0.0220
with nearly the same planned carry
(`/retain/random_walk/amin_overlays/o2_contact.py`). The ground-truth error,
ball velocity at release from the 8 kHz rows minus the target, stays at a
median of 0.0032 / 0.0034 / 0.0033. So the cost reports a release error that
isn't there, and a learner would correct it.

**Proposed fix:** end the window at the first non-ballistic sample when it
comes before the apex. Either the residual of the running fit or the
acceleration test the analysis scripts use (|a - g| > 20 m/s^2 on the 8 kHz
ball rows; the tracker's rate needs its own threshold) would do. Add a test
with a synthetic flight that a cup touches before the apex.

**Why deferred:** it changes the recorded cost of every short throw and the
residuals every learner sees, which is Kai's call. It also isn't needed for
the a_min question: none of the sweep throws comes near cost 0.05. Whether
it bites on the robot is open: the tracker may lose the ball near the cup and
cut the window there. Not checked.

*(Noticed 2026-11-02 while analysing mix48am5.)*

## An early-resolved opening catch can trip strict catch adaptation on a deadline-reused throw

`juggling_residual_learning/jugglers/siteswap_juggler.py:4859` (branch feature/opening-catch-context
6b9ff6d1, `opening_catch_ask_context`): for a learner whose `context_features` include
`opening_catch_dxy`/`opening_catch_dt`, the catch that opens the throw is resolved BEFORE the
learner ask, so `_resolve_catch_targets` (and its `_note_strict_violation`) runs before planning.
If planning then misses its deadline and an older trajectory is reused, that resolution is never
planned (the record-fill drop at `throw_scheduler.py:1941` removes the stashes), but under
`catch_adaptation.strict` a fallback-to-nominal on it has already counted as a violation and can
stop the attempt. The stored memory row also carries an `opening_catch_*` context from a catch the
executed trajectory never had. Only opted-in learners with strict on are affected; no recorded run
uses that combination (code review 2026-11-28).

**Fix:** defer `_note_strict_violation` for an early resolve until `_plan_throw` consumes the cache
(store the violation with `_preresolved_catch`), and zero the ask features on the reuse path, or
mark the memory row.

**Why deferred:** the feature is still in sim evaluation (opening_catch A/B); strict mode is off in
every config that uses it.
