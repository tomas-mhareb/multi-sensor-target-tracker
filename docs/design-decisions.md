# Design Decisions

An append-only log of architectural decisions. Each entry records the context, the
options considered, the choice, and — most importantly — the reasoning, so that a
decision can be revisited when its assumptions change rather than treated as
permanent by default.

Entries are never deleted. A decision that is later reversed gets a new entry that
supersedes the old one, because the reversal and its cause are themselves useful
information.

---

## ADR-001 — The fusion engine is an orchestrator, not a pipeline stage

**Status:** Accepted · V0.1

**Context.** The initial concept placed fusion, data association, Kalman filtering,
and track management as four sequential stages, with fusion feeding association.

**Decision.** There is no separate fusion stage. `FusionEngine` owns the
timestamp-ordered measurement queue and the `TrackManager`, and drives one update
cycle per measurement:

1. predict all tracks forward to the measurement timestamp
2. gate and associate the measurement against the predicted tracks
3. update the matched track using that sensor's measurement model
4. track manager spawns, confirms, or deletes tracks

**Reasoning.** Fusion is not an operation performed on measurements before tracking;
it is the property that emerges when multiple sensors update shared track state
through their own measurement models. Modelling it as a pre-processing stage forces
sensors to be time-aligned and homogenized before use, which discards exactly the
per-sensor uncertainty structure that makes fusion worthwhile.

**Consequence.** Adding a sensor type means adding a measurement model, not a new
pipeline stage. Sensors at different rates require no special handling because the
cycle is driven by individual measurement timestamps.

---

## ADR-002 — Continuous integration from the first release, not the eighth

**Status:** Accepted · V0.1

**Context.** The original plan introduced automated testing and CI at V0.8. Primary
development happens on macOS; CON-002 requires Ubuntu.

**Decision.** CI runs from V0.1 and grows with the project: pytest and a linter at
V0.1, a C++ build and ctest at V0.3, sanitizers and static analysis at V0.8 --
delivered at V0.8.1, after SYS-012 took V0.8 ([ADR-021](#adr-021--sanitizers-clang-tidy-and-a-docker-image-each-proven-to-fire)).

**Reasoning.** Two costs compound if CI is deferred. Platform divergence between the
macOS development machine and the Ubuntu target accumulates silently across eight
releases and must then be unwound all at once. And retrofitting test infrastructure
onto existing code is far more expensive than growing it alongside.

**Consequence.** SYS-010 is a V0.1 requirement.

---

## ADR-003 — The camera is a bearing-only sensor

**Status:** Accepted · V0.1 (implemented V0.9)

**Context.** Fusing a camera with a radar requires both to produce measurements
relatable to a common state. A monocular camera cannot measure range.

**Options.**

| Option | Assessment |
|---|---|
| Assume or invent a range for camera detections | Rejected — fabricates information the sensor does not carry, and any accuracy improvement would be an artifact of the assumption |
| Assume known target size and infer range from apparent size | Rejected — requires a target-size prior the system has no way to establish, and fails outright for unknown targets |
| Treat the camera as a bearing-only sensor | **Accepted** |

**Decision.** The camera produces an azimuth measurement derived from the detected
pixel column and known intrinsics:

```
theta_cam = atan2(u - cx, fx)
```

**Reasoning.** This is what the sensor physically measures. It also makes the two
sensors genuinely complementary rather than redundant: radar supplies range with
coarse bearing, the camera supplies precise bearing with no range. The resulting
improvement is real, physically explicable, and visible as an anisotropic reduction
in the covariance ellipse — which means it can be measured and defended rather than
asserted.

**Consequence.** Camera measurements cannot be converted to Cartesian, which forces
ADR-004. The camera operates in two modes that are never mixed in reported results:
*synthetic* (ground truth projected through known intrinsics, used for all metrics
and CI) and *recorded video* (OpenCV detection on real footage, used for
demonstration; reported in image-plane coordinates unless the lens field of view is
known).

**Amended at V0.9: recorded video moves to V0.10, as detection only.** ADR-023 lets
only the radar start a track, and recorded footage has no radar, so the tracker would
discard every column a detector produced; a single camera also cannot fix range. The
recorded mode is therefore a detector scored in pixels against hand-labelled frames,
whose measured column error tests the 1.5 px that scenario I assumes. It never enters
the tracker's reported results, as this ADR already required.

---

## ADR-004 — Linear Kalman filter first, extended Kalman filter when required

**Status:** Accepted · V0.1 (KF at V0.3, EKF at V0.9; validation met at V0.9, see below)

**Context.** Radar measures range and bearing; the state is Cartesian. That
relationship is nonlinear.

**Options.**

| Option | Pros | Cons |
|---|---|---|
| Converted-measurement KF — convert polar to Cartesian outside the filter, rotate R accordingly | Simplest; the linear filter is learned with nothing hidden | Small bias at long range or high bearing noise; **cannot represent a bearing-only sensor** |
| Extended KF — retain polar measurements, linearize via Jacobian | Handles any nonlinear sensor including bearing-only | Jacobians are a known source of subtle error |
| Unscented KF | Best accuracy under strong nonlinearity | Unjustified complexity at current noise levels |

**Decision.** Converted-measurement linear KF at V0.3. Extended KF at V0.9, when the
camera is introduced.

**Reasoning.** With radar alone the converted-measurement filter is adequate, and it
allows the linear filter to be understood and verified in isolation. The bearing-only
camera then makes conversion impossible — an azimuth with no range cannot be expressed
in Cartesian coordinates — so the EKF is introduced because a requirement demands it,
not because it is more sophisticated.

**Consequence.** The EKF is validated against the linear KF on radar-only data before
the camera is enabled; agreement is required to within numerical tolerance.

**Amended at V0.9: how the validation was met.** Not by running the radar through an
EKF and comparing, because the radar was never moved to one: its converted
measurement is linear in the state, and the EKF is used only where conversion is
impossible, for the camera. The check was met in a stricter, exact form instead. The
update was split so that the linear update *is* the extended update with
`nu = z - H x`: the same code computes the gain, state and Joseph-form covariance for
both. With a linear model the two agree bit for bit, not to a tolerance
(`test_bearing_model.py` and `TheLinearUpdateIsTheSharedUpdateBitForBit` in C++), and
every Kalman golden vector regenerated byte-identical after the split. What remains
specific to the EKF -- the Jacobian and the innovation wrapping -- is tested against
finite differences and geometry, and pinned across languages by the camera golden
vectors.

---

## ADR-005 — Freeze the message schema; treat transports as adapters

**Status:** Accepted · V0.1 (file replay V0.1, UDP V0.9: see ADR-024)

**Context.** Python simulation must deliver measurements to the C++ engine. Candidate
transports were files, TCP, UDP, and ZeroMQ.

**Decision.** Define the measurement schema first. File replay (JSONL) is the
canonical interface and is what CI executes. A UDP transport carrying the identical
schema is added at V0.9.

**Reasoning.** Transport was the wrong first question; the message contract is what
components actually depend on. File replay is deterministic and repeatable, which is
what makes scenario results reproducible and makes a failing run re-executable
identically while debugging.

UDP rather than TCP for the live path, because real sensor feeds are lossy datagram
streams and TCP's retransmission is actively harmful here — a radar return redelivered
200 ms late is worse than one that never arrives, and the tracker already handles
missed detections. ZeroMQ was rejected as an added dependency that would obscure the
socket handling this project intends to demonstrate.

**Consequence.** The tracking core is transport-agnostic: measurements may originate
from a file, a socket, or physical hardware without changes to the engine. This is
also the mechanism by which the optional hardware extension attaches.

---

## ADR-006 — The C++ engine is the product; Python is the test equipment

**Status:** Accepted · V0.1

**Decision.** Python implements the world simulator, sensor noise generation,
computer vision, metrics, and visualization. C++ implements the measurement models,
filter, association, track management, fusion, logging, and configuration.

**Reasoning.** This mirrors how software-in-the-loop environments are actually built:
the software under test is one program and the simulation environment is separate
infrastructure. It keeps the C++ focused on the real-time path.

Note the deliberate split of each sensor across both languages. The simulator
*generates* a noisy bearing (Python, test infrastructure); the filter *models* how a
bearing relates to state (C++, product code). Different responsibilities, correctly
separated.

**Consequence.** The Kalman filter is prototyped in Python for comprehension, its
output frozen as golden vectors under `tests/data/golden/`, and the prototype then
deleted. The C++ implementation is verified against those vectors, which is the same
technique used to verify hand-written flight code against a model. Two parallel
implementations are explicitly not maintained.

---

## ADR-007 — Pin C++ dependencies rather than use system packages

**Status:** Accepted · V0.3

**Context.** The C++ engine needs Eigen for linear algebra and GoogleTest for unit
tests. The development machine has Eigen 5.0.1 from Homebrew; Ubuntu's `libeigen3-dev`
is 3.4.x.

**Options.**

| Option | Assessment |
|---|---|
| `find_package` against whatever each platform provides | Rejected — bakes the macOS/Linux divergence that CI exists to catch directly into the build. A failure on one platform need not reproduce on the other |
| Vendor the sources into the repository | Rejected — large, obscures history, and updating becomes a manual merge |
| `FetchContent` pinned to a specific tag | **Accepted** |

**Decision.** Fetch Eigen 3.4.0 and GoogleTest v1.18.0 by pinned git tag, shallow
cloned, marked `SYSTEM`.

**Reasoning.** The Mac, the CI runner, and the Docker image (V0.8.1) then compile
identical dependency sources, so a failure on one is reproducible on the others.
Eigen 3.4.0 rather than 5.x because it is what every apt package, reference, and
tutorial uses, which makes the project's build match what a reviewer expects.

The cost is a download on a cold build. CI caches it, keyed on the hash of the
declaration file, so the cache invalidates exactly when a version changes.

**Consequence.** `SYSTEM` is required, not optional. This project compiles its own
sources with `-Wold-style-cast`, `-Wconversion` and others that Eigen's internals
legitimately violate. Without `SYSTEM` the build fails inside a dependency we cannot
fix, and the only remedies would be weakening the warnings for our own code or
ignoring the output. Third-party headers are held to no warning standard precisely
because we cannot act on warnings they produce.

---

## ADR-008 — Verify the cross-language contract in both directions

**Status:** Accepted · V0.3

**Context.** ADR-006 established golden vectors: the Python implementation is frozen
to a committed file, and the C++ implementation is tested against it.

**Decision.** CI additionally regenerates the golden vectors and fails if they differ
from what is committed.

**Reasoning.** Testing C++ against the file alone leaves a hole. If the Python
implementation changes and the file is not regenerated, the C++ test still passes --
C++ still matches the old file -- while Python now disagrees with both. Every check
would be green with the two implementations silently divergent, which is the exact
mirrored-track failure the golden vectors exist to prevent.

Checking both halves gives `golden == Python` and `C++ == golden`, and therefore
`C++ == Python`.

**Consequence.** Changing either implementation requires regenerating the vectors and
confirming the other side still passes. That friction is the point: the two are a
contract, and a contract that can be changed unilaterally is not one.

**Amendment, same day.** The Python half was first implemented as a CI step that
regenerated the file and compared it byte for byte. It failed on the first run: numpy's
`hypot` differs by one unit in the last place between Apple's libm and glibc, so a range
of `561.30624241630869` on macOS is `561.30624241630858` on Linux. Bearings were
identical; only `hypot` differed.

IEEE-754 does not require bit-identical results from transcendental functions across
implementations, so a byte comparison of values written at full double precision tests
the C library rather than this project. The check is now a numerical comparison with a
tolerance of 1e-12, matching the tolerance the C++ side already used -- roughly ten
orders of magnitude above a ULP difference and ten below any convention error, which is
exactly the distinction the check needs to make. It also moved from a CI shell step into
`python/tests/test_golden_vectors.py`, so it runs locally rather than only on a runner.

The two tolerances must be kept equal. A tighter one on either side would reject
differences the other accepts.

---

## ADR-009 — The Python reference filter is kept, not deleted

**Status:** Accepted · V0.3 · partially supersedes ADR-006

**Context.** ADR-006 stated that the Kalman filter would be prototyped in Python,
its output frozen as golden vectors, and the prototype then deleted, so that two
parallel implementations were never maintained.

**Decision.** `python/mstt/tracking/` is kept permanently as the *reference*
implementation. The clause of ADR-006 requiring its deletion is withdrawn. Everything
else in ADR-006 stands: Python remains test equipment, C++ remains the product, and
no Python code runs on the real-time path.

**Reasoning.** Two things changed between writing ADR-006 and implementing it.

ADR-008 made silent divergence impossible. The hazard ADR-006 guarded against was two
implementations drifting apart unnoticed. ADR-008 verifies the contract in both
directions -- `golden == Python` and `C++ == golden` -- so a divergence fails a test
rather than passing quietly. The reason to delete the reference was removed by a
decision taken for an unrelated purpose.

And deleting it would make the golden vectors unmaintainable. A committed file of
numbers with no means of regenerating it is not a reference; it is a fossil. Any
deliberate change -- a different Q model, a third state dimension, an extra state
element at V0.9 -- would then require the vectors to be recomputed by whatever tool
could be assembled at the time, which is exactly how a verification artifact loses
its authority.

**Options considered.**

| Option | Assessment |
|---|---|
| Delete the prototype as originally decided | Rejected — makes the golden vectors unregenerable and discards the only independent check on the C++ |
| Keep it as a maintained second product | Rejected — this is the duplication ADR-006 correctly forbids |
| Keep it as a reference, verified by the golden vectors, with no production role | **Accepted** |

**Consequence.** The reference and the engine are a pair, and the golden vectors are
the contract between them. The Python filter is permitted to be slower, to allocate
freely, and to prefer clarity to efficiency, because nothing times it. It is not
permitted to disagree with the C++ beyond `1e-12`.

---

## ADR-010 — Continuous-time process noise, not the discrete piecewise-constant model

**Status:** Accepted · V0.3

**Context.** Q expresses how far a real target departs from the constant-velocity
model over one prediction interval. Both standard formulations model that departure
as a random acceleration, and they differ in how the acceleration behaves within a
step.

**Options.**

| Option | Per-axis Q | Assessment |
|---|---|---|
| Discrete, piecewise-constant acceleration | `q * [[dt⁴/4, dt³/2], [dt³/2, dt²]]` | Rejected — see below |
| Continuous white-noise acceleration | `q * [[dt³/3, dt²/2], [dt²/2, dt]]` | **Accepted** |
| Tune a fixed Q by hand per scenario | — | Rejected — unfalsifiable, and unverifiable by NIS |

**Decision.** The continuous white-noise-acceleration model, with intensity `q` in
m²/s³, applied independently per axis.

**Reasoning.** The continuous model is exactly additive under subdivision: predicting
one interval of `dt` gives the same covariance as predicting `n` intervals of `dt/n`.
The discrete model does not. Predicting a single 0.2 s step under the discrete model
yields exactly **1.6 times** the position variance of two 0.1 s steps — a figure
computed from the formula in
`test_kalman.py::test_the_discrete_model_would_not_be_invariant_and_differs_by_a_factor_of_1_6`
rather than quoted.

That property is decisive here because of ADR-001. The engine runs one update per
measurement timestamp, so the interval is not fixed: it stretches whenever a detection
is missed, and from V0.9 the camera and the radar will deliver measurements on
different cadences. Under the discrete model the same physical motion would produce a
different covariance depending on how the timeline happened to be divided, and two
sensors at different rates would disagree about how uncertain the same target is.
Neither is defensible, and neither would be visible on a plot.

The off-diagonal `dt²/2` term is part of the decision, not an artifact. An unmodelled
acceleration corrupts position and velocity together; a diagonal Q would assert they
go wrong independently and would cost the filter its ability to correct velocity from
position.

**Consequence.** `q` is a single scalar per scenario, with physical units, chosen so
that NIS averages its expected value rather than so the plot looks tidy. SYS-006 is
what makes that choice checkable. Invariance is asserted directly by two tests, for
halves and for 2, 3, 5 and 10 pieces.

---

## ADR-011 — Joseph-form covariance update

**Status:** Accepted · V0.3

**Context.** The posterior covariance can be written two ways:

```
short:   P = (I - K H) P
Joseph:  P = (I - K H) P (I - K H)' + K R K'
```

They are algebraically identical when K is exactly the optimal gain and the arithmetic
is exact.

**Decision.** The Joseph form, followed by an explicit symmetrization
`P = (P + P') / 2`.

**Reasoning.** Neither precondition holds in practice. In floating point the short
form loses symmetry step by step, and the loss accumulates: it can end in a negative
variance on the diagonal, which is not a covariance at all. Nothing raises an error
when that happens. The track continues, the Mahalanobis gating distance introduced at
V0.5 becomes meaningless, and the filter can diverge while still producing plausible
output — the failure mode this project is least able to detect by looking.

Both terms of the Joseph form are symmetric and positive-semidefinite by construction,
so rounding degrades the result gracefully rather than destroying its structure. It
also stays better behaved when K is *not* optimal, which matters once V0.5 begins
making association decisions that can be wrong.

The cost is two additional matrix products per update, on 4×4 matrices. SYS-007 allows
10 ms for ten targets; this is not where that budget goes.

**Consequence.** `test_kalman.py` asserts that P remains exactly symmetric and
positive definite across 2000 predict/update cycles, and separately that the Joseph
form agrees with the short form at the optimal gain — which proves the longer
expression was transcribed correctly, the reason to prefer it being numerical rather
than algebraic. The C++ implementation uses the identical form; the golden vectors
would not agree otherwise.

---

## ADR-012 — nlohmann/json for the measurement stream, parsed in insertion order

**Status:** Accepted · V0.3

**Context.** ADR-005 froze the measurement schema as JSON Lines, so the C++ engine
needs a JSON reader. It had none.

**Options.**

| Option | Pros | Cons |
|---|---|---|
| Hand-written parser for this one schema | No dependency; nothing unused is compiled | Rejected — the schema is frozen but not trivial (nested object, nested array of arrays, string escaping, number formats), and a parser is a classic source of quiet off-by-one and precision bugs. This project's purpose is the tracking, and a bug here would be debugged as a tracking bug |
| RapidJSON | Fastest; SAX parsing avoids building a document | Rejected — the performance that justifies it is not needed. Reading is excluded from the SYS-007 cycle measurement, and ADR-005 says file replay is a transport adapter to be replaced by UDP. Its API also costs more to read |
| nlohmann/json | Ubiquitous, header-only, obvious API, good diagnostics | **Accepted** |

**Decision.** nlohmann/json, pinned to `v3.11.3` by `FetchContent` with `SYSTEM`,
linked `PRIVATE` to `mstt::io`.

**Reasoning.** Parsing is not on the critical path and not the subject of this
project, so the criterion is reading cost and diagnostic quality rather than
throughput. `v3.11.3` rather than the newest release for the reason Eigen is pinned at
3.4.0 (ADR-007): it is what Ubuntu 24.04 ships as `nlohmann-json3-dev`, so the fetched
build and a future system build compile the same sources.

`PRIVATE` matters. The library appears nowhere in `mstt/io`'s public headers, so no
consumer compiles a 25,000-line header, and the parser can be replaced without
touching a single caller.

**The order-preserving type is the substance of this decision, not a detail.**
`nlohmann::json` stores objects in a `std::map` and hands keys back alphabetically. A
radar measurement is written `{"range_m": ..., "bearing_rad": ...}`, and the schema
states that `values` is ordered as the covariance rows are ordered. Sorted
alphabetically, `bearing_rad` comes first — so the default type would pair `4 m²` of
range variance with a bearing in radians on **every measurement in the file**.

That failure has no symptom at the point of the mistake. The resulting matrix is still
symmetric and still positive definite; it is a perfectly valid covariance about the
wrong two quantities. The filter would run, the covariance would shrink, the output
would look like a track, and the track would be meaningless. The engine therefore
parses with `nlohmann::ordered_json`, and the expected order is checked again where the
measurement model is applied — two independent guards, because this is the single
cheapest way to produce confident nonsense in the whole system.

**Consequence.** `mstt::io` is the only module that knows the input is JSON.
`test_measurement_io.cpp` asserts the value order survives a round trip, and the
tracker rejects a swapped pair outright.

---

## ADR-013 — The coordinated-turn model lives in the simulator, not in the filter

**Status:** Accepted · V0.4

**Context.** V0.3 could not tune the process noise intensity `q`, because scenario G's
target flies an exactly constant-velocity path: with no unmodelled acceleration there
is no model error for `Q` to represent, `Q` contributes 0.004% of the innovation
covariance, and the NIS statistic is blind to `q`. V0.4 introduces a manoeuvring
target to supply the missing model error.

**Options.**

| Option | Assessment |
|---|---|
| Coordinated turn — constant turn rate, speed preserved | **Accepted** |
| Piecewise-constant acceleration segments | Rejected — the target would speed up and slow down, so the manoeuvre's magnitude would be confounded with a speed change, and it is not what a turning aircraft does |
| Waypoint following with a guidance loop | Rejected — realistic, and introduces a control law to debug and tune. The trajectory would no longer have a closed form, so truth would be a discretization rather than an exact solution, which costs SYS-003 its exactness argument |

**Decision.** A coordinated turn, scheduled per target over half-open time intervals.
The transition matrix is the exact solution of the model over the step, so truth
follows the arc rather than the chord and subdividing the timestep changes nothing.

**The filter does not get this model.** It continues to assume constant velocity while
the simulated target turns. That asymmetry is the entire purpose of V0.4: the question
is how a constant-velocity filter copes with model error it was never told about, and
giving the filter the simulator's model would answer a different and much easier
question.

**Reasoning.** A coordinated turn rotates the velocity vector at a constant rate
without changing its magnitude, so the manoeuvre is a pure lateral acceleration of
`v·ω` — one number, stated in the scenario, directly comparable to the acceleration
`q` is supposed to represent. It is also the canonical manoeuvre model in the tracking
literature and the model an interacting-multiple-model filter would carry, so nothing
here is thrown away if that is built later.

**Consequence.** The formula is written through `sinc` rather than as
`sin(a)/ω` and `(1 − cos a)/ω` directly. Evaluated naively the first divides by zero at
`ω = 0` and the second cancels away every significant digit for small `a`. Using
`sin(a)/ω = Δt·sinc(a/π)` and `(1 − cos a)/ω = Δt·(a/2)·sinc(a/2π)²` is exact at
`ω = 0` and well conditioned near it, with no branch — a tolerance branch would make
the model discontinuous at whatever the tolerance happened to be, visible as a step in
the trajectory.

---

## ADR-014 — Keep q = 0.5 m²/s³, and record that no single value is consistent

**Status:** Accepted · V0.4

**Context.** V0.3 set `q = 0.5 m²/s³` on physical grounds — roughly 0.7 m/s² of
one-sigma unmodelled acceleration — and recorded that the choice could not be
validated, because scenario G contains no manoeuvre. Scenario H supplies one: two
opposing 90° turns at 10 °/s, a sustained lateral acceleration of 1.56 m/s².

**What was measured.** Every figure below is from `docs/test-results.md`, V0.4.

With a manoeuvre present, NIS finally has leverage. On scenario G, sweeping `q` over
500× moved the mean NIS from 1.90 to 1.83. On scenario H the same statistic runs from
2.52 at `q = 0.1` (+6.2 standard errors, overconfident) through 2.00 at `q = 0.5`
(+0.03 s.e.) to 1.78 at `q = 20` (−2.6 s.e.).

**NIS selects `q ≈ 0.51`.** The prediction made before measuring — `q ≈ σ_a² = 2.44`
from the peak lateral acceleration — was wrong by a factor of five. The mean-square
acceleration over the run, `σ_a²` × the 30% duty cycle of the turns, gives 0.73, which
is within 1.4× of the measured value. **The white-noise-acceleration intensity should
be matched to the mean-square acceleration over a run, not to the peak.**

**Decision.** `q = 0.5 m²/s³` is retained unchanged.

**Reasoning.** Position RMSE on H is minimised near `q = 2.4` (1.852 m against 2.142 m
at `q = 0.5`), so there appears to be a trade. There is not. Cross-checking both
candidates on both scenarios settles it:

| q | G position RMSE | H position RMSE | G NIS dev | H NIS dev |
|---|---|---|---|---|
| **0.5** | **1.807 m** | 2.142 m | −1.53 s.e. | **+0.03 s.e.** |
| 2.4 | 2.168 m | **1.852 m** | −1.83 s.e. | −1.58 s.e. |

`q = 2.4` buys 0.29 m on H and gives back 0.36 m on G, while being less consistent on
both. It is worse on average and less honest. There is no trade to make.

The deeper reason to prefer NIS over RMSE for this choice: **NIS can be computed on
real sensor data and RMSE cannot.** Tuning by RMSE means tuning against something the
system will never have in the field, and a tuning procedure that cannot be repeated on
real data is not a procedure.

**The part that matters more than the value.** A second statistic, NEES, was added at
V0.4 and tells a different story. NEES compares the estimation error against the
reported covariance; NIS compares the innovation against its predicted size. On
scenario H, split by flight phase:

| Phase | NIS | NEES (expected 4.0) | Verdict |
|---|---|---|---|
| Straight, 42 s | 1.88 | 3.09 (−6.0 s.e.) | underconfident |
| Turning, 18 s | 2.09 | 9.19 (+24.1 s.e.) | **overconfident by 2.3×** |

**SYS-006 passes in both phases while the covariance is wrong by a factor of 2.3
during the turns.** NIS is necessary and not sufficient: a filter that lags a
manoeuvring target keeps producing innovations consistent with `S` while its estimate
sits well away from the truth.

And no single `q` fixes it. Bisecting for the value that makes each phase's NEES equal
4:

| Phase | q for NEES = 4 |
|---|---|
| Straight | **0.280 m²/s³** |
| Turning | **1.170 m²/s³** |

A **factor of 4.18 apart**. At the straight-optimal value the turns are 4.3× too
confident (NEES 17.3); at the turn-optimal value the straight legs are 1.6× too
uncertain (NEES 2.50). This is not a tuning failure — it is a measured demonstration
that a single-model constant-velocity filter cannot be consistent on a target that
both cruises and manoeuvres.

**Consequence.** `q` stays at 0.5, chosen by the only criterion that works without
ground truth, and SYS-014 is opened as a requirement the current filter does not meet,
with the 4.18× ratio recorded as the reason. The remedy is a manoeuvre-adaptive filter
— an interacting-multiple-model bank running a constant-velocity and a
coordinated-turn model together — which is deferred rather than built, because the
case for it is now a measurement rather than an opinion and can be revisited with
evidence. The coordinated-turn model it would need already exists in
`mstt.sim.motion`.

---

## ADR-015 — Global nearest neighbour for data association

**Status:** Accepted · V0.5

**Context.** With one target the tracker could assume every measurement belonged to
its one track. With several, that assumption is not approximate but absent: the filter
mathematics of V0.3 is unchanged, and all of the new difficulty is deciding which
measurement updates which track.

**Options.**

| Option | Assessment |
|---|---|
| Nearest neighbour — each measurement to its closest track, greedily | Rejected |
| **Global nearest neighbour — minimum total cost under a one-to-one constraint** | **Accepted** |
| JPDA or MHT — probabilistic or multi-hypothesis | Deferred |

**Decision.** Gate on the Mahalanobis distance, then solve the assignment globally
with the Hungarian algorithm.

**Reasoning.**

*Why not greedy.* Greedy nearest neighbour is order-dependent: process the
measurements in a different order and get a different answer, from the same data. It
can also hand one track two measurements, or take a track's best match and leave a
second track with nothing but a poor one. The smallest case that shows it is two
tracks and two measurements with costs `[[1, 2], [2, 9]]`: greedy takes the 1, which
forces the 9, for 10. Conceding the first track its second choice costs 2 and frees
the other column for 2, for 4. **This is not a corner case.** It is what happens when
two targets pass close to one another, which is the situation association exists for
and the reason scenario D is in the repository.

*Why the one-to-one constraint is honest.* A target produces at most one detection per
scan. That is a property of the sensor, not a simplification adopted for convenience,
so a solver that enforces it is modelling the world rather than approximating it.

*Why not JPDA or MHT.* Both are better in dense clutter, because both decline to
commit: JPDA updates each track with a probability-weighted blend of every gated
measurement, and MHT defers the decision by carrying hypotheses forward. Both are also
a version's worth of work on their own -- MHT needs hypothesis trees and a pruning
policy, without which it grows without bound -- and neither can be evaluated until
track management exists to say when a hypothesis has died. Revisit after V0.6, with
scenario F as the evidence.

**Consequence: gating comes first, and is nearly free.** The test for whether a
measurement could have come from a track is the squared Mahalanobis distance of the
innovation, which is the NIS statistic already built at V0.3. Same quantity, different
question: as a diagnostic NIS asks whether the filter is honest, and as a gate it asks
whether a measurement is admissible. The gate uses the **one-sided** upper quantile,
because a measurement agreeing with the prediction better than expected is not
suspicious.

**Consequence: the optimal assignment is not unique, but the optimal cost is.** When
costs tie, two correct implementations can return different pairings. This is not
hypothetical -- a symmetric geometry produces exact ties. The cross-language vectors
of ADR-008 therefore compare **total cost**, which is well defined, and not the
pairing, which is not. Within one implementation the result stays deterministic, as
SYS-003 requires.

**Consequence: inadmissible pairs are priced, not excluded.** The solver maintains
dual potentials by adding and subtracting matrix entries, and two infinities meeting
produce a NaN that propagates silently. Gated-out pairs therefore carry a large finite
sentinel. A pair the solver was forced into is discarded afterwards rather than
trusted: the solver must assign every row it can, and being the least-bad option is
not evidence.

**The sentinel's magnitude is load-bearing, and the obvious argument for a small one
is wrong.** It is tempting to reason that any value above the gate suffices, because
swapping a sentinel for an admissible pair always reduces the total. That compares one
position at a time, while two assignments differ in several at once. Brute force over
4000 random gated matrices found 111 where a sentinel of `gate + 1` and one scaled by
the matrix size disagree. The smallest is kept as the golden case `sentinel_pressure`:
with a gate of 9.2103 and a sentinel of 10.21, the solver **abandons a track that has
an admissible measurement at 8.13**, because dropping it buys two cheaper pairs
elsewhere. The track is lost to arithmetic rather than to the gate. Scaled by the
matrix size, every track that can be paired is.

**Verification.** The solver is checked against brute force -- every permutation, for
matrices small enough to enumerate exhaustively. A second library would establish only
that two implementations agree; enumeration establishes that the answer is optimal.

## ADR-016 — A miss is a scan that arrived, not a detection that did not

**Status:** Accepted · V0.6

**Context.** SYS-008 requires a track to be deleted after K consecutive *missed
detections*. The phrase reads as though it needs no definition. It does, and the
definition changes what the requirement can do.

**What was measured before deciding.** `E_missed_detections` runs a radar at a 0.60
detection probability with no false alarms. Its measurement stream holds **347 scans
of exactly one measurement each**, with gaps of up to 1.0 s between consecutive
timestamps. A scan in which the radar detected nothing is not an empty scan in the
file. It is an *absent* scan. The simulator writes a record per detection, so a scan
with no detections leaves no trace.

**Options.**

| Option | Assessment |
|---|---|
| **A miss is a scan that arrived and the track did not claim** | **Accepted** |
| Synthesize empty scans at the sensor's declared update rate, so a non-detection is a counted miss | Rejected |

**Decision.** A track is charged a miss only when a scan arrives that it receives
nothing from. A gap in the stream charges nothing.

**Reasoning.**

*The rejected option makes the tracker invent its input.* Synthesizing scans at
`update_rate_hz` couples the tracker to a figure declared in the run summary, and from
V0.9 two sensors at different rates make "the cadence" ambiguous. Worse, it would
change nothing about the estimate: ADR-010's continuous-time process noise was chosen
precisely so that predicting across a whole gap is identical to predicting through it
step by step. Only the miss counter would differ — the tracker would be manufacturing
input in order to delete tracks it has no reason to delete.

*A gap should not kill a track, and K firing there would be the defect.* During a gap
no information arrives about anything. The track coasts, its covariance grows, and the
next real detection re-associates. That is correct behaviour and `E_missed_detections`
confirms it: the single track survives the whole run and scores 2.0115 m position RMSE,
3.28× better than a raw measurement.

*K still fires, wherever it is needed.* The rule bites whenever something else keeps
scans arriving:

- `F_false_alarms` — all 601 scans present, 1 to 14 measurements each. A track whose
  target has gone is charged a miss every scan, and 2368 clutter-born tracks are
  deleted this way or by the N-scan window.
- `C_multi_target` — nine other targets keep the scans coming, so a track that loses
  its own target is charged misses normally.

The only case where a miss goes uncounted is a scan where *every* track missed and no
clutter appeared — which is exactly the case where every track should coast equally.

**Consequence.** `E_missed_detections` tests coasting, not deletion. The scenario
file's own comment claimed it "exercises the track-deletion logic in V0.6"; that was
written before any of this was measured and is corrected in the scenario.

## ADR-017 — A fresh track outbids a mature one, and the gate cannot fix it

**Status:** Resolved by [ADR-018](#adr-018--associate-on-the-negative-log-likelihood-per-pair) · V0.6 (fixed V0.7)

**Context.** V0.6 was expected to let the gate return to the textbook 0.99. V0.5 had
opened it to 0.9999 only because every legitimate gate rejection became a permanent
duplicate track, and confirmation and deletion remove that. The duplicates are indeed
removed. The conclusion was still wrong.

**What was measured.** Confirmed tracks held at the end of a run, by gate probability:

| gate p | `C_multi_target` (10 targets) | `D_crossing` (2) | `F_false_alarms` (1) |
|---|---|---|---|
| 0.99 | **12** | 2 | 6 confirmed over the run |
| 0.995 | 12 | 2 | 3 |
| 0.999 | 11 | 2 | 2 |
| **0.9999** | **10** | 2 | **3**, of which 1 holds the target for all 601 scans |

Tightening the gate is worse on every scenario, monotonically. That is the opposite of
what a gate is for.

**Root cause.** A rejected measurement does not merely create a track that dies. It
creates a **competitor**, and the competitor wins.

A freshly initiated track carries the full `initial_velocity_sigma_mps` prior — 20 m/s
on each component — so its innovation covariance `S` is large. The association cost is
the NIS, `ν' S⁻¹ ν`, and a large `S` makes the NIS small *however wrong the prediction
is*. ADR-015 chose NIS as the cost on the implicit assumption that tracks are
comparable, which held while every track in a run was mature. V0.6 is the first version
in which they are not.

So the sequence is: a real detection falls outside a mature track's gate → it initiates
a fresh track → on the following scans the fresh track's small NIS beats the mature
track's → the mature track starves and is deleted after K misses → the target continues
under a new identity. Read directly from `run.log` on `F_false_alarms` at p = 0.99:

```
t=  18.8  track  763  initiated tentative from measurement 959
t=  19.2  track  763  confirmed on 3 detections in 5 scans
t=  19.4  track    7  deleted after confirmation: 4 consecutive misses
```

Track 763 confirmed on three detections that all belonged to track 7.

**Confirmed by experiment, not by argument.** Shrinking the initial velocity prior
shrinks the fresh track's advantage and should shrink the effect. On `F_false_alarms`:
20 m/s → 6 confirmations, 10 → 4, 5 → 3, 2 → 3. In the predicted direction and by
roughly the predicted amount. (A 2 m/s prior is not a remedy — the targets move at
about 9 m/s — only a probe.)

**Decision.** Record the defect, keep the gate at 0.9999, and defer the fix.

**The fix, designed but not built.** The assignment should minimise the negative
log-likelihood of the association rather than the Mahalanobis distance. Dropping the
constants, that is

```
cost = ν' S⁻¹ ν + ln|S|
```

The `ln|S|` term is exactly what is missing: it charges a track for the size of its own
uncertainty, so a fresh track no longer buys a low cost by being uncertain. **Gating
must stay on the NIS alone** — gating is a chi-squared test and `ln|S|` has no place in
it — so `associate` needs the gating statistic and the cost as separate inputs, with
the existing two-argument form delegating with `cost == nis`. The golden vectors are
unaffected, since they freeze the mapping from a cost matrix to an assignment.

**Why not now.** This is V0.5's association module, and changing it properly means a
Python reference change, a C++ port, golden vectors regenerated in both directions
(ADR-008), mutation testing, and a before-and-after measurement on every scenario. That
is a version's worth of work, not an addendum to this one. V0.6's own objective —
SYS-008 and SYS-009 — is met, and track continuity is SYS-012 at V0.8, so the defect is
on the roadmap rather than ahead of it.

**What it costs to defer.** The gate stays wider than it should be, so more clutter
enters it than necessary. At 0.9999 that is affordable: `F_false_alarms` initiates 2371
tracks, confirms 3, and the one scored track holds the target for 598 of 601 scans with
no clutter in it at all. The cost is paid in track initiations the lifecycle then throws
away, not in accuracy.

**Resolution (V0.7).** Fixed as designed in its essentials, and wrong in two details
that only implementation found. ADR-018 records both.

- *"The golden vectors are unaffected."* **Correct**, and verified rather than assumed:
  regenerating the file after the change was md5-identical, and after the new
  `log_determinants` column was added every one of the 20 pre-existing cases was
  unchanged in every column it already had.
- *The fix needs only a separate cost input.* **Incomplete.** The sentinel in
  `gated_cost_matrix` used the gate threshold as an upper bound on admissible costs,
  which holds for the NIS and for nothing else. It had to be rederived; left as it
  was, a property test abandons pairable tracks on 5 of 12 random seeds.
- *`ln|S|` "charges a track for the size of its own uncertainty."* **Wrong for this
  engine.** That is the textbook reading, with a fixed sensor `R`. ADR-004's converted
  radar measurement has `|R_xy| = r² σ_r² σ_θ²`, so `S` depends on the measurement as
  well as on the track and `ln|S|` must be charged per pair.

---

## ADR-018 — Associate on the negative log-likelihood, per pair

**Status:** Accepted · V0.7. Its gate decision is superseded by [ADR-020](#adr-020--tighten-the-gate-to-0999-on-sys-012s-evidence) (V0.8); the association cost stands.

**Context.** ADR-017 root-caused a defect in V0.5's association cost. Minimising the NIS
compares Mahalanobis distances measured with different rulers, and a freshly initiated
track -- carrying the full 20 m/s velocity prior -- has a wide enough `S` to make any
innovation look small. It outbid mature tracks for their own detections, and on
`F_false_alarms` at gate 0.99 the one target was held by three identities in turn.

**Decision.** Gate on the NIS alone; minimise

```
cost_ij = ν_ij' S_ij⁻¹ ν_ij + ln|S_ij|
```

That is twice the Gaussian negative log-likelihood with the constant `ln 2π` dropped. A
constant shifts every assignment's total equally, so it cannot change which is
cheapest, and nor can the scale. **Gating stays on the NIS** because the threshold is a
chi-squared quantile, and a chi-squared test applies to a chi-squared statistic.

**Why per pair.** `S_ij = H P_i H' + R_j`. With a fixed `R`, `ln|S|` would be a property
of the track alone and constant along each row. This engine's `R` is the converted
radar covariance, whose determinant grows with the square of the measurement's range.
Measured over the shipped runs, the spread in `ln|R|` alone is:

| Scenario | Range span | `ln\|R\|` spread |
|---|---|---|
| `G_single_clean` | 352.8–448.1 m | 0.478 |
| `C_multi_target` | 200.1–880.5 m | 2.963 |
| `F_false_alarms` | 0.1–999.8 m | **19.447** |

The gate at p = 0.9999 is 18.421. On the scenario ADR-017 was diagnosed on, collapsing
`ln|S|` to one value per track would be a larger error than the defect being fixed.
`association_cost` accepts both forms -- per track for a fixed-`R` sensor, per pair
otherwise -- and the tracker always passes the full matrix.

**The sentinel had to be rederived.** Every assignment selects exactly `k = min(rows,
columns)` entries, so requiring an assignment with `s` sentinels to beat every one with
`s + 1` reduces to `sentinel > k (c_max − c_min) + c_min` over the admissible costs.
`max(c_max, 0) + (k + 1) · max(c_max − c_min, threshold) + 1` satisfies it for any
finite matrix, signed or not, and reduces to V0.5's `threshold · (k + 1) + 1` when
nothing is admissible -- which is why the pre-V0.7 golden vectors still hold. Reverting
to V0.5's formula makes the property test abandon pairable tracks on 5 of 12 seeds.

**Measured, before and after.** V0.6's tracker was rebuilt from `develop` and both were
scored by the same scorer on the same runs. Confirmed tracks over the run:

| Gate | `C_multi_target` (10) | `D_crossing` (2) | `E_missed_detections` (1) | `F_false_alarms` (1) | `H_manoeuvring` (1) |
|---|---|---|---|---|---|
| 0.99 | 24 → **14** | 6 → **3** | 4 → **1** | 6 → **3** | 2 → **1** |
| 0.995 | 17 → 13 | 3 → **2** | 2 → **1** | 2 → 2 | 2 → **1** |
| 0.999 | 12 → **10** | 2 → 2 | 1 → 1 | 2 → 2 | 1 → 1 |
| 0.9999 | 10 → 10 | 2 → 2 | 1 → 1 | 3 → 3 | 1 → 1 |

Confirmed tracks held at the end of `C_multi_target` at 0.99, ADR-017's metric: 12 → 10.
On `E_missed_detections` at 0.99, position RMSE after settling falls from 2.7152 m to
2.0421 m -- detection gaps widen a mature track's covariance, which made the old
outbidding worse there. **At 0.9999 all seven scenarios reproduce V0.6 to the last
recorded digit**, so V0.6's published results stand as V0.7's.

On `F_false_alarms` at 0.99, V0.6 held the target as track 7 for 0.2–19.0 s, track 763
for 19.2–55.3 s and track 2264 to the end. V0.7 holds it as track 7 for all 60 s.

**Locked in by a test across forty clutter fields.** A synthetic target in uniform
clutter, 600 scans, seeds 1–40, at gate 0.99. A field counts as lost when no single
identity holds the target for 55 of its 59.9 s: **13 of 40 without `ln|S|`, 1 of 40
with it.** A single field could not discriminate, because whether a handover happens
depends on where the clutter and the occasional large target error fall; the draws are
made from `std::mt19937` directly because the standard distributions differ between
libstdc++ and libc++, and the GCC runner would otherwise test a different field.

**The gate stays at 0.9999.** The fix makes a tighter gate viable -- at 0.999 every
scenario but `F_false_alarms` holds exactly the right number of tracks -- but not
better. Against 0.9999, 0.999 gives identical confirmed counts and RMSE on five
scenarios; on F it confirms one fewer false track but starts 24 more (2395 against
2371); on C it starts 3 more and adds 0.0076 m of RMSE. A parameter change should be
justified by a measured improvement, and this is not one.

**What remains: track existence is not priced.** Seed 38 loses the target at 30.0 s
under *both* costs, and the mechanism is measured. At 29.7 s the target's own detection
lands at NIS 13.97 from the confirmed track, outside the gate, and initiates a tentative
track sitting on the target. At 29.8 s the next detection is noisy toward it:

| Track | NIS | `ln\|S\|` | Cost |
|---|---|---|---|
| Confirmed, ~297 detections | 3.88 | 5.65 | 9.53 |
| Tentative, one scan old | 0.82 | 7.23 | **8.06** |

After a single 0.1 s scan the newcomer's `ln|S|` penalty is 1.58, smaller than the NIS
gap of 3.06, so it wins by either cost -- and by the likelihood it is not wrong. What
neither cost represents is that a track one scan old is far less likely to exist than
one confirmed on hundreds of detections. That is a track-existence term, as in
integrated PDA or a track log-likelihood ratio, and it is the remedy for what is left.
It is also what a tighter gate would expose more often, which is a second reason the
gate stays where it is.

**Alternatives rejected.**

- *Shrink the initial velocity prior.* ADR-017 used this as a probe and it does reduce
  the effect, but the targets move at about 9 m/s; a prior tight enough to remove the
  advantage would make the filter wrong about every real new target.
- *Withhold measurements from tentative tracks.* A real target's tentative track would
  starve while its own detections initiated fresh tracks beside it, so it could never
  confirm. Rejected at V0.6 for that reason, and still rejected.
- *Per-track `ln|S|`.* The textbook form, wrong for converted measurements; above.

**Consequences.** The association cost may be negative, and nothing downstream assumes
a sign. The golden file gains a `log_determinants` column holding either one value per
track or one per pair; readers fold by counting, and the two readings coincide wherever
they are ambiguous. `KalmanFilter::innovation_statistics` returns the NIS and `ln|S|` of
one `S`, so the gate and the cost cannot disagree about which `S` they mean.

---

## ADR-019 — Measure continuity and false tracks from measurement provenance

**Status:** Accepted · V0.8

**Context.** SYS-012 requires track continuity and false-track count for every run.
Both need to know, at every moment, which track was following which target. The
existing scorer pairs each target with one track for the whole run by mean position
error, so a handover is invisible to it by construction: when one track hands a target
to another, only one of them can be "the" track.

**Decision.** Decide which target a track was following from **what it consumed**.
Every `init` and `update` row names the measurement it consumed, and the simulator's
evaluation key, `measurement_truth.csv`, says which target produced each measurement
or that none did. Joined, they say exactly what each track was fed. Per target, over
its detections: **coverage** (taken by a confirmed track), **identity switches**
(changes of consuming track, in time order) and **continuity** (share held by its
single most frequent confirmed track). Per ever-confirmed track, over everything it
consumed: **false** when clutter supplied at least half, otherwise credited with its
leading target, and **redundant** when another track held that target longer.

**Alternative rejected: distance, as in the CLEAR-MOT benchmark.** Pairing tracks with
targets within some radius at each scan is the industry-standard method, and it works
on any data with ground-truth positions. It needs a radius, which is a knob that moves
the answer. Worse, it fails on exactly the scenario built to test identity:
`D_crossing`'s targets pass at zero separation, where no radius can say which is which.

**That failure is not hypothetical, and provenance found what distance had missed.**
V0.5 reported that identity in `D_crossing` "flickers only inside the 0.4 s window
where the targets are closer together than the sensor's own 7.2 m cross-range
error". Provenance shows four single-detection exchanges between 19.2 s and 20.6 s, a
1.4 s window, at separations from 1.4 m to 11.3 m. Each is one track taking the other
target's detection for a single scan, and each target ends on the identity it started
with. The qualitative claim stands; the measured bounds were wrong.

**Switches and continuity answer different questions, and both are reported.** A
swap and a swap back is two switches, the same convention as CLEAR-MOT's ID-switch
count, so `D_crossing` scores 8 switches while each target is held by one identity for
98.96% of its detections. Switches count every association error, including
momentary ones at a crossing; continuity asks whether a target kept its identity.
Neither alone describes `D_crossing` correctly.

**"False" is defined by clutter, not by the absence of a majority target.** The first
version credited a track only when one target supplied a strict majority. Working
through a crossing showed it would label two tracks that swapped targets mid-run as
false -- counting one identity swap twice, under two names.

**Consequences.**

- **Simulation only**, as SYS-014's estimation consistency is: recorded footage has no
  evaluation key. When V0.9 brings recorded data, it will need a distance-based method,
  with its radius chosen and stated, for that data specifically.
- **Association, not estimation.** A track fed the right measurements is following the
  right target; how well it estimates that target is what position and velocity RMSE
  measure.
- **Initiation lag is charged.** A track's first detections arrive before it is
  confirmed and count as uncovered, so continuity tops out just below 1 -- 0.9965 on a
  clean single-target run with M = 3.
- **The key and the tracks are cross-checked.** A consumed measurement missing from the
  key, or consumed twice, is an error rather than a skipped row. On its first run the
  check found an existing test fixture describing a track initiated from a measurement
  that was never produced.

**What it measured, before the first change it informs.** V0.6 against V0.7 at gate
0.99, all seven scenarios: identity switches 112 → 26, redundant tracks 27 → 7, and
the worst-held target's continuity 0.5458 → 0.9080 on `C_multi_target` and
0.5890 → 0.9734 on `F_false_alarms`. ADR-018's claim, measured by the requirement's
own metric instead of by ad hoc counts.

---

## ADR-020 — Tighten the gate to 0.999, on SYS-012's evidence

**Status:** Accepted · V0.8. Supersedes ADR-018's gate decision.

**Context.** ADR-018 kept the gate at 0.9999: against 0.999 it was equal on five
scenarios and mixed on two, and "a parameter change should be justified by a measured
improvement". That was right on the metrics V0.7 had. SYS-012's metrics add the one
V0.7 could not see. The only false track in any scenario, at any gate, under either
version, was `F_false_alarms` at 0.9999 -- and one track on one scenario is not
evidence of anything.

**Measured, not argued.** `F_false_alarms` regenerated with seeds 1–40, the V0.7
tracker run at four gates, each run scored by the full evaluator:

| Gate | False tracks | Runs with one | Redundant | Switches | Worst continuity, mean / min | Position RMSE |
|---|---|---|---|---|---|---|
| 0.99 | 6 | 6 | 20 | 52 | 0.9546 / 0.4975 | 1.7970 m |
| 0.995 | 7 | 7 | 6 | 22 | 0.9754 / 0.5008 | 1.7568 m |
| **0.999** | **12** | **10** | 1 | 2 | 0.9948 / 0.9900 | 1.7477 m |
| 0.9999 | 21 | 17 | 1 | 2 | 0.9957 / 0.9917 | 1.7448 m |

Paired seed by seed, 0.999 against 0.9999: **fewer false tracks on 8 fields and more
on none**; identical identity switches on every field; continuity lower on 14 fields.
On all 40, the continuity lost equals the coverage lost exactly, so the cost is
entirely detections rejected into tentative tracks -- 0.085 percentage points on
average, 0.67 at worst -- and never an identity.

**Decision.** Default `gate_probability` = 0.999. A wider gate lets more clutter fall
inside a tentative clutter track's gate, so clutter sequences confirm; narrowing it
removes 43% of false tracks for a coverage cost under a tenth of a percentage point.
Decided by the user from this measurement.

**Not tighter.** At 0.99 false tracks fall again, to 6, but identity switches rise from
2 to 52 and one field's worst continuity falls to 0.4975. Every rejected target
detection starts a tentative track on the target, and nothing in the cost prices how
unlikely a one-scan-old track is to exist (ADR-018). That defect has to be fixed before
the gate can go tighter.

**Consequences on the shipped scenarios.** `F_false_alarms` loses its one false track
and confirms 2 tracks instead of 3. Every scenario passes SYS-006 against the new
truncated expectation of 1.9862. `G`, `H`, `D`, `B` and `E` keep identical RMSE and
mean NIS. `C_multi_target` pays the measured cost: 13 tracks initiated instead of 10,
position RMSE 2.1906 m instead of 2.1830 m, continuity 0.9948 instead of 0.9964. Cycle
time is unaffected.

---

## ADR-021 — Sanitizers, clang-tidy, and a Docker image, each proven to fire

**Status:** Accepted · V0.8.1. Delivers ADR-002's V0.8 tooling and ADR-007's image.

**Context.** ADR-002 promised sanitizers and static analysis at V0.8, and ADR-007 a
Docker image. V0.8 was spent on SYS-012. The pieces were partly present but inert:
`MSTT_ENABLE_SANITIZERS` existed in CMake and nothing had ever built with it, and
`.clang-tidy` had existed since V0.3 with warnings allowed and nothing running it.

**Principle.** A clean result from a checker means something only if the checker has
been seen to fail. Each tool below was shown a planted defect before its clean result
was believed.

**Sanitizers.** The C++ CI job becomes a two-variant matrix. The sanitizer variant is
a Debug build with `-fsanitize=address,undefined`, leak detection on, run through the
same unit tests and the same seven scenarios as the release build (now one script,
`scripts/end_to_end.sh`, shared with the image).

| Evidence | Result |
|---|---|
| Planted heap overflow, planted signed overflow (DEV-1, Apple Clang) | Both caught, at the planted line |
| Planted leak (CI, GCC 15.2.0, throwaway branch, deleted) | LeakSanitizer: 400 bytes, that test failed, the other 205 passed |
| 205 unit tests and seven scenarios, DEV-1 and CI | No reports |
| Sanitized Debug output against release output, all seven scenarios | `tracks.jsonl` and `run.log` byte-identical |

The first heap-overflow probe was *not* caught, and why matters: it read through
`EXPECT_EQ(p[i], 0)`, which takes its argument by reference, so the out-of-bounds read
happened inside GoogleTest, which is built without the flags. Only code compiled with
the flags is instrumented -- ours and the header-only Eigen. Leak detection exists only
in CI: Apple's AddressSanitizer has none.

**Static analysis.** clang-tidy, pinned to 21.1.1 through its PyPI wheel so CI and a
developer run the same checks; any finding fails.

| Option | Assessment |
|---|---|
| Enable checks one at a time, as the V0.3 file did | Rejected -- a check never enabled is never evaluated, and a new clang-tidy's checks are off by default |
| Enable every family, remove checks with a reason each | **Accepted** |
| cppcheck as well | Rejected for now -- a second analyser doubles the suppression work for findings clang-tidy's analyser already covers |

With every family on, V0.8.0 produced 703 distinct findings. **None was a defect in
`src/` or `apps/`.** The removed checks are the ones that made up that noise; each
removal is justified in `.clang-tidy`. Twenty findings were true and are fixed, all
minor: unused using-declarations, floating-point loop counters in two sweep tests, a C
array, int products widened to `long long`, a helper outside its anonymous namespace.
Tracker output is byte-identical before and after. In tests, the checks GoogleTest's
macros defeat are off -- chiefly `unchecked-optional-access`, which cannot see that
`ASSERT_TRUE(x.has_value())` returns.

The planted leak was also caught by clang-tidy's static analyser, independently of
LeakSanitizer, and a planted floating-point loop counter fails the run.

The first full run was worthless, and looked fine. Homebrew's clang-tidy could not find
the macOS SDK, every file failed to parse on `<cmath>`, and it still printed specific,
confident findings from the broken parse -- among them an "unused" `seed` parameter
that is plainly used, and a "chained comparison" that is a template call. Acting on
those would have meant editing correct code. The runbook now requires
`-isysroot` on macOS and says to search for `file not found` before believing a
finding that looks impossible.

**Docker.** `docker/Dockerfile` is Ubuntu 26.04 -- the CI runner's release, so the same
GCC -- and its default command runs both test suites and all seven scenarios. A CI job
builds and runs it, because the development machine has no Docker and nothing else
would notice it rot. Its first build passed everything, on Python 3.14, which nothing
had run on before, and all 78 scored lines across the seven scenarios matched DEV-1's
to the last digit. It is a test environment, not a deployment image. `.dockerignore`
repeats `.gitignore`'s secret patterns, because the image is built from the working
tree rather than from git and nothing else would keep a local key out of a layer.

**Not done: dashboards.** Early build reports listed "V0.8 Docker and dashboards". The
evaluator already writes a report and plots per run, and nothing has needed more. A
dashboard would be scope with no requirement behind it, so it is dropped rather than
deferred.

**Consequences.** CI has four jobs and a fifth variant: Python, C++ release, C++
sanitizers, clang-tidy, Docker. Any machine with Docker can now reproduce the CI GCC
build; DEV-1 still cannot, having no Docker. The tracker's behaviour is unchanged.


---

## ADR-022 — A camera reports a pixel column, and the tracker models pixels

**Status:** Accepted · V0.9. Extends ADR-005's schema; ADR-003 named the camera.

**Context.** V0.9 adds a camera, the project's first sensor that measures no range.
A detector working on an image produces a pixel position. What goes into
`measurements.jsonl` decides where the pixel-to-world geometry lives.

| Option | On the wire | Who applies the camera's intrinsics |
|---|---|---|
| A: bearing | `bearing_rad`, already a world angle; R in rad^2 | The camera's own adapter, before the tracker |
| B: pixel column | `u_px` and R in px^2 | The tracker, from the camera's pose and intrinsics in `run_summary.json` |

**Decision.** B, the user's decision. I recommended A, on the grounds that it keeps
camera geometry out of the tracker and makes the camera look to the tracker like a
radar with no range.

**Reasoning for B.** It puts on the wire what a real detector produces, so the
recorded-video part of V0.9 writes the same rows the simulator does, with no
conversion step whose errors the tracker cannot see. The noise is specified where it
arises: a detector's error is roughly constant in pixels, and constant in angle only
at the centre of the image. With A the adapter would have to convert R itself, using
the same `cos^2(alpha)` factor the tracker's Jacobian now carries, and a mistake there
would be invisible to the NIS check because the tracker would believe it.

**What B costs.** The tracker carries the pinhole model: `u = c_x - f_x tan(alpha)`,
its Jacobian `-f_x / cos^2(alpha)` times the bearing Jacobian, and the refusal of a
track the camera cannot see (behind it, or projecting outside the image). The run
directory must carry each camera's pose and intrinsics (`cameras` in
`run_summary.json`, conventions section 6.6). Both models are pinned across languages
by golden vectors (`camera_model.csv`, `fusion.csv`) to 1e-12.

**A hazard found while building it.** Near 90 degrees off the boresight `tan` grows
without limit, so the predicted column's variance does too, and the NIS of any
detection against such a track falls towards zero. Measured: a track predicted 85
degrees off-axis passed the 0.99 gate against a detection at the image centre and was
moved 26 m. A camera cannot have seen a target outside its image, so the model now
refuses any prediction outside `[0, W]`, which requires the image width as an
intrinsic. Without that, the gate would have accepted the camera's least informative
geometry most readily.

**Simulation.** `mstt.sensors.camera` projects with the forward/left form of the
pinhole, `u = c_x - f_x * left / forward`, not with the tracker's angle form. The two
are the same function, written two ways, and a test holds them equal to 1e-12 over a
range of boresights and angles. A simulator that called the tracker's model would
make the tracker's errors part of the truth it is scored against.

**Consequences.** `measurements.jsonl` gains `frame: image` rows. Readers that
assumed every row is polar had to be told otherwise: the run plot crashed on the
first camera run, and now draws the camera's field of view instead of its rows; the
measurement baseline scores radar rows only. The track plot had the same defect and
was fixed with ADR-023.

---

## ADR-023 — A camera refines tracks; the radar alone starts, confirms and deletes them

**Status:** Accepted · V0.9. Extends ADR-001's cycle and ADR-016's lifecycle to a
second sensor.

**Context.** With ADR-022 the tracker can model a camera row. What a camera frame may
do to the set of tracks is a separate question. A frame is a scan (one timestamp, one
sensor), so the V0.6 lifecycle would by default charge every track a hit or a miss
for it and initiate a track from every column no track took.

**Initiation: never.** A column fixes a line of sight with no range. A track started
from one would need a range from somewhere, and any default would be a guess placed
in the state as though it were measured. Unassociated camera columns are counted
(`camera_measurements_unassociated`) and discarded.

**The lifecycle: untouched by camera frames.**

| Option | For | Against |
|---|---|---|
| A: a camera frame is a hit or a miss for every track the camera can see | A camera that repeatedly fails to see a radar clutter track is real evidence against it | A column matches every track anywhere along its line of sight, so a camera hit is weak evidence that a track exists. M, N and K are counted in scans and were measured in radar scans (ADR-020); adding a 10 Hz camera would halve every window in time without anyone choosing to. And a sensor that cannot start a track could confirm one |
| B: camera frames move no counter | M, N and K keep the meaning ADR-020 measured. G against I then differs only in the state estimates | The camera's evidence against clutter tracks is unused |

**Decision: B.** A is a reasonable change, but one to be measured as a change on its
own -- against B, on the cluttered scenarios with a camera added -- not slipped in
with the first fusion.

**Association.** Each camera frame is associated on its own, by the same global
nearest neighbour, gate and cost as a radar scan (ADR-015, ADR-018), with three
differences:

1. **Only tracks the camera can see take part.** A track behind the camera or
   predicted outside its image has no row in the cost matrix, rather than a row of
   gated-out entries. An invisible prediction has no column and no Jacobian, so
   S = R, and offered to the solver it would match a detection near column 0 with a
   NIS near zero. A mutant that removed the filter was caught only after a test put a
   detection there.
2. **The gate has one degree of freedom.** The NIS of a column is chi-squared with
   one. Gating it with the two-dimensional threshold, 13.82 at p = 0.999 instead of
   10.83, would have admitted a correct column with probability 0.99980, not the
   configured 0.999. The 1-dof quantile is found by bisecting `erf(sqrt(x/2))` in both
   languages, and it agrees with `statistics.NormalDist` to 1e-13.
3. **nu is z - h(x), formed once.** The gate, the cost and the update all reuse the
   same predicted column and Jacobian, through `statistics_of_innovation` and
   `update_with_innovation`.

**Scoring: per sensor.** Pooling a 2-dof radar NIS with a 1-dof camera NIS failed
SYS-006 on I_radar_camera: a mean of 1.4833 against a 2-dof expectation of 1.9862,
-8.7 standard errors, from a filter whose radar and camera NIS were each on target
(+1.6 and -1.2 standard errors against their own truncated means). `metrics.json`
gains `consistency_by_sensor`, each block judged against its own degrees of freedom
and its own gate-truncated mean, and SYS-006 now requires every sensor to pass.
`consistency` keeps its meaning (the two-dimensional sensors together), so every
radar-only run scores to the same bits as before. The truncated moments for one
degree of freedom are derived in closed form and checked against quadrature to nine
decimals.

**Consequences.** Radar-only runs are unchanged: tracks.jsonl, run.log and metrics.json
(apart from the added key) are byte-identical on all seven earlier scenarios.
Scenario I joins the end-to-end script. The track plot, which crashed on a camera run
as the run plot had, draws radar NIS only and says how many camera updates it left out.

---

## ADR-024 — Over UDP, a late datagram is dropped and counted, never reordered or fatal

**Status:** Accepted · V0.9. Implements the UDP half of ADR-005.

**Context.** ADR-005 made the schema the contract and the transport an adapter, and
chose UDP for the live path. The file reader treats a record out of order, or one it
cannot parse, as a defective file and stops the run (V0.3). A datagram stream can
reorder, duplicate, corrupt or lose records without anything being defective, so the
UDP receiver needs its own answer to each.

**Option A: a reorder buffer.** Hold records for a window (say 200 ms of simulation
time), sort them, and release the oldest.
- *Advantage:* a record that arrives a little late is still used.
- *Disadvantage:* every record is delayed by the window, including the on-time ones
  that are nearly all of them. The window is a new tuning parameter with no measured
  value behind it. A record later than the window must still be dropped, so the
  drop-and-count path is needed anyway.

**Option B: drop and count.** Accept records in arrival order; drop one whose `t_s` is
earlier than the last accepted record's, and one that is not a record. Count both. An
end-of-stream datagram carrying the sender's count lets the receiver count losses.
- *Advantage:* no added latency and no new parameter. It treats a late record the way
  ADR-005 argued for: as worse than none, because the filter has moved past its time
  and cannot predict backwards. The tracker already handles a missing detection as a
  miss.
- *Disadvantage:* a record that arrives a few milliseconds late is lost, where Option
  A would have used it.

**Decision: Option B.** On loopback, the only transport V0.9 ships, reordering does
not occur in practice: every replay recorded in [`test-results.md`](test-results.md)
had zero late datagrams. A buffer would be a mechanism for a problem not measured.
If a networked feed later shows reordering, Option A can be added in front of B
without changing it.

Three further rules, each for one reason:
- **Nothing is dropped silently.** Counts of late, malformed and lost datagrams are
  printed and written to `run.log` as warnings, and an idle-timeout ending says that
  losses could not be counted. A tracker that quietly tracked a subset of its input
  is the failure the file reader's strictness was written to prevent.
- **Loopback only.** The receiver binds `127.0.0.1`, read back from the socket and
  tested. Receiving from a network is outside V0.9's scope, and listening on every
  interface would be the wrong default to ship.
- **The sender sends each line unchanged.** Re-encoding the JSON could change a
  float's last digit, and the two transports would disagree with nothing to show it.

**There is no backpressure.** UDP gives the receiver no way to slow the sender, so a
tracker slower than its feed fills the kernel's receive buffer and the kernel drops
what arrives next. This was first seen in CI, not predicted: the sanitizer build takes
9.6 ms a scan on F, a replay at 20x delivered a scan every 5 ms, and Linux, whose
buffer is capped near 416 KB, dropped 81 of 3060 records and the end marker. The
receiver behaved as designed -- it reported losses as uncountable and the check
refused to compare -- but two changes followed. The end marker is sent three times,
0.2 s apart, so a full buffer at the moment of the first does not hide the count. And
a replay's speed is chosen from the consumer's measured cycle time: the sanitizer job
replays at 4x, a scan every 25 ms against a worst scan of 24 ms.

**Consequences.** `tracker --udp <port>` replaces the file with a socket and nothing
downstream changes: `MeasurementSource` is the one interface, and the file reader and
receiver share one parser. `scripts/udp_replay.sh` runs in CI and checks that G, F
and I give tracks byte-identical to file replay. The tracker's log gains a `udp`
summary line, without the port, which the operating system picks: a log that changed
with it would not reproduce (SYS-003).

---

## ADR-025 — Recorded video: a per-frame CFAR detector, scored on held-out clips

**Status:** Accepted · V0.10. Implements the recorded mode of ADR-003, as amended.

**Context.** V0.10 measures a real detector on recorded civilian footage: the
Svanström Drone Detection Dataset (CC0), whose cameras sit on a pan/tilt mount that
follows the target. Its per-frame labels are drawn by hand and loose. Three questions:
how to detect, what the labels may be trusted for, and how to keep the result honest.

**How to detect.**

| Option | Measured on the development clips | |
|---|---|---|
| A. Background subtraction across frames | not built | The camera pans, so the background moves: wrong tool |
| B. Per frame, one noise level for the frame | 86.8% detected, 21.55 false alarms a frame | Smooth sky sets a low threshold that stubble and branches cross |
| C. Per frame, each pixel against its neighbourhood's clutter (CFAR), detections in high clutter not reported | 58.0% detected, 0.59 false alarms a frame | Chosen |

**Decision: C.** It is the radar technique the rest of the project already uses in
spirit: a constant false-alarm rate by judging each cell against its own
surroundings. Against trees or ground, though, a drone and a twig look alike in one
frame -- on the development clips, cutting false alarms from 11.8 a frame to 0.59
cost 31 points of detection, because the clutter limit removes both -- and only
motion over several frames could separate them. So the detector is limited to
targets against sky, and the limit is reported as a curve over `max_clutter`, not
hidden in one setting. Further tuning (shape, multiple scales, temporal filtering)
was declined: each round would fit the development clips more closely, and the
point of V0.10 is an honest measurement, not a strong detector.

**What the labels are trusted for.** Only whether a detection lies on the drone.
Several pixels loose, they cannot measure a column's precision without measuring the
labeller. The column noise is measured from the detector's own output instead, by
second and third differences over consecutive frames; the two agreeing is the check
that motion is not leaking in. The decoded labels are accepted only if every clip
has exactly one more slot than frames, since the decoder silently drops cells it
does not recognise, which would shift every later label.

**How to keep it honest.** Development clips 001-057 and held-out 058-114, split by
block, fixed before scoring. The operating point is chosen on development clips by a
rule written first (at most one false alarm a frame). The held-out clips are scored
once, at a recorded commit.

**Consequences.** Detections are written as camera rows in the tracker's schema
(`mstt.cv.measure`), with the measured noise, but never enter the tracker's reported
results: the footage has no radar to start a track, and no recorded camera pose. The
held-out clips have now been seen; any later change to the detector needs new
held-out footage, or its results are reported as development results.
