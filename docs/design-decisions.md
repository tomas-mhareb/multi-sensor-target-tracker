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
V0.1, a C++ build and ctest at V0.3, sanitizers and static analysis at V0.8.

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

---

## ADR-004 — Linear Kalman filter first, extended Kalman filter when required

**Status:** Accepted · V0.1 (KF at V0.3, EKF at V0.9)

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

---

## ADR-005 — Freeze the message schema; treat transports as adapters

**Status:** Accepted · V0.1 (file replay V0.1, UDP V0.9)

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

**Reasoning.** The Mac, the CI runner, and the V0.8 Docker image then compile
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
