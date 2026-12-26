# Implementation plan: `Quaternion.slerp` without side effects, allocations or precision loss (#151)

## Task summary

`irurueta-geometry-io` will interpolate rotations between shared keyframes on every drawn frame. Today
`Quaternion.slerp` normalises its arguments in place, creates an object when the dot product is negative, and divides by
a sine close to zero when the quaternions are very close. Goal: remove the three problems, keep the public signatures,
and add overloads on `double[]` and `float[]` arrays with offsets.

Source: GitHub issue #151
Base branch: develop
Evidence: text; target: pr

Choices made on the user's behalf (challenge them in review):
- **Symmetric weights.** Weights are `sin((1-t)θ)/sin θ` and `sin(tθ)/sin θ`, instead of `cos(tθ) - dot·s2` for the
  first one. They are mathematically equal and exact at `t = 0` and `t = 1`. Results may differ from today by rounding
  only (about 1e-15).
- **Normalised linear interpolation when `|dot| > 1 - 1e-9`** (4-vector angle below about 4.5e-5 rad). There, lerp and
  slerp differ by less than double precision, so the result is continuous across the threshold.
- **Norms are always computed**, ignoring the cached `normalized` flag, so the array and `Quaternion` overloads run the
  same arithmetic and give the same values.
- **`result.normalized` is set to `false`**, as `product` and `inverse` do. Today a stale flag is kept.
- **Array overloads throw `IllegalArgumentException`** for a negative offset or fewer than 4 values after it, as the rest
  of the class does for wrong array lengths. `t` is a `double` in both. The `float[]` overload computes in `double` and
  rounds only when storing.
- **Unchanged edge cases:** a `NaN` `t` is still not rejected (R7), and a zero quaternion still gives `NaN` values.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). After `slerp`, the values of `q1` and `q2` are bit-for-bit the same as before, for normalised and non-normalised arguments." | unit test `QuaternionTest#slerp_whenAnyArguments_doesNotModifyThem` | Task 1 | text |
| 2 | "AC2 (R2). Repeated calls allocate no memory, also when the dot product is negative." | unit tests `slerp_whenCalledRepeatedly_allocatesNoMemory`, `slerp_whenArraysCalledRepeatedly_allocatesNoMemory` (per-thread allocated bytes) | Task 1, Task 2 | text |
| 3 | "AC3 (R3). Using `q1` or `q2` as `result` gives the same values as using a third instance." | unit tests `slerp_whenResultIsAnArgument_returnsSameValues`, `slerp_whenResultArrayIsAnArgument_returnsSameValues` | Task 1, Task 2 | text |
| 4 | "AC4 (R4). For quaternions that differ by an angle from 1e-12 to 1e-3 radians, the result has norm 1 within 1e-12 and is between both." | unit test `slerp_whenCloseQuaternions_returnsUnitQuaternionBetweenBoth` | Task 1 | text |
| 5 | "AC5 (R5). `slerp(q, -q, t)` represents the same rotation as `q` for several `t`." | unit test `slerp_whenOppositeQuaternions_returnsSameRotation` | Task 1 | text |
| 6 | "AC6 (R6). The array overloads give the same values as the `Quaternion` one." | unit tests `slerp_whenDoubleArrays_returnsSameValuesAsQuaternions`, `slerp_whenFloatArrays_returnsSameValuesAsQuaternions` | Task 2 | text |
| 7 | "AC7 (R7). Existing tests pass unchanged, except those that rely on the arguments being normalised by the call (list them in the pull request)." | full unit suite with `slerp_whenValid_returnsInterpolatedQuaternion` not edited | Task 1, Task 2 | text |
| 8 | "AC-DOC. The changelog describes the change of behaviour of R1." | `/iru-update-docs` and the Antora build | Task 3 | none |

## Current code state

- **`src/main/java/com/irurueta/geometry/Quaternion.java`**: private `double` fields `a, b, c, d` (scalar first) and a
  `normalized` flag. `slerp(q1, q2, t, result)` (static, line 2376) has the whole algorithm. `slerp(q, t, result)` and both
  `slerpAndReturnNew` delegate to it. No other main class calls it.
- **Problems**: `q1.normalize()`/`q2.normalize()` on the arguments; `new Quaternion(-q2.a, ...)` when `dot < 0`; only
  `|dot| >= 1` is guarded.
- **Tests**: `src/test/java/com/irurueta/geometry/QuaternionTest.java`, `slerp_whenValid_returnsInterpolatedQuaternion`
  (line 2375). It uses unit quaternions from Euler angles, so it does not rely on the in-place normalisation.
- **Docs**: `docs/modules/ROOT/pages/rotations.adoc`, section `#interpolation` (lines 273-308), documents the in-place
  normalisation, the `|cos θ| >= 1` guard and the loss of accuracy for close quaternions.
- **Dependencies checked**: irurueta-algebra, -numerical, -statistics and -sorting have no quaternion or spherical
  interpolation. Nothing to reuse and nothing to report.
- **No `module-info.java`**, so tests can use `com.sun.management.ThreadMXBean`. No test measures allocations yet.
- **Precedent**: `.archive/implementation_plan_149.md`.
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them by hand.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: no `m` prefixes, members ordered by visibility (private helpers after every public method),
  `final var`, package-private tests named `method_whenCondition_expectedResult`, private test helpers, no `volatile`.
- Do not change existing public signatures or edit `slerp_whenValid_returnsInterpolatedQuaternion`.
- Share the arithmetic through private static helpers on primitives. `Quaternion` is already in `cpd-exclusions.txt`, so
  CPD will not report duplication inside the class: keep it small by hand.
- Run tests through the `iru-gate-runner` agent, for example
  `Agent({description: "Run Quaternion tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"QuaternionTest\"}) and report a compact summary"})`.
- Check private Javadoc with `mvn javadoc:javadoc -Dshow=private`.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Interpolation

Parallelizable: no — both tasks edit `Quaternion.java` and `QuaternionTest.java`, and Task 2 uses the helpers of Task 1

- [x] **Task 1. Rewrite `Quaternion.slerp` without side effects, allocations or precision loss** _(java)_ — `Quaternion.java`; 7 tests added in `QuaternionTest` (AC1-AC5 and regression of the previous formula); slerp methods and helpers 100% line and branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues; full suite 9424 tests pass.
  - [x] Task 1.1. Add the private constant `SLERP_LINEAR_THRESHOLD = 1.0 - 1e-9` with Javadoc explaining the choice, and
    private static helpers on primitives, for example:

    ```java
    private static double norm(double a, double b, double c, double d)
    // angle between both quaternions taking the shortest path, or 0.0 if so close that lerp must be used
    private static double slerpAngle(double dot)          // |dot| > threshold ? 0.0 : Math.acos(Math.abs(dot))
    private static double slerpWeight(double t, double theta) // theta == 0.0 ? t : sin(t * theta) / sin(theta)
    ```
  - [x] Task 1.2. Rewrite the static `slerp(q1, q2, t, result)`: validate `t` as today; read the 8 components into locals;
    compute both norms and `dot / (norm1 * norm2)`; weights `s1 = slerpWeight(1 - t, theta) / norm1` and
    `s2 = ±slerpWeight(t, theta) / norm2`, negative when `dot < 0`; combine into locals; divide by the norm of the
    combination only in the linear case; and only then write `result` (safe when `result` is `q1` or `q2`), with
    `result.normalized = false`. Create no objects.
  - [x] Task 1.3. Update the Javadoc of the four existing methods: arguments are not modified and do not need to be unit,
    `result` can be one of them, the shortest path is taken, close quaternions use normalised linear interpolation, and
    several threads can share the arguments if each one uses its own `result`.
  - [x] Task 1.4. Add the tests of AC1 to AC5 to `QuaternionTest`:
    - AC1: compare `Double.doubleToRawLongBits` of the components and `isNormalized()`, before and after, for unit and
      non-unit arguments, positive and negative dot products, and the instance overloads.
    - AC2: warm up, then measure many calls with `com.sun.management.ThreadMXBean.getCurrentThreadAllocatedBytes()`, for
      positive and negative dot products and for close quaternions. Use `assumeTrue` when the JVM does not support it, and
      require less than one byte per call, so that unrelated allocations of the JVM do not break the test.
    - AC3: `result == q1`, `result == q2` and `q1 == q2 == result`, exactly equal to a third instance.
    - AC4: angles 1e-12, 1e-11 ... 1e-3 and both sides of the threshold; norm within 1e-12; angles to both ends add up to
      the total (computed with `atan2` or the chord, not `acos`); and continuity in `t`.
    - AC5: `slerp(q, -q, t)` equals `q` or `-q` within 1e-12 for several `t`.
    - Regression of R1: for unit arguments, equal to the previous formula (written in a private test helper) within 1e-12.
- [x] **Task 2. Add the overloads on `double[]` and `float[]` arrays with offsets** _(java)_ — `Quaternion.java`; 6 tests added in `QuaternionTest` (AC2, AC3, AC6 and invalid arguments); array overloads and `checkRange` 100% line and branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues; full suite 9424 tests pass.
  - [x] Task 2.1. Add, next to the static `slerp`:

    ```java
    public static void slerp(double[] q1, int offset1, double[] q2, int offset2, double t,
                             double[] result, int resultOffset)
    public static void slerp(float[] q1, int offset1, float[] q2, int offset2, double t,
                             float[] result, int resultOffset)
    ```

    Same helpers and order of operations as Task 1. Read everything before writing, so that the three arrays can be the
    same one and the ranges can overlap.
  - [x] Task 2.2. Validate `t` and each range (`offset < 0 || offset > length - N_PARAMS`, which cannot overflow) before
    writing anything, with `IllegalArgumentException`.
  - [x] Task 2.3. Javadoc: component order `(a, b, c, d)`, scalar first as in `Quaternion.values`, with a note that glTF and
    other formats store the scalar last; sharing of arrays; exceptions.
  - [x] Task 2.4. Add tests to `QuaternionTest`: AC6 for `double[]` (exactly equal to the `Quaternion` overload) and
    `float[]` (equal to the `double` result rounded to `float`), with non-zero offsets, unit and non-unit values, negative
    dot products and close quaternions; values outside the result range untouched; result stored in the array of the
    keyframes and in overlapping ranges; no allocations; invalid `t` and offsets throw and leave `result` unmodified.

### Group 2 — Documentation

Parallelizable: yes (single task)

- [x] **Task 3. Document the change (AC-DOC)** — `CHANGELOG.md`, `rotations.adoc`, `whats-new.adoc`, `quaternion-slerp.svg`; Antora and Pagefind build with no errors or warnings; no tests or coverage (documentation only).
  - [x] Task 3.1. `CHANGELOG.md`, `[Unreleased]`: under `Changed`, `slerp` no longer normalises its arguments, so code that
    relied on it must call `normalize()` itself; under `Added`, the array overloads; under `Fixed`, no allocations and the
    precision for close quaternions. Reference #151.
  - [x] Task 3.2. Run `/iru-update-docs` (target: antora) for `docs/modules/ROOT/pages/rotations.adoc` (section
    `#interpolation`: guards, accuracy paragraph, array overloads) and `docs/modules/ROOT/pages/whats-new.adoc`
    (Unreleased), and build the site. Do not commit changes to `docs/package-lock.json`.
