# Implementation plan: reject keyframes, tangents and control points that are not finite (#174)

## Task summary

`KeyframeTrack` accepts `NaN` and infinite values in vector tracks, and in the tangents and control points of every type.
They give `NaN` results at evaluation, far from where the wrong data came in. Goal: throw `IllegalArgumentException` when
the track is created.

Source: GitHub issue #174
Base branch: develop
Evidence: text; target: pr

Choices made on the user's behalf (challenge them in review):
- **No factory for unrestricted vectors (R3).** The issue only asks for one "if unrestricted vectors are wanted for some
  use", and no such use is known. The strict check is the default, and a factory can be added later without breaking anything.
- **The change of behaviour is acceptable in 1.7.0.** `KeyframeTrack` and `KeyframeType` are new in 1.7.0, which is not
  released, so no released API changes.
- **All tangents and control points are checked**, including the first incoming tangent and the last outgoing one, which no
  segment uses: R2 makes no exception, and it is the simplest rule to document.
- **Finite values that overflow are out of scope**: huge finite components can still overflow during an evaluation, or when
  written into a `float[]`.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). `step`, `linear`, `hermite` and `bezier` with a `NaN` or infinite vector value throw `IllegalArgumentException`." | unit test `KeyframeTrackTest` (Task 1.3) | Task 1 | text |
| 2 | "AC2 (R2). The same for a tangent or a control point that is not finite, for vector and rotation types." | unit test `KeyframeTrackTest` (Task 1.4) | Task 1 | text |
| 3 | "AC3. Existing tests pass; any that relied on values that are not finite is listed in the pull request." | full unit suite; pull request description (`KeyframeTypeTest.read_whenVectors_storesComponents`, Task 1.5) | Task 1 | text |
| 4 | "AC-DOC. Javadoc of `KeyframeTrack` and `KeyframeType`, and changelog." | Javadoc build with `-Dshow=private` (Task 1), `/iru-update-docs` and the Antora build (Task 2) | Task 1, Task 2 | none |

## Current code state

- **`src/main/java/com/irurueta/geometry/KeyframeType.java`**:
  - `check(double[], int)` requires finite components and a valid quaternion norm. `DistortionType` and
    `DistortedCameraType` extend it with `super.check`.
  - `VectorType` and `FloatVectorType` override it with an empty method ("components of vectors are not restricted").
  - `read` of the vector types only checks null and length; `check` is a separate call.
- **`src/main/java/com/irurueta/geometry/KeyframeTrack.java`**:
  - Values always go through `type.check`: in `pack` (lists) and in `copyValues` (packed arrays).
  - `copy(array, expected)` checks null and length. It is used by `copyValues`, by `createHermite` (both tangents) and by
    `createBezier` (times and values of both control points), which do not check that components are finite.
  - The interpolators of `irurueta-numerical` only document a finite check for the times of the keyframes, which already
    works. The checks of this issue belong here.
- **Tests**: `KeyframeTrackTest` has `assertInvalid`, the `factories_when…_throwsIllegalArgumentException` tests and
  fixtures of every type. `KeyframeTypeTest.read_whenVectors_storesComponents` reads a vector with a `NaN`: it does not call
  `check`, so it keeps passing, but it shows a value that tracks no longer accept.
- **Docs**: `docs/modules/ROOT/pages/interpolation.adoc` says that tangents and control points "are not checked to be
  finite" (end of "Modes") and that "vector types accept any value" ("Errors").
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: members ordered by visibility, `final var`, tests named `method_whenCondition_expectedResult`, private
  test helpers.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Code

Parallelizable: yes (single task)

- [x] **Task 1. Reject components that are not finite when a track is created** _(java)_ — implemented in `KeyframeType`, `KeyframeTrack`; tests in `KeyframeTrackTest`, `KeyframeTypeTest` (full suite: 10080 run, 0 failures, 0 errors, 3 skipped; `KeyframeTrack` and `KeyframeType` 100% line and branch coverage), no Checkstyle/PMD/CPD/SpotBugs violations, Javadoc with `-Dshow=private` passes, license headers compliant. AC3, to list in the PR: besides `KeyframeTypeTest.read_whenVectors_storesComponents`, `KeyframeTrackTest.evaluate_whenCubicRotationCannotBeNormalized_givesFirstKeyframe` passed `NaN` and infinite tangents and now uses huge finite ones.
  - [x] Task 1.1. In `KeyframeType`, remove the `check` overrides of `VectorType` and `FloatVectorType`, so that they use the
    inherited one. In the Javadoc of `vector(int)` and `floatVector(int)`, say that vectors with components that are not
    finite are not valid as keyframes.
  - [x] Task 1.2. In `KeyframeTrack`, add a private `copyFinite` and use it for both tangents in `createHermite`, and for the
    times and values of both control points in `createBezier`. `copyValues` keeps using `copy`, since `type.check` already
    checks its components:

    ```java
    private static double[] copyFinite(final double[] array, final long expected) {
        final var result = copy(array, expected);
        for (final var value : result) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("tangents and control points must be finite");
            }
        }
        return result;
    }
    ```

    Update the Javadoc: the class (values, tangents and control points must be finite), the `@param` of tangents and control
    points and the `@throws` of both `hermite` and both `bezier`, and the `@throws` of `createHermite` and `createBezier`.
  - [x] Task 1.3. In `KeyframeTrackTest`, add
    `factories_whenVectorValueIsNotFinite_throwsIllegalArgumentException(double value)`, parameterized with `NaN` and both
    infinities: the four factories, with lists and packed values, for `vector(2)` and `floatVector(2)`, with the wrong
    component in the last keyframe.
  - [x] Task 1.4. In `KeyframeTrackTest`, add `hermite_whenTangentIsNotFinite_throwsIllegalArgumentException` and
    `bezier_whenControlPointIsNotFinite_throwsIllegalArgumentException`, parameterized with the same values, for
    `vector(2)`, `QUATERNION` and `METRIC_TRANSFORMATION_3D`. Set each position of each array in turn (in and out tangents;
    times and values of the start and end control points, with times shared and per component), and check first that the
    track is created with the finite arrays, so that the exception can only come from the wrong component.
  - [x] Task 1.5. In `KeyframeTypeTest.read_whenVectors_storesComponents`, replace the `NaN` by a finite value.
  - [x] Task 1.6. Run `KeyframeTrackTest` and `KeyframeTypeTest`, then the full unit suite and the quality gates (Checkstyle,
    PMD, CPD, SpotBugs, Javadoc with `-Dshow=private`) through the `iru-gate-runner` agent, for example
    `Agent({description: "Run keyframe tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"KeyframeTrackTest,KeyframeTypeTest\"}) and report a compact summary"})`.

### Group 2 — Documentation

Parallelizable: yes (single task)

- [x] **Task 2. Document the change (AC-DOC)** — `CHANGELOG.md`, `interpolation.adoc` and `whats-new.adoc` updated; no tests or coverage (documentation only); Antora and Pagefind build without errors or warnings.
  - [x] Task 2.1. `CHANGELOG.md`, `[Unreleased]`, `Changed`: `KeyframeTrack` rejects vector values, tangents and control points
    that are not finite when a track is created. Reference #174.
  - [x] Task 2.2. Run `/iru-update-docs` (target: antora) for `docs/modules/ROOT/pages/interpolation.adoc` and
    `whats-new.adoc`: replace the paragraph saying that tangents and control points are not checked, correct the "Errors"
    list (remove "vector types accept any value", add tangents and control points), and add an Unreleased entry to
    `whats-new.adoc` referencing #174.
  - [x] Task 2.3. Build the site without errors or warnings. Do not commit changes to `docs/package-lock.json`.
