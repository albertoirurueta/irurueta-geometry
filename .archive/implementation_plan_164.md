# Implementation plan: use `SlerpKeyframeInterpolator` for the rotations of linear keyframe tracks (#164)

## Task summary

A linear `KeyframeTrack` interpolates all the components linearly and then overwrites the four of the rotation with
`Quaternion.slerp`, so part of the work is thrown away. `irurueta-numerical` 1.9.0-SNAPSHOT now has
`SlerpKeyframeInterpolator`, which does both things in one evaluation. Goal: use it in linear tracks whose type has a
rotation, without changing behaviour.

Source: GitHub issue #164
Base branch: develop
Evidence: text; target: pr

Choices made on the user's behalf (challenge them in review):
- **The `linear` flag is removed and the normalisation stays common to all modes.** Linear rotations are already unit when
  they reach it, so it only repeats a cheap division (differences are rounding). Skipping it would need the flag back.
- **`interpolateRotation` is renamed `normalizeRotation`** (it is private), because it no longer interpolates.
- **No test tolerance is loosened**: the linear tests of `KeyframeTrackTest` already compare with a tolerance.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2). Linear tracks with a rotation use `SlerpKeyframeInterpolator`, and `KeyframeTrack` no longer calls `Quaternion.slerp`." | unit test `KeyframeTrackTest` (Task 1.4) and `grep -n "Quaternion.slerp" KeyframeTrack.java` without results | Task 1 | text |
| 2 | "AC2 (R3). The existing tests of `KeyframeTrackTest` pass (with a tolerance where results were compared exactly with `GeometryInterpolator`), including `q` followed by `-q`, allocation and thread tests." | unit tests `KeyframeTrackTest`, full unit suite | Task 1 | text |
| 3 | "AC-DOC. The changelog mentions the change; the interpolation page is updated if it describes how linear rotations are computed." | `/iru-update-docs` and the Antora build | Task 2 | none |

## Current code state

- **`src/main/java/com/irurueta/geometry/KeyframeTrack.java`**:
  - `createLinear` aligns signs, creates a `LinearKeyframeInterpolator` and passes `linear = true` to the private
    constructor. `createStep`, `createHermite` and `createBezier` pass `false`.
  - `interpolateRotation(time, segment, buffer)`, called by `Evaluator.evaluate`, has a slerp branch, which is the only user
    of `linear` and of its `time` parameter. The rest normalises the rotation, and uses the keyframe starting the segment
    when the norm is zero or not finite; step and cubic modes need it.
  - `times` and `values` are still needed: getters, and the keyframe used when a rotation cannot be normalised.
- **`KeyframeType`**: `getRotationPosition()` (package-private, -1 without rotation), `getNumberOfComponents()`, and `check`,
  which already rejects quaternions whose norm is zero or not finite, before the interpolator is created.
- **`com.irurueta.numerical.interpolation.SlerpKeyframeInterpolator`**, constructor
  `(double[] x, double[] values, int components, int quaternionPosition)`: holds the end values out of range, accepts one
  keyframe, normalises every quaternion it writes, takes the shortest path, is immutable and creates no objects when
  evaluated. The order of the four components does not matter. It gets the angle with `atan2`, without the threshold that
  `Quaternion.slerp` has for very close quaternions.
- **Dependency**: irurueta-numerical#82 is merged and its snapshot was published on 2026-12-26 (build 8). `pom.xml` already
  declares 1.9.0-SNAPSHOT. The copy installed in `~/.m2` has the class too.
- **`src/test/java/com/irurueta/geometry/KeyframeTrackTest.java`**: `evaluate_whenLinearTrack_givesInterpolationOfSegment`
  compares with `GeometryInterpolator` for every type, with tolerance. There are tests for `q` and `-q`, one keyframe, out of
  range, allocations and threads.
- **Docs**: `interpolation.adoc` (`#modes`, "Linear") gives only the linear formula, and its "Related pages" link says that
  `rotations.adoc#interpolation` has "the formula and guards used for rotations". Those guards (`acos`, normalised linear
  interpolation of close quaternions) are the ones of `Quaternion.slerp`, still used by `GeometryInterpolator` but no longer
  by tracks.
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: members ordered by visibility, `final var`, tests named `method_whenCondition_expectedResult`, private
  test helpers, no `volatile`.
- Evaluation creates no objects.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Code

Parallelizable: yes (single task)

- [x] **Task 1. Use `SlerpKeyframeInterpolator` in linear tracks with a rotation** _(java)_
  - [x] Task 1.1. In `KeyframeTrack.createLinear`, choose the interpolator by the type:

    ```java
    final var components = type.getNumberOfComponents();
    final var position = type.getRotationPosition();
    final KeyframeInterpolator interpolator = position >= 0
            ? new SlerpKeyframeInterpolator(times, values, components, position)
            : new LinearKeyframeInterpolator(times, values, components);
    ```

    Keep `alignSigns` before it: the interpolator does not align signs between segments.
  - [x] Task 1.2. Remove the `linear` field, its constructor parameter and Javadoc, and the argument in the four factories.
  - [x] Task 1.3. Rename `interpolateRotation` to `normalizeRotation(int segment, double[] buffer)`: remove the slerp branch
    and the `time` parameter, keep the rest, and update its Javadoc and the call in `Evaluator.evaluate`.
  - [x] Task 1.4. In `KeyframeTrackTest`, add `evaluate_whenLinearTrackHasRotation_givesSameResultsAsSlerpInterpolator`: for a
    `METRIC_TRANSFORMATION_3D` track (components before and after the rotation) with sign-aligned packed values, the
    result at each keyframe, between them and out of range equals the one of a `SlerpKeyframeInterpolator` over the same
    arrays, with `ROTATION_ERROR`. Include a segment between very close rotations (angle about 1e-6) and check there that
    the rotation at a fraction `s` has turned `s` times the angle.
  - [x] Task 1.5. Run `KeyframeTrackTest` and then the full unit suite and the quality gates (Checkstyle, PMD, CPD, SpotBugs,
    Javadoc) through the `iru-gate-runner` agent, for example
    `Agent({description: "Run KeyframeTrack tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"KeyframeTrackTest\"}) and report a compact summary"})`.
    If an existing test fails, find the cause before touching its tolerance.

  Task 1 tests in `KeyframeTrackTest` (284 run, 0 failures, 3 skipped; `KeyframeTrack` 100% line and branch coverage). `mvn clean verify`: 9969 tests, 0 failures, 3 skipped; 0 Checkstyle, PMD, CPD, SpotBugs and Javadoc issues. A first run had one intermittent failure in `LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest.estimate_whenResultNotRefined_returnsEstimatedPinholeCamera` (unseeded random data, unrelated; passed 3 reruns and the second full run).

### Group 2 — Documentation

Parallelizable: yes (single task)

- [x] **Task 2. Document the change (AC-DOC)**
  - [x] Task 2.1. `CHANGELOG.md`, `[Unreleased]`, `Changed`: linear keyframe tracks interpolate rotations with
    `SlerpKeyframeInterpolator` of `irurueta-numerical`, in one evaluation; results only differ by rounding. Reference #164.
  - [x] Task 2.2. Run `/iru-update-docs` (target: antora) for `docs/modules/ROOT/pages/interpolation.adoc` and
    `whats-new.adoc`: in "Linear", say that the rotation is given by `SlerpKeyframeInterpolator`, with its formula, and that
    the angle is computed with an arctangent, accurate for close rotations; correct the description of the link in
    "Related pages"; add an Unreleased entry to `whats-new.adoc` referencing #164.
  - [x] Task 2.3. Build the site without errors or warnings. Do not commit changes to `docs/package-lock.json`.

  Task 2: `CHANGELOG.md`, `interpolation.adoc` and `whats-new.adoc` updated; formula checked against the 1.9.0-SNAPSHOT sources of `SlerpKeyframeInterpolator`. Antora build with no errors or warnings. No tests or coverage apply (documentation only). `docs/package-lock.json` unchanged by this task.
