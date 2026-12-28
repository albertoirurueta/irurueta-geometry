# Implementation plan: getters for the keyframes of a `KeyframeTrack` (#173)

## Task summary

`KeyframeTrack` only exposes its type, number of keyframes and first and last times. Goal: getters for its mode, times,
packed values, tangents (Hermite) and control points (Bézier), so that callers such as `irurueta-geometry-io` can read back
what a track holds without keeping a second copy.

Source: GitHub issue #173
Base branch: develop
Evidence: text; target: pr

Choices made on the user's behalf (challenge them in review):
- **Tangents and control points are null in the other modes (R2)**, rather than throwing. `TriangleMesh3D` already does this
  for optional arrays (`getNormals`, `getTriangleGroups`: "or `null` when not available").
- **Getters return copies (R3)**, as in `TriangleMesh3D`, rather than writing into arrays of the caller. Overloads that write
  into given arrays can be added later without breaking anything.
- **The mode is a new top-level enum, `KeyframeTrackMode`** (`STEP`, `LINEAR`, `HERMITE`, `BEZIER`), as every other public
  enum of the library is top-level.
- **Values are only returned packed**, in the component order of the `KeyframeType`, not as a `List<T>`: the issue asks for
  "the packed values".

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2). For each mode, the getters return the keyframes given at creation, for a type without rotation." | unit tests `KeyframeTrackTest` (Tasks 1.5, 1.6) | Task 1 | text |
| 2 | "AC2 (R4). For a rotation track with consecutive keyframes of negative dot product, the getters return the aligned signs, and a track created from the returned arrays evaluates to the same values." | unit test `KeyframeTrackTest` (Task 1.7) | Task 1 | text |
| 3 | "AC3 (R3). Changing a returned array does not change the track." | unit test `KeyframeTrackTest` (Task 1.8) | Task 1 | text |
| 4 | "AC-DOC. Javadoc and changelog." | Javadoc build with `-Dshow=private` (Task 1.9); `/iru-update-docs` and the Antora build (Task 2) | Task 1, Task 2 | none |

## Current code state

- **`src/main/java/com/irurueta/geometry/KeyframeTrack.java`**:
  - Fields: `type`, `times`, `values` (signs already aligned) and `interpolator`. The private constructor receives them
    from `createStep`, `createLinear`, `createHermite` and `createBezier`, which are the only callers.
  - `createHermite` (`in`, `out`) and `createBezier` (`startTimes`, `startValues`, `endTimes`, `endValues`) copy their
    arrays, align their signs with `alignSigns`, and give them to the interpolator. The track does not keep them.
  - Control times are either one per segment or one per segment and component, and are stored as given: the interpolator
    clamps them to their segment when evaluating.
  - With a single keyframe, a Bézier track has empty control arrays.
  - The mode is not stored.
- **`irurueta-numerical` 1.9.0-SNAPSHOT** (checked in its sources): the keyframe interpolators have no public getters for
  their arrays, and the `double[]` constructors keep the given arrays without copying them. If the track keeps references to
  the same arrays, keyframes are still held only once.
- **Quality rules**: `ParameterNumber` allows 14 parameters; methods are ordered by visibility.
- **`src/test/java/com/irurueta/geometry/KeyframeTrackTest.java`**: `fixtures()` has keyframes of every type; helpers
  `track(mode, fixture)`, `quaternionTrack(...)`, `aligned(fixture)`, `perturbation`, `controlValues`, `time`,
  `sampleTimes` and `negate`; and a private enum `Mode` with the four modes.
- **Docs**: `docs/modules/ROOT/pages/interpolation.adoc` (class table, "Keyframe tracks", "Sign alignment", "Key classes"),
  `whats-new.adoc` and `CHANGELOG.md`.
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: members ordered by visibility, `final var`, tests named `method_whenCondition_expectedResult`, private
  test helpers, Javadoc on every member.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Code

Parallelizable: yes (single task)

- [x] **Task 1. Add the mode and the getters of the keyframes** _(java)_ — implemented (`KeyframeTrack.java`, `KeyframeTrackMode.java`, `KeyframeTrackTest.java`), tests added. Validated: KeyframeTrackTest 307 run, 0 failures, 3 skipped; full suite 10094 run, 0 failures, 3 skipped; KeyframeTrack 100% line and branch, KeyframeTrackMode 100% line (no branches); no new Checkstyle/PMD/CPD/SpotBugs issues; Javadoc (`-Dshow=private`) passes.
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/KeyframeTrackMode.java`, a public enum with the license header
    and Javadoc: `STEP`, `LINEAR`, `HERMITE`, `BEZIER`, each described as in the Javadoc of `KeyframeTrack`.
  - [x] Task 1.2. In `KeyframeTrack`, add the final fields `mode`, `inTangents`, `outTangents`, `startControlTimes`,
    `startControlValues`, `endControlTimes` and `endControlValues` (null in the modes that do not have them). Extend the
    private constructor and pass, from each `create…` method, **the same array instances** given to the interpolator, after
    `alignSigns`. Do not clone them again.
  - [x] Task 1.3. Add the public getters after `getLastTime()`:

    ```java
    public KeyframeTrackMode getMode()
    public double[] getTimes()
    public double[] getValues()
    public double[] getInTangents()          // null unless HERMITE
    public double[] getOutTangents()         // null unless HERMITE
    public double[] getStartControlTimes()   // null unless BEZIER
    public double[] getStartControlValues()  // null unless BEZIER
    public double[] getEndControlTimes()     // null unless BEZIER
    public double[] getEndControlValues()    // null unless BEZIER
    ```

    Each array getter returns a copy. Use a private static helper `copyOrNull(double[])` for the optional ones, placed with
    the other private methods.
  - [x] Task 1.4. Javadoc. In each getter: it returns a copy, its layout (component order of the `KeyframeType`, one
    keyframe or segment after another), and when it is null. In the getters of values, tangents and control values:
    rotations are returned with their signs aligned, that is, as they are evaluated and not necessarily as they were given.
    In `getValues`: quaternions are not normalized. In the getters of control times: shared (one per segment) or per
    component, as given, and not clamped to their segment. In the class Javadoc: a track created with the arrays returned by
    the getters gives the same values.
  - [x] Task 1.5. In `KeyframeTrackTest`, replace the private enum `Mode` by `KeyframeTrackMode`. Add
    `getters_whenTypeHasNoRotation_returnKeyframesGivenAtCreation(KeyframeTrackMode mode)`, parameterized with every mode,
    for `vector(2)`: exact equality of mode, times, values and the arrays of that mode, and null for the arrays of the other
    modes. Include keyframes with a negative dot product, which must not be negated in a type without rotation.
  - [x] Task 1.6. Add `getStartControlTimes_whenTimesAreGivenPerComponent_returnsThem` (start and end times per component,
    including one outside its segment, returned as given) and
    `getStartControlValues_whenSingleKeyframe_returnsEmptyArray` (the four control arrays are empty, not null).
  - [x] Task 1.7. Add `getters_whenConsecutiveRotationsHaveNegativeDotProduct_returnAlignedSigns(KeyframeTrackMode mode)`,
    parameterized with every mode, for `QUATERNION` and `METRIC_TRANSFORMATION_3D` (whose rotation is not at position 0),
    with the second of three keyframes negated. Check the exact expected arrays (values, both tangents, start control values
    of the segment starting at the negated keyframe and end control values of the one ending at it, with control times
    unchanged). Then create a second track from the returned arrays and check that its getters return the same arrays and
    that both give exactly the same results at `sampleTimes()`.
  - [x] Task 1.8. Add `getters_whenReturnedArrayIsModified_doNotChangeTrack(KeyframeTrackMode mode)`: fill every returned
    array with another value, then check that the getters return the original values and that an evaluator created before and
    one created after give the original results.
  - [x] Task 1.9. Run `KeyframeTrackTest`, then the full unit suite, coverage of `KeyframeTrack` and `KeyframeTrackMode`, and
    the quality gates (Checkstyle, PMD, CPD, SpotBugs, Javadoc with `-Dshow=private`) through the `iru-gate-runner` agent,
    for example `Agent({description: "Run keyframe tests", subagent_type: "iru-gate-runner", prompt: "Invoke
    Skill({skill: \"iru-java-test\", args: \"KeyframeTrackTest\"}) and report a compact summary"})`.

### Group 2 — Documentation

Parallelizable: yes (single task)

- [x] **Task 2. Document the getters (AC-DOC)**
  - [x] Task 2.1. `CHANGELOG.md`, `[Unreleased]`, `Added`: the getters of `KeyframeTrack` and `KeyframeTrackMode`, null in
    the modes without those arrays, copies, and rotations with aligned signs. Reference #173.
  - [x] Task 2.2. Run `/iru-update-docs` (target: antora) for `docs/modules/ROOT/pages/interpolation.adoc` and
    `whats-new.adoc`: describe the getters in "Keyframe tracks", say in "Sign alignment" that they return the aligned signs,
    add `KeyframeTrackMode` to the class table and to "Key classes", and add an Unreleased entry to `whats-new.adoc`
    referencing #173.
  - [x] Task 2.3. Build the site without errors or warnings. Do not commit changes to `docs/package-lock.json`.
  - Done: `CHANGELOG.md`, `interpolation.adoc`, `whats-new.adoc`. Antora build (`--log-failure-level=warn`) and Pagefind index without errors or warnings; `docs/package-lock.json` unchanged by the build.