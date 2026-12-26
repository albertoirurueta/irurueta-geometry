# Implementation Plan

## Task summary

`PinholeCamera` caches its intrinsic parameters K, rotation R and center C. Several setters write the camera matrix
without updating or clearing the cached values that depend on it, so getters return outdated values. Goal: after any
setter, each cached value either matches the matrix (up to scale and sign) or is reported as not available. Public
signatures do not change.

Choices made:

- **Clear outdated values, do not recompute them.** The issue allows both. Clearing costs nothing in setters that are
  usually called in sequence, and is what `setInternalMatrix` already does. Consequence: `getCameraCenter()` after
  `setCameraRotation` throws `NotAvailableException` until `decompose()` is called, instead of returning a wrong center.
- **Each setter clears only what it changes** (see the table in "Current code state"). `setImageOfWorldOrigin` only
  changes the fourth column, so K and R are kept.
- **`rotate` stores a new rotation instead of modifying the cached one in place.** Otherwise a rotation instance shared
  by two cameras is modified, and the cached rotation of the other camera no longer matches its matrix.
- **`pointAt` and `decompose` assign the center only once it is computed**, so a failure never leaves the default point
  (the origin) as an available center.
- **`matchesParameters` is kept**, returning false when a cached value is missing. `GeometryInterpolator` still needs the
  check because the instances returned by getters can be modified by the caller. Its Javadoc is corrected.

Source: GitHub issue #158
Base branch: develop
Evidence: none

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1. For each setter, the available cached values equal those of a decomposed copy of the matrix." | unit tests in `PinholeCameraTest`, one per setter, with positive and negative matrix sign | Task 1, Task 2 | text |
| 2 | "AC2. Existing tests pass." | full build `mvn clean install`, without editing existing tests | Task 2.7 | text |
| 3 | "AC-DOC. The changelog describes the fix." | review of `CHANGELOG.md`; `/iru-update-docs` | Task 3 | none |
| 4 | "R2. Public signatures do not change." | review of the diff | Task 1 | none |

## Current code state

- `src/main/java/com/irurueta/geometry/PinholeCamera.java`: fields `internalMatrix`, `intrinsicParameters`,
  `cameraRotation`, `cameraCenter` (null means not available). `setInternalMatrix` clears the three cached values.

| Setter | Part of the matrix written | Today | Must clear |
|---|---|---|---|
| `setCameraRotation`, `rotate` | left 3x3 block | center outdated | center |
| `setIntrinsicParameters` | left 3x3 block | center outdated | center |
| `setIntrinsicParametersAndRotation` | left 3x3 block | center outdated | center |
| `pointAt` | left 3x3 block and fourth column | correct, center kept | nothing (center must stay available) |
| `setCameraCenter` | fourth column | correct | nothing |
| `setImageOfWorldOrigin` | fourth column | center outdated | center |
| `setXAxisVanishingPoint`, `setYAxisVanishingPoint`, `setZAxisVanishingPoint` | one of the first three columns | all outdated | K, R and center |
| `setHorizontalAxisPlane`, `setVerticalAxisPlane`, `setPrincipalPlane` | one row | all outdated | K, R and center |
| `setIntrinsicAndExtrinsicParameters` (both) | all | composed of the setters above | follows from them |

- `pointAt` reads the field `cameraCenter` after calling `setCameraRotation`: it must use a local variable once that
  setter clears the field, or it throws `NullPointerException`.
- `fixSignForRotation` needs the previous intrinsic parameters: K must not be cleared before it is called.
- `normalize()` and `fixCameraSign()` only scale the matrix, so cached values stay valid.
- `matchesParameters` (package-private) dereferences `camera.intrinsicParameters` and `camera.cameraCenter`. The existing
  test `matchesParameters_whenMatrixWasModified_returnsFalse` calls it after `setXAxisVanishingPoint`, so it must
  return false, not fail, when they are null.
- `GeometryInterpolator.toDecomposed` already decomposes a copy when any cached value is missing.
- No other class of `src/main/java` reads the center after calling an affected setter.
- `src/test/java/com/irurueta/geometry/PinholeCameraTest.java`: helpers `fixedCamera()`, `negativeFixedCamera()`,
  `fixedIntrinsic()`, `fixedRotation()`, `fixedCenter()`, `assertSameDecomposition(expected, actual, error)`.
- `docs/modules/ROOT/pages/pinhole-camera.adoc`: line 227 copies the code of `decompose`, and lines 252-255 wrongly say
  that cleared values are recomputed when requested (getters throw `NotAvailableException`).

## Implementation steps

### Group 1 — Fix `PinholeCamera` (Parallelizable: yes)

- [x] **Task 1. Clear the outdated cached values in the setters of `PinholeCamera`** _(java)_ — implemented in `PinholeCamera.java`; no tests added (Task 2). Full suite passes (9940 tests, 3 skipped), `PinholeCamera` coverage 95.4% lines / 87.7% branches, no new Checkstyle/PMD/CPD/SpotBugs issues, Javadoc build passes.
  - [x] Task 1.1. Add `private void clearDecomposition()`, in the `private` band, which sets `intrinsicParameters`,
    `cameraRotation` and `cameraCenter` to null, and use it in `setInternalMatrix` and `decompose` too.
  - [x] Task 1.2. In `setCameraRotation`, `setIntrinsicParameters` and `setIntrinsicParametersAndRotation`, set
    `this.cameraCenter = null` where the left 3x3 block is written (after `fixSignForRotation`).
  - [x] Task 1.3. In `setImageOfWorldOrigin`, set `cameraCenter = null`.
  - [x] Task 1.4. In the three vanishing point setters and the three plane setters, call `clearDecomposition()`.
  - [x] Task 1.5. In `rotate`, replace the in-place `combine` with
    `setCameraRotation(this.cameraRotation.combineAndReturnNew(cameraRotation))`.
  - [x] Task 1.6. In `pointAt`, keep the center in a local variable, and make it available again at the end:
    ```java
    if (!isCameraCenterAvailable()) {
        cameraCenter = computeCameraCenterSVD();
    }
    final var center = cameraCenter;
    // ... setCameraRotation(rotation) clears the center; the last column is written using center ...
    cameraCenter = center;
    ```
    Rename the existing local matrix `center` to avoid the clash.
  - [x] Task 1.7. In `decompose`, assign `cameraCenter = computeCameraCenterSVD()` instead of assigning a default point
    first.
  - [x] Task 1.8. In `matchesParameters`, return false when the intrinsic parameters or the center of the camera are
    null. Correct its Javadoc: setters no longer leave outdated values, but instances returned by getters can be modified
    by the caller.
  - [x] Task 1.9. State in the Javadoc of each setter which cached values become unavailable, and correct the Javadoc of
    `areIntrinsicParametersAvailable`, `isCameraRotationAvailable` and `isCameraCenterAvailable` accordingly.

### Group 2 — Tests (Parallelizable: yes)

- [x] **Task 2. Add tests of the cached values to `PinholeCameraTest`** _(java)_ — 22 tests added to `PinholeCameraTest.java` (17 fail against the old `PinholeCamera`). `mvn clean install` passes (9962 tests, 3 skipped), `PinholeCamera` coverage 95.5% lines / 89.5% branches, no Checkstyle/PMD/CPD/SpotBugs issues, no Javadoc warnings. The helper builds the reference camera with `scaledCopy(camera, 1.0)`.
  - [x] Task 2.1. Add a private helper that receives a camera and which values are expected to be available, checks the
    three availability methods, and compares each available value with that of a decomposed
    `new PinholeCamera(camera.getInternalMatrix())` using `FIXED_ABSOLUTE_ERROR` (or `ABSOLUTE_ERROR` if the center needs
    it).
  - [x] Task 2.2. For a decomposed `fixedCamera()` and `negativeFixedCamera()`, one test per setter with **new** values
    (not the current ones): `setCameraRotation`, `rotate`, `setIntrinsicParameters`, `setIntrinsicParametersAndRotation`
    and `setImageOfWorldOrigin` keep K and R and clear the center, e.g.
    `setCameraRotation_whenDecomposed_clearsCenterAndKeepsOtherValues`.
  - [x] Task 2.3. The six vanishing point and plane setters clear the three values, the getters throw
    `NotAvailableException`, and `decompose()` makes them available again.
  - [x] Task 2.4. `setCameraCenter`, `pointAt` and both `setIntrinsicAndExtrinsicParameters` overloads: the available
    values match the matrix; the center stays available except in the overload that receives the image of the origin.
    `pointAt` is also tested on a camera that was not decomposed.
  - [x] Task 2.5. `rotate` does not modify the rotation instance provided to the camera, and a second camera sharing it
    still matches its own matrix. Cover `MatrixRotation3D`, `Quaternion` and `AxisRotation3D`, and that the class of the
    cached rotation does not change.
  - [x] Task 2.6. `matchesParameters` returns false for a camera whose center is not available.
  - [x] Task 2.7. Check that the new tests of outdated values fail without the changes of Task 1. Then run
    `PinholeCameraTest`, `GeometryInterpolatorTest` and `DistortedPinholeCameraTest` through the `iru-gate-runner` agent,
    and the full `mvn clean install` with its quality gates. Existing tests must not be edited. Afterwards run
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 3 — Documentation (Parallelizable: yes)

- [x] **Task 3. Update the changelog and the documentation** — updated `CHANGELOG.md`, `whats-new.adoc`, `pinhole-camera.adoc`, `interpolation.adoc` and `distorted-pinhole-camera.adoc`; Antora build with no warnings, 37 Mermaid diagrams pass. Documentation only: no tests or coverage.
  - [x] Task 3.1. `CHANGELOG.md`, first entry of `### Fixed` in `[Unreleased]`: describe the fix, which values each kind of
    setter clears, that `getCameraCenter()` now throws `NotAvailableException` until `decompose()` is called where it
    returned an outdated center, and that `rotate` no longer modifies the rotation instance provided by the caller (#158).
  - [x] Task 3.2. `docs/modules/ROOT/pages/whats-new.adoc`, `Unreleased`: matching entry linking issue #158.
  - [x] Task 3.3. `docs/modules/ROOT/pages/pinhole-camera.adoc`: update the `decompose` snippet and replace the paragraph
    about the cache with a table of setters and the values they clear.
  - [x] Task 3.4. Run `/iru-update-docs` to check the remaining pages (`interpolation.adoc` mentions cached parameters) and
    build the site.
