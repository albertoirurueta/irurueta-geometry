# Implementation plan: Transformation conversion (issue 81)

## Task summary

Complete the conversion API of the transformation hierarchy (Euclidean → Metric → Affine → Projective, in 2D and 3D) in
`com.irurueta.geometry`:

- "store the result in a provided instance" overloads (`toMetric(result)`, `toAffine(result)`, `toProjective(result)`),
- the missing upward conversions (Euclidean → affine/projective, metric → projective),
- `fromMatrix` on every class (validate the matrix and decompose it into rotation/scale/translation),
- downward conversions when the internal state matches a simpler transformation (metric → Euclidean, affine →
  metric/Euclidean, projective → affine/metric/Euclidean),
- Antora documentation of the new algorithms.

Choices made (detailed analysis is in the "Implementation notes" of the issue):

- A new checked `InvalidTransformationMatrixException extends GeometryException` signals matrices that do not have the
  requested form (same style as `InvalidRotationMatrixException`). Rationale: consistent with `Rotation*.fromMatrix`.
- Public API is only extended. `Transformation2D/3D` get no new abstract methods (would break external subclasses).
- `isXxx([threshold])` predicates are provided next to every downward `toXxx`, with `DEFAULT_MATRIX_THRESHOLD`
  constants and `threshold` overloads, as done for rotations.
- New `result` overloads copy rotation and translation (no aliasing with the source). Existing `toMetric()`/`toAffine()`
  keep their current behavior (out of scope; avoids a behavior change).
- `Rotation2D.isValidRotationMatrix` is fixed (missing outer `Math.abs`) because the transformations rely on it;
  transformation `fromMatrix` additionally rejects `det < 0` (reflections), which neither rotation class rejects.
- 2D negative scale cannot be told apart from a 180º rotation: the scale is always extracted as positive; a matrix
  with `det < 0` is a reflection and is rejected. In 3D the scale takes the sign of `det` when `det < 0`
  (`s = sign(det)·|det|^(1/3)`), matching the `setScale` Javadoc.
- Existing `RQDecomposer`, `Utils`, `Matrix` and `SingularValueDecomposer` from irurueta-algebra are reused. No
  algorithm is missing from the dependencies; sign normalization and closest-orthogonal-matrix are written locally in
  `TransformationMatrixHelper` (could be reported to irurueta-algebra as "RQ with positive diagonal" and "polar
  decomposition").

Source: GitHub issue #81
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Euclidean transformations contain a method to convert to metric ones (toMetric), however there is no overload letting provide one existing metric transformation as instance where result is stored" | Task 5, Task 6 |
| 2 | "There are no methods to convert to affine or projective transformations" (Euclidean) | Task 5, Task 6 |
| 3 | "there isn't the inverse conversion (fromMatrix method ...) ... decompose it into rotation and translation" (Euclidean) | Task 3, Task 5, Task 6 |
| 4 | "Metric ... no overload letting provide one existing affine transformation as instance where result is stored" | Task 7, Task 8 |
| 5 | "There are no methods to convert to projective transformations" (Metric) | Task 7, Task 8 |
| 6 | "fromMatrix ... decompose it into scale, rotation and translation" (Metric) | Task 3, Task 7, Task 8 |
| 7 | "There is no method to convert a metric transformation into an euclidean one" | Task 7, Task 8 |
| 8 | "Affine: no methods to convert to Projective transformations" (result overload) | Task 9, Task 10 |
| 9 | "Affine: fromMatrix ... decompose it" | Task 9, Task 10 |
| 10 | "Affine: methods to convert an affine transformation into a metric or euclidean one" | Task 3, Task 9, Task 10 |
| 11 | "Projective: a fromMatrix method could be added which would simply set its matrix like in setT method" | Task 11, Task 12 |
| 12 | "Projective: methods to convert a projective transformation into an affine, metric or euclidean one" | Task 3, Task 11, Task 12 |
| 13 | "Antora documentation should also be updated explaining any new algorithms" | Task 13 |

## Current code state

All in `src/main/java/com/irurueta/geometry/`, tests in `src/test/java/com/irurueta/geometry/`.

- `EuclideanTransformation2D/3D extends Transformation2D/3D`: fields `rotation`, `translation`; `asMatrix()`,
  `asMatrix(Matrix)`, `toMetric()` (shares `rotation`/`translation` references with the result).
- `MetricTransformation2D/3D extends EuclideanTransformation2D/3D`: adds `scale`; overrides `asMatrix(Matrix)`,
  `toMetric()` (copy), has `toAffine()` (no `@Override`, no result overload, shares the translation array).
  Anything added to the Euclidean classes is inherited, so Metric must override it taking `scale` into account.
- `AffineTransformation2D/3D extends Transformation2D/3D`: fields `Matrix a`, `double[] translation`; `getRotation()`
  via `RQDecomposer` (R may have negative diagonal); only `toProjective()`.
- `ProjectiveTransformation2D/3D extends Transformation2D/3D`: field `Matrix t` (Frobenius-normalized lazily,
  `normalized` flag), `getT()`, `setT(Matrix)`, `isDegenerate(Matrix)`, `getRotation()`, `getAffineParameters()`; no
  conversions.
- `TransformationMatrixHelper` (package-private, shared by 2D/3D): `rotationMatrix`, `setRotationMatrix`,
  `setScaleMatrix`, `affineParametersMatrix`, `setAffineParametersMatrix` for homogeneous matrices.
- `Rotation2D.isValidRotationMatrix(Matrix, double)` checks `(Math.abs(det) - 1.0) < threshold` (bug); `Rotation3D`
  accepts `|det| = 1`. Both accept reflections. `Rotation2D/3D.fromMatrix(Matrix[, threshold])` keep the instance type.
- Checkstyle/PMD/CPD/SpotBugs are enforced at `verify`; 2D and 3D classes must share code via the helper to avoid CPD
  duplicates. Docs: `docs/modules/ROOT/pages/transformations.adoc` (states in two places that no downgrade exists),
  `docs/modules/ROOT/pages/whats-new.adoc` (Unreleased section).
- Tech stack: Java 21, Maven (no wrapper), single module, project type `java-library`.

## Implementation steps

### Group 1 — Foundations (Parallelizable: yes)

- [x] Task 1. Add `InvalidTransformationMatrixException` _(java)_ — InvalidTransformationMatrixException(+Test), 100% coverage, mvn clean install passes (Checkstyle/PMD/CPD/SpotBugs clean).
  - [x] Task 1.1. Create `InvalidTransformationMatrixException extends GeometryException` with the same constructors and
    license header/Javadoc as `InvalidRotationMatrixException`.
  - [x] Task 1.2. Add `InvalidTransformationMatrixExceptionTest` covering each constructor.
- [x] Task 2. Fix `Rotation2D.isValidRotationMatrix` _(java)_ — Rotation2D, Rotation2DTest (97% line coverage), no new quality issues.
  - [x] Task 2.1. In `Rotation2D.java` use `Math.abs(Math.abs(Utils.det(m)) - 1.0) < threshold` (as `Rotation3D`).
  - [x] Task 2.2. Add a `Rotation2DTest` case with `|det| != 1` and orthogonal-looking input that used to be accepted,
    and keep the existing tests passing.

### Group 2 — Shared decomposition helpers (Parallelizable: yes)

- [x] Task 3. Add matrix-classification helpers to `TransformationMatrixHelper` _(java)_ — TransformationMatrixHelper(+Test), mvn clean install passes (Checkstyle/PMD/CPD/SpotBugs clean).
  - [x] Task 3.1. `static boolean hasAffineForm(Matrix t, int inhomSz, double threshold)`: `t[n][n]` not ≈ 0 and last
    row `[0…0 t[n][n]]` within `threshold` relative to `normF(t)`.
  - [x] Task 3.2. `static double similarityScale(Matrix a, int inhomSz, double threshold)`: returns the scale `s` when
    `A·Aᵀ ≈ s²·I` (`s² = trace(A·Aᵀ)/n`), `Double.NaN` otherwise. 3D: sign from `det`; 2D: positive scale, `NaN`
    (invalid) when `det < 0`.
  - [x] Task 3.3. `static Matrix closestRotation(Matrix a, double scale)`: `R = A/scale`, re-orthonormalized with
    `SingularValueDecomposer` (`U·Vᵀ`), ready for `Rotation*.fromMatrix`.
  - [x] Task 3.4. Normalization helper that returns `T / T[n][n]` as a new `Matrix`.
  - [x] Task 3.5. Add `TransformationMatrixHelperTest` cases for each helper (valid, scaled, reflection, singular,
    last row not `[0 0 1]`, negative `T[n][n]`).
  - Javadoc must justify why `RQDecomposer` is not used (sign ambiguity of the factors).

### Group 3 — Euclidean transformations (Parallelizable: yes — 2D and 3D touch different files and tests)

- [x] Task 4. Document the conversion hierarchy in the base classes _(java)_ — Transformation2D/3D Javadoc only, build clean.
  - [x] Task 4.1. In `Transformation2D.java` and `Transformation3D.java` class Javadoc, describe the
    Euclidean → Metric → Affine → Projective hierarchy and which subclass offers which `toXxx`/`fromMatrix` methods
    (no new members, no behavior change).
- [x] Task 5. `EuclideanTransformation2D` conversions _(java)_ — EuclideanTransformation2D(+Test), 95.6% line coverage, mvn clean install clean.
  - [x] Task 5.1. Add `void toMetric(MetricTransformation2D result)`, `AffineTransformation2D toAffine()`,
    `void toAffine(AffineTransformation2D result)`, `ProjectiveTransformation2D toProjective()`,
    `void toProjective(ProjectiveTransformation2D result)`; results are independent copies.
  - [x] Task 5.2. Add `fromMatrix(Matrix)` / `fromMatrix(Matrix, double threshold)` (validates size 3x3, affine form,
    `A·Aᵀ ≈ I`, `det > 0`; sets rotation and translation; throws `InvalidTransformationMatrixException`) and
    `static boolean isValidMatrix(Matrix[, double])`.
  - [x] Task 5.3. Extend `EuclideanTransformation2DTest`: `asMatrix` → `fromMatrix` round trips, failures
    (non-orthogonal, scaled, reflection, wrong size, bad last row, negative threshold), result-overload equality and
    non-aliasing. Follow `methodBeingTested_whenCondition_expectedResult` naming.
- [x] Task 6. `EuclideanTransformation3D` conversions _(java)_ — EuclideanTransformation3D(+Test), 96.3% line coverage, mvn clean install clean.
  - [x] Task 6.1 – 6.3. Same as Tasks 5.1–5.3 for 3D (`Rotation3D.fromMatrix` keeps the instance's rotation type),
    tests in `EuclideanTransformation3DTest`.

### Group 4 — Metric transformations (Parallelizable: yes — 2D and 3D)

Depends on Group 3 (Metric extends Euclidean).

- [x] Task 7. `MetricTransformation2D` conversions _(java)_ — MetricTransformation2D(+Test), 95% line coverage, mvn clean install clean.
  - [x] Task 7.1. Add `@Override` to `toAffine()` and override/add `toAffine(result)`, `toProjective()`,
    `toProjective(result)`, `toMetric(result)` (copy) using `scale·R`.
  - [x] Task 7.2. Override `fromMatrix(Matrix[, threshold])` and static `isValidMatrix` (uses
    `similarityScale`/`closestRotation`; scale, rotation and translation set together).
  - [x] Task 7.3. Add `isEuclidean([threshold])`, `toEuclidean([threshold])`, `toEuclidean(result[, threshold])`
    (fails with `InvalidTransformationMatrixException` when `|scale − 1| > threshold`).
  - [x] Task 7.4. Extend `MetricTransformation2DTest` (round trips, scale 1 vs not, failures, inherited methods return
    metric-aware results).
- [x] Task 8. `MetricTransformation3D` conversions _(java)_ — MetricTransformation3D(+Test), 95% line coverage, mvn clean install clean (spotbugs-exclude.xml: HSM_HIDING_METHOD for static isValidMatrix).
  - [x] Task 8.1 – 8.4. Same as Task 7 for 3D, including negative scale (reflection) case.

### Group 5 — Affine transformations (Parallelizable: yes — 2D and 3D)

- [x] Task 9. `AffineTransformation2D` conversions _(java)_ — AffineTransformation2D(+Test), ~98% line coverage, mvn clean install clean.
  - [x] Task 9.1. Add `void toProjective(ProjectiveTransformation2D result)`.
  - [x] Task 9.2. Add `fromMatrix(Matrix[, threshold])` (3x3, affine form, upper-left block invertible) and static
    `isValidMatrix`.
  - [x] Task 9.3. Add `isMetric`, `toMetric`, `toMetric(result)`, `isEuclidean`, `toEuclidean`, `toEuclidean(result)`
    with optional `threshold`, built on `TransformationMatrixHelper`.
  - [x] Task 9.4. Extend `AffineTransformation2DTest`.
- [x] Task 10. `AffineTransformation3D` conversions _(java)_ — AffineTransformation3D(+Test), ~98% line coverage, mvn clean install clean.
  - [x] Task 10.1 – 10.4. Same as Task 9 for 3D, tests in `AffineTransformation3DTest`.

### Group 6 — Projective transformations (Parallelizable: yes — 2D and 3D)

- [x] Task 11. `ProjectiveTransformation2D` conversions _(java)_ — ProjectiveTransformation2D(+Test), mvn clean install clean.
  - [x] Task 11.1. Add `fromMatrix(Matrix)` (same checks as `setT`, `normalized = false`).
  - [x] Task 11.2. Add `isAffine`, `isMetric`, `isEuclidean` and `toAffine`, `toMetric`, `toEuclidean` with
    `result` overloads and optional `threshold` (normalize by `T[n][n]` first; fail when it is ≈ 0).
  - [x] Task 11.3. Extend `ProjectiveTransformation2DTest` (random scale/negative factor on the matrix, affine, metric,
    Euclidean matrices recovered, true projective matrices rejected).
- [x] Task 12. `ProjectiveTransformation3D` conversions _(java)_ — ProjectiveTransformation3D(+Test), mvn clean install clean.
  - [x] Task 12.1 – 12.3. Same as Task 11 for 3D.

### Group 7 — Documentation and verification (Parallelizable: no — needs all code groups)

- [x] Task 13. Update the Antora documentation — transformations.adoc, whats-new.adoc, Javadoc @see links; Antora build clean, Mermaid validated.
  - [x] Task 13.1. `docs/modules/ROOT/pages/transformations.adoc`: update the hierarchy Mermaid diagram with the new
    arrows; rewrite the two statements saying there is no downgrade (around "They only expose one-way upgrade methods"
    and "there is no `toAffine()`/`toMetric()` on `ProjectiveTransformation2D`/`3D`"), keeping the clarification that
    the library still ships no self-calibration/stratified-upgrade estimator.
  - [x] Task 13.2. Add a section on converting between transformations and recovering one from a matrix:
    normalization by `T[n][n]`, last-row test, `A·Aᵀ = s²I`, scale from the determinant, 2D sign ambiguity and
    reflections, SVD re-orthonormalization, thresholds, with a Java example of `fromMatrix`/`toEuclidean()`.
  - [x] Task 13.3. Update "From theory to code" and "Key classes"; add Javadoc links to the page in the new methods.
  - [x] Task 13.4. Add an `Unreleased` entry to `whats-new.adoc`.
  - [x] Task 13.5. Run `/iru-update-docs` and build the site.
- [x] Task 14. Final verification
  - [x] Task 14.1. Run `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs) through the `iru-gate-runner` agent;
    check coverage ≥ 80% on the touched classes; then
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
