# Implementation plan: allocation-free 4x4 transform utilities on primitive arrays (#152)

## Task summary

`irurueta-geometry-io` will evaluate animated scenes on every drawn frame, with matrices stored as 16 values in
column-major order (what `glUniformMatrix4fv` expects). The current transformation classes work with `Matrix` objects and
create objects in most operations. Goal: a public utility with static methods on `double[]` and `float[]` arrays with
offsets that compose, multiply, invert, decompose and apply 4x4 transforms, build normal and projection matrices, and
convert from and to the existing classes, without creating objects.

Source: GitHub issue #152
Base branch: develop
Evidence: text; target: pr

Decided by the user:
- **Mirrored matrices**: when the determinant is negative, `decompose` returns the X scale negative and the other two
  positive (as three.js does). The original values are recovered for positive scales and for a scale negative only in X.
  For any other combination of signs, composing the result gives the same matrix.

Choices made on the user's behalf (challenge them in review):
- **One final class, `com.irurueta.geometry.Transform4x4`**, with only static methods. In this package it can read the
  internal state of rotations without creating objects.
- **Quaternions are (a, b, c, d), scalar first**, as in `Quaternion.getValues()` and the array `slerp` of #151. glTF
  stores the scalar last; this is documented.
- **What cannot be computed is reported by returning `false`**, leaving the result unmodified: `invert`, `normalMatrix` and
  `decompose`. An exception would create an object in a per-frame path. Wrong offsets, counts, strides or projection
  parameters do throw `IllegalArgumentException`.
- **Results can be one of the operands**: every method reads its values before writing, so ranges can be the same or
  overlap. The exception is arrays of points and vectors, where input and output must be the same range with the same
  stride, or not overlap.
- **`float[]` overloads compute in `double`** and round only when storing.
- **Singularity is relative**: the determinant is compared with the product of the lengths of the columns, so tiny or very
  different scales are still inverted.
- **Points are divided by `w`** when the last row is not exactly `0 0 0 1`, so projection matrices also work.
- **Infinite far plane**: `perspective` accepts `Double.POSITIVE_INFINITY` as far plane, with no additional method.
- **Metric and Euclidean transformations are only read** (exact). Writing them needs a similarity check that is not exact:
  use `fromMatrix(Matrix)` of those classes.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2, R3, R8). For random translations, rotations and scales, results match those of `Quaternion`, `ProjectiveTransformation3D` and `Matrix` within 1e-12 (`double`) and 1e-5 (`float`)." | unit tests `Transform4x4Test` (`compose_*`, `multiply_*`, `invert_*`, `fromTransformation_*`, `toTransformation_*`, `fromMatrix_*`, `toMatrix_*`) | Task 1, Task 5 | text |
| 2 | "AC2 (R4). The normal matrix keeps normals perpendicular to a surface transformed with a non-uniform scale." | unit test `normalMatrix_whenNonUniformScale_keepsNormalsPerpendicular` | Task 1.5 | text |
| 3 | "AC3 (R5). Decomposing a composed matrix gives the original values (rotation up to its sign), also with a negative scale. A matrix with shear is reported." | unit tests `decompose_*`: original values for positive scales and for a negative X scale, same matrix when composed again for every combination of signs | Task 2 | text |
| 4 | "AC4 (R6). Transformed points match `ProjectiveTransformation3D.transform` within 1e-12." | unit test `transformPoints_whenRandomMatrix_matchesProjectiveTransformation` | Task 3 | text |
| 5 | "AC5 (R7). Points on the near and far planes get depth -1 and 1. The matrices match those defined by glTF 2.0 for its perspective (finite and infinite) and orthographic cameras." | unit tests `perspective_*`, `orthographic_*` | Task 4 | text |
| 6 | "AC6 (R9). Repeated calls allocate no memory." | unit test per group of methods, with per-thread allocated bytes | Task 6 | text |
| 7 | "AC-DOC. A documentation page and the changelog describe the utility and its conventions (column-major order, quaternion component order)." | `/iru-update-docs` and the Antora build | Task 7 | none |

## Current code state

- **No 4x4 array utility exists.** `ProjectiveTransformation3D`, `AffineTransformation3D`, `EuclideanTransformation3D` and
  its subclass `MetricTransformation3D` (`src/main/java/com/irurueta/geometry/`) use `Matrix`, and `transform`, `combine`,
  `inverse` and `asMatrix()` create objects.
- **`ProjectiveTransformation3D`**: `getT()` returns the internal matrix. `normalize()` divides it by its Frobenius norm, so
  its last element is not 1 even for affine transformations. `setT(Matrix)` stores the reference and marks it as not
  normalized. `isAffine()` creates objects.
- **`AffineTransformation3D`**: `getA()` returns the internal 3x3 matrix; `getTranslationX()/Y()/Z()` and their setters
  create nothing.
- **Rotations**: `Quaternion` (`getA()` ... `getD()`, formula in `toMatrixRotation(Matrix, Matrix)`, which does not
  normalise), `MatrixRotation3D.internalMatrix` (protected, readable in the package), `AxisRotation3D` (`getAxisX()`
  ..., `getRotationAngle()`).
- **Precedent**: the array overloads of `Quaternion.slerp` (`Quaternion.java`, `checkRange`) and their tests in
  `QuaternionTest` (`allocationBean()`, `WARM_UP_CALLS`, `MEASURED_CALLS`), see `.archive/implementation_plan_151.md`.
- **Dependencies checked** (irurueta-algebra 1.7.0): `Matrix` is column-major by default (`DEFAULT_USE_COLUMN_ORDER`), but
  `Matrix.multiply`, `Utils.inverse` and `Utils.det` need `Matrix` instances and create objects, so they cannot meet R9.
  Justify it in the class Javadoc.
- **Downstream**: `GLTFScene.localMatrix` and `GLTFScene.multiply` of `irurueta-geometry-io` will be replaced by this class
  (irurueta-geometry-io#89). Not part of this work.
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: members ordered by visibility (private helpers after every public method), `final var`, package-private
  tests named `method_whenCondition_expectedResult`, private test helpers, no `volatile`, no `ThreadLocal` or static
  buffers.
- Element (row, column) is at `offset + 4 * column + row`. Every method has a `double[]` and a `float[]` overload with the
  same arithmetic, reads its operands into locals before writing, and validates every range before writing anything.
- Create no objects: no arrays, varargs, boxing, lambdas or iterators. Exceptions for invalid arguments are the only ones.
- Javadoc of each method: order of the values, whether the result can be an operand, and what is returned or thrown. The
  class Javadoc says that all methods can be called from several threads on different arrays.
- Run tests through the `iru-gate-runner` agent, for example
  `Agent({description: "Run Transform4x4 tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"Transform4x4Test\"}) and report a compact summary"})`.
- Check private Javadoc with `mvn javadoc:javadoc -Dshow=private`.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — `Transform4x4`

Parallelizable: no — every task edits `Transform4x4.java` and `Transform4x4Test.java`, and later tasks use earlier methods

- [x] **Task 1. Add `Transform4x4` with compose, multiply, invert and normal matrix** _(java)_ — Transform4x4 / Transform4x4Test (49 tests; class coverage 99.8% lines, 98.9% branches; full suite 9473 passing; no Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/Transform4x4.java`: public final class, documented private
    constructor, public constants `MATRIX_LENGTH = 16`, `NORMAL_MATRIX_LENGTH = 9`, `VECTOR_LENGTH = 3`, and a private
    `checkRange(offset, count, length)` that cannot overflow (`offset < 0 || offset > length - count`). Class Javadoc:
    column-major order, quaternion order (with the glTF difference), threads, and why irurueta-algebra is not used.
  - [x] Task 1.2. Compose `T * R * S` (R1). The quaternion is normalised in the computation and is not modified:

    ```java
    public static void compose(double[] translation, int translationOffset, double[] rotation, int rotationOffset,
                               double[] scale, int scaleOffset, double[] result, int resultOffset)
    ```
  - [x] Task 1.3. Multiply (R2), `result = a * b`, for any 4x4 matrices. `result` can be `a`, `b` or both:

    ```java
    public static void multiply(double[] a, int aOffset, double[] b, int bOffset, double[] result, int resultOffset)
    ```
  - [x] Task 1.4. Invert an affine matrix (R3). Returns `false`, without writing, when the last row is not exactly
    `0 0 0 1`, a value is not finite, or `|det|` is not greater than a small multiple of the rounding unit of the type times
    the product of the lengths of the columns (private constants, one for `double` and one for `float`, with Javadoc). The
    last row of the result is exactly `0 0 0 1`:

    ```java
    public static boolean invert(double[] matrix, int offset, double[] result, int resultOffset)
    ```
  - [x] Task 1.5. Normal matrix (R4): inverse transpose of the upper 3x3 part, 9 values in column-major order, from the
    cofactors divided by the determinant, with the same singularity check as Task 1.4:

    ```java
    public static boolean normalMatrix(double[] matrix, int offset, double[] result, int resultOffset)
    ```
  - [x] Task 1.6. Create `src/test/java/com/irurueta/geometry/Transform4x4Test.java`, with several random cases per test and
    non-zero offsets:
    - `compose`: equal to the product of `Matrix` objects built from the translation, `Quaternion.asInhomogeneousMatrix()`
      (unit quaternion) and `Matrix.diagonal`; a non-unit quaternion gives the same matrix as its unit one.
    - `multiply`: equal to `Matrix.multiplyAndReturnNew`, also with non-affine matrices; same values when the result is `a`,
      `b`, both, or an overlapping range.
    - `invert`: equal to `Utils.inverse(Matrix)`; product with the original is the identity; in place; tiny (1e-6) and very
      different scales are inverted; zero scale, dependent columns, `NaN` and a non-affine last row return `false` and leave
      the result unmodified.
    - `normalMatrix`: AC2 with tangent vectors of random planes; equal to the transposed `Utils.inverse` of the 3x3 part;
      singular returns `false`.
    - Tolerances 1e-12 (`double`) and 1e-5 (`float`), with values of moderate size so that absolute tolerances make sense.
    - Values outside the result range are untouched; invalid offsets throw `IllegalArgumentException` and write nothing.
- [x] **Task 2. Add `decompose`** _(java)_ — Transform4x4 / Transform4x4Test (49 tests; class coverage 99.8% lines, 98.9% branches; full suite 9473 passing; no Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 2.1. Decompose an affine matrix without shear (R5):

    ```java
    public static boolean decompose(double[] matrix, int offset, double[] translation, int translationOffset,
                                    double[] rotation, int rotationOffset, double[] scale, int scaleOffset)
    ```

    The scale is the length of each column; if the determinant is negative, the X scale and column are negated. Returns
    `false`, without writing, when the last row is not exactly `0 0 0 1`, a value is not finite, a column has zero length,
    or the cosine between two columns is greater than a tolerance (private constants: 1e-9 for `double`, the value of
    `AffineTransformation3D.DEFAULT_MATRIX_THRESHOLD`, and 1e-5 for `float`).
  - [x] Task 2.2. Obtain the unit quaternion choosing the largest of the four components as pivot, so that rotations close to
    180 degrees keep their precision. Say in a comment why `Quaternion.matrixRotationToQuaternion` is not used: it needs
    `Matrix` and `Quaternion` instances and loses precision when the trace is close to -1.
  - [x] Task 2.3. Javadoc: sign convention, which signs are recovered, and that two negative scales are a rotation of 180
    degrees.
  - [x] Task 2.4. Tests: original values (rotation up to its sign) for positive scales and for a negative X scale; for the 8
    combinations of signs, composing the result gives the same matrix; rotations of 180 degrees around each axis and close
    to them; shear, zero scale, `NaN` and a non-affine last row return `false` and leave the results unmodified; a composed
    `float[]` matrix is never reported as sheared because of rounding; invalid offsets.
- [x] **Task 3. Transform arrays of points and vectors** _(java)_ — Transform4x4 / Transform4x4Test (49 tests; class coverage 99.8% lines, 98.9% branches; full suite 9473 passing; no Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 3.1. Add (R6), for `double[]` and `float[]`:

    ```java
    public static void transformPoints(double[] matrix, int matrixOffset, double[] points, int offset, int stride,
                                       double[] result, int resultOffset, int resultStride, int count)
    public static void transformVectors(...) // same parameters; only the upper 3x3 part, no translation
    ```

    Points are divided by `w` only when the last row is not exactly `0 0 0 1` (checked once per call). A `count` of 0 does
    nothing. Negative counts, strides under 3 and ranges out of the arrays throw `IllegalArgumentException`: compute the
    last index with `long`.
  - [x] Task 3.2. Tests: AC4 with affine and projective matrices; vectors equal to the difference of two transformed points;
    in place and into another array; different strides, with the values between points untouched; `count` 0 and invalid
    arguments.
- [x] **Task 4. Projection matrices** _(java)_ — Transform4x4 / Transform4x4Test (49 tests; class coverage 99.8% lines, 98.9% branches; full suite 9473 passing; no Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 4.1. Add (R7), for `double[]` and `float[]` results, with `double` parameters:

    ```java
    public static void perspective(double verticalFieldOfView, double aspectRatio, double near, double far,
                                   double[] result, int resultOffset)
    public static void orthographic(double halfWidth, double halfHeight, double near, double far,
                                    double[] result, int resultOffset)
    ```

    Formulas of glTF 2.0, section "Projection Matrices" (cite it in the Javadoc). `far` can be
    `Double.POSITIVE_INFINITY` only in `perspective`. Throw `IllegalArgumentException`, also for `NaN`, unless the field of
    view (radians) is in (0, pi), the aspect ratio and half sizes are positive and finite, `far > near`, and `near > 0` for
    perspective.
  - [x] Task 4.2. Tests: values against the glTF formulas written in the test; points on the near and far planes get depth -1
    and 1 through `transformPoints`; the borders of the field of view and of the half sizes get x and y of -1 and 1; with an
    infinite far plane, the depth of far points tends to 1 and the matrix is the limit of the finite one; invalid
    parameters.
- [x] **Task 5. Conversions** _(java)_ — Transform4x4 / Transform4x4Test (49 tests; class coverage 99.8% lines, 98.9% branches; full suite 9473 passing; no Checkstyle, PMD, CPD, SpotBugs or Javadoc issues). No Mockito in the project: unsupported classes are tested with a null transformation only.
  - [x] Task 5.1. Add (R8), for `double[]` and `float[]`:

    ```java
    public static void fromMatrix(Matrix matrix, double[] result, int resultOffset)
    public static void toMatrix(double[] matrix, int offset, Matrix result) // 4x4, else IllegalArgumentException
    public static void fromTransformation(Transformation3D transformation, double[] result, int resultOffset)
    public static void toTransformation(double[] matrix, int offset, ProjectiveTransformation3D result)
    public static boolean toTransformation(double[] matrix, int offset, AffineTransformation3D result)
    ```
  - [x] Task 5.2. `fromTransformation` selects by type: projective, affine, metric (before Euclidean, its superclass) and
    Euclidean; any other class throws `IllegalArgumentException`. It does not modify or normalise its argument.
    - Projective: when the last row has affine form up to a relative tolerance, divide by the last element and write exactly
      `0 0 0 1`; otherwise copy the values as stored, because dividing could change the sign of `w`.
    - Metric and Euclidean: same values as `asMatrix()`, for the three classes of rotation (`Quaternion`,
      `MatrixRotation3D`, `AxisRotation3D`), without creating objects.
  - [x] Task 5.3. `toTransformation` writes into the internal matrices of `result` (`getT()` followed by `setT(getT())` to
    clear its normalized flag; `getA()` and the translation setters). Document that a matrix or array given to the
    constructor of `result` and still shared with it is modified too. The affine version returns `false`, without writing,
    when the last row is not exactly `0 0 0 1`.
  - [x] Task 5.4. Tests: round trips with `Matrix`, projective and affine; equal to `asMatrix()` for affine, metric (also with
    negative scale) and Euclidean with the three classes of rotation; a perspective matrix converted to projective and back
    is the same up to a positive scale; the transformations read are not modified; `transform` of the converted
    transformation gives the same points as `transformPoints`; wrong sizes, unknown classes and invalid offsets.
- [x] **Task 6. Check allocations and quality of the whole class** _(java)_ — Transform4x4 / Transform4x4Test (49 tests; class coverage 99.8% lines, 98.9% branches; full suite 9473 passing; no Checkstyle, PMD, CPD, SpotBugs or Javadoc issues). CPD reported nothing, so cpd-exclusions.txt is unchanged.
  - [x] Task 6.1. Allocation tests (AC6) for every public method, `double[]` and `float[]`, also for the cases that return
    `false` and for every class of transformation and rotation. Same technique as `QuaternionTest`
    (`com.sun.management.ThreadMXBean`, warm up, less than one byte per call, `assumeTrue` when not supported).
  - [x] Task 6.2. Test that several threads using the class on different arrays get the same results as a single thread.
  - [x] Task 6.3. If CPD reports the duplication between the `double[]` and `float[]` overloads, add
    `com.irurueta.geometry.Transform4x4` to `cpd-exclusions.txt` with the reason in its rationale. Fix any other new
    Checkstyle, PMD or SpotBugs issue in the code.

### Group 2 — Documentation

Parallelizable: yes (single task)

- [x] **Task 7. Document the utility (AC-DOC)** — CHANGELOG.md, new transform-arrays.adoc, nav/index/transformations/rotations/whats-new/reference pages; Antora build with no errors or warnings, 37 Mermaid diagrams pass, example compiled and run; no tests or coverage (documentation only); package-lock.json unchanged.
  - [x] Task 7.1. `CHANGELOG.md`, `[Unreleased]`, `Added`: the new class and its conventions, referencing #152.
  - [x] Task 7.2. Run `/iru-update-docs` (target: antora): new page `docs/modules/ROOT/pages/transform-arrays.adoc`, linked
    from `nav.adoc` (after `rotations.adoc`), `index.adoc`, and the related pages of `transformations.adoc` and
    `rotations.adoc`. Content: column-major layout, quaternion order and the glTF difference, table of methods, formulas
    (composition, normal matrix, projections), sign convention of `decompose`, aliasing, reported failures, threads, and an
    example that computes the global, normal and projection matrices of a frame. Add the entry to `whats-new.adoc`
    (Unreleased) and the glTF 2.0 specification to `reference.adoc`.
  - [x] Task 7.3. Build the site without errors or warnings. Do not commit changes to `docs/package-lock.json`.
