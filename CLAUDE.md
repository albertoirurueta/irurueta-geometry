# irurueta-geometry

Java 21 geometry library built with Maven (no wrapper). Packages: `com.irurueta.geometry`,
`com.irurueta.geometry.estimators` (robust estimators: RANSAC, LMedS, MSAC, PROSAC, PROMedS) and
`com.irurueta.geometry.refiners`.

## Build and quality gates

- `mvn clean install` runs the unit tests and, at `verify`, Checkstyle (`checkstyle.xml` + `suppressions.xml`),
  PMD (`pmd-ruleset.xml`), CPD (`cpd-exclusions.txt`) and SpotBugs (`spotbugs-exclude.xml`), failing the build on
  any violation. Skip them with `-Dquality.skip=true`.
- Any Javadoc warning fails the build too (`maven.javadoc.failOnWarnings` in `pom.xml`), so declare and document every
  constructor, even empty no-argument ones. `-Dquality.skip=true` does not skip this check; use
  `-Dmaven.javadoc.failOnWarnings=false`. `mvn clean install` only checks public and protected members, while `mvn site`
  also checks private ones: run `mvn javadoc:javadoc -Dshow=private` to check them all.
- `maven-enforcer-plugin` (`requireReleaseDeps`) fails the build at `validate` when the project version is a release and
  any dependency, transitive ones included, is a `SNAPSHOT`. `-SNAPSHOT` builds are not affected, and
  `-Dquality.skip=true` does not skip it.
- Running the build regenerates `src/main/resources/com/irurueta/geometry/build-info.properties`; never commit
  that change (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`).

## Coding conventions

- **No Hungarian notation for member variables.** Never prefix fields with `m` (e.g. `mListener`, `mTestPoint`);
  use plain camel case (`listener`, `testPoint`). When a constructor/setter parameter has the same name as the
  field, assign with `this.field = field`. Checkstyle's `MemberName` rule enforces this.
- **Order members by access, from public to private.** Within each kind of member, declare `public` first, then
  `protected`, then package-private, then `private`: constants and static fields, then instance fields, then
  constructors, then methods (static and instance), then inner classes, interfaces, enums and records. This applies
  to test classes too: `@Test` methods (package-private) go before the `private` helper methods they use.
  Ordering is strictly by visibility, overloads included: a `private` overload of a `public` method goes in the
  `private` band. Checkstyle enforces it at `verify` for methods, constructors and nested types (`MatchXpath` checks
  `MethodVisibilityOrder`, `ConstructorVisibilityOrder` and `NestedTypeVisibilityOrder` in `checkstyle.xml` and
  `checkstyle-test.xml`), and `DeclarationOrder` for fields.
- **Use `final var` for local variables whenever the type is inferable** (including loop variables and
  try-with-resources), numeric locals included: `var i = 0` (`int`) and `var sum = 0.0` (`double`) are fine. Keep an
  explicit type only for the documented exceptions: a numeric width different from the literal's default (e.g.
  `long count = 0`, `float scale = 1`), a required supertype/interface, a right-hand side without a name that conveys
  the type, and declarations initialised with `null` or left uninitialised.
- **Name test methods `methodBeingTested_whenCondition_expectedResult`** (lowerCamelCase parts), e.g.
  `setConfidence_whenValueIsOutOfRange_throwsIllegalArgumentException`. Use `constructor` as the method name for
  constructor tests and `constants` for constant checks. Names must be unique within a class (add a distinguishing
  condition, never a numeric suffix). Test methods (`@Test`, `@ParameterizedTest`, `@RepeatedTest`, `@TestFactory`,
  `@TestTemplate`) are package-private. `checkstyle-test.xml` enforces both at `verify`: `TestMethodVisibility` rejects
  any other visibility, and `MethodName` checks the pattern on package-private methods of `src/test/java`. Other
  package-private methods there must follow it too, so make helpers `private` (they keep plain camelCase, like public
  listener overrides).
- **Never use `volatile` (nor other synchronization primitives) in this library.** Classes are meant to be used
  from a single thread for performance reasons; `volatile` only adds overhead. Instead, document the restriction
  in the class Javadoc (e.g. "Instances of this class are not thread-safe: they are meant to be configured and
  executed from a single thread for performance reasons"). The `locked` flags of estimators/refiners only
  protect against changing settings during an estimation started from the same thread. PMD's
  `AvoidUsingVolatile` rule enforces this.
- Do not silently drop `TODO`s: if a TODO is removed without implementing it, open a GitHub issue describing the
  pending work and reference it.
- Preserve the public API (class names, constructors, public/protected members) unless a ticket explicitly
  allows breaking it.
- "Refinement failed, return the input" fallbacks must keep catching unchecked exceptions
  (`... | RuntimeException`) so a numerical failure never escapes `estimate()`/`refine()`, and `locked` flags must
  be reset in a `finally` block.

## irurueta dependencies

This library depends on other `com.irurueta` libraries. Their code must be reused, never reimplemented here.

- **Check the dependencies before writing any algorithm or utility.** Before implementing linear algebra,
  decompositions, polynomials, root finding, optimization, fitting, interpolation, sorting/selection/median,
  statistics, random number generation or robust estimation code, search the source code of the irurueta dependencies
  declared in `pom.xml` for an implementation that covers the need, and reuse it (e.g. prefer `Matrix` over
  `double[][]` for matrices).
- **Only write your own implementation when the dependency cannot be used:** it lacks the algorithm, its behavior does
  not fit (e.g. an absolute tolerance unsuitable for the data, missing polishing) or it is measurably slower in a hot
  path. Justify the reason in a comment or Javadoc.
- **Report missing or limited dependency features.** When an algorithm had to be written here (or a dependency had to
  be worked around), tell the user explicitly which change belongs in which library (e.g. "a symmetric
  eigen-decomposition in irurueta-algebra") so they can file a GitHub issue in that repository.

### Where to find their source code

Always read the sources of the exact version declared in `pom.xml` (versions are kept there, not here).

- Released versions are published in Maven Central with a `-sources.jar` next to each binary (group `com.irurueta`).
  Once resolved they are in `~/.m2/repository/com/irurueta/<artifact>/<version>/`; if the `-sources.jar` is missing,
  download it with `mvn dependency:sources` (all dependencies) or
  `mvn dependency:get -Dartifact=com.irurueta:<artifact>:<version>:jar:sources`. Unzip it into the scratchpad to
  explore it.
- `SNAPSHOT` versions are resolved, sources included, from the Central Portal snapshots repository declared in
  `pom.xml` (`https://central.sonatype.com/repository/maven-snapshots/`) with the same commands.
- As a fallback, use the GitHub repository `https://github.com/albertoirurueta/<artifact>` at the tag or branch
  matching the declared version.

### Current dependencies

Keep this list up to date when an irurueta dependency is added or removed (all are currently `compile` scope):

- `com.irurueta:irurueta-algebra`: `Matrix`, `Utils` (`solve`, `inverse`, `pseudoInverse`, `det`, `normF`,
  `skewMatrix`, `crossProduct`...), `ArrayUtils`, LU/QR/economy QR/RQ/SVD/Cholesky decomposers, Gauss-Jordan
  elimination, QR and Toeplitz solvers, norm computers, `Complex`, `RobustPredicates`, `MultivariateNormalDist` and
  `MultivariateGaussianRandomizer`.
- `com.irurueta:irurueta-numerical`: `Polynomial` (build, add, multiply, derivatives, evaluation), polynomial root
  estimators (Laguerre, first to third degree), bracketed single-root estimators (e.g. `BrentSingleRootEstimator`),
  single and multi-dimensional optimizers, linear and Levenberg-Marquardt fitters, interpolators, integrators,
  derivative/gradient/Jacobian estimators, robust polynomial estimators, Kalman filter and the robust estimation
  framework (`RobustEstimator`, RANSAC, LMedS, MSAC, PROSAC, PROMedS, `InliersData`, subset selectors) that the
  estimators in `com.irurueta.geometry.estimators` are built on.
- `com.irurueta:irurueta-statistics`: uniform and Gaussian randomizers, normal and chi-square distributions, `Erf`,
  `Gamma` and Gauss-Legendre quadrature.
- `com.irurueta:irurueta-sorting`: sorters (quicksort, heapsort, Shell, straight insertion, system) with sorting with
  indices, `select` and `median` for primitive and comparable arrays.
