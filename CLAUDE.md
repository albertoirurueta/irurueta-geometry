# irurueta-geometry

Java 21 geometry library built with Maven (no wrapper). Packages: `com.irurueta.geometry`,
`com.irurueta.geometry.estimators` (robust estimators: RANSAC, LMedS, MSAC, PROSAC, PROMedS) and
`com.irurueta.geometry.refiners`.

## Build and quality gates

- `mvn clean install` runs the unit tests and, at `verify`, Checkstyle (`checkstyle.xml` + `suppressions.xml`),
  PMD (`pmd-ruleset.xml`), CPD (`cpd-exclusions.txt`) and SpotBugs (`spotbugs-exclude.xml`), failing the build on
  any violation. Skip them with `-Dquality.skip=true`.
- Running the build regenerates `src/main/resources/com/irurueta/geometry/build-info.properties`; never commit
  that change (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`).

## Coding conventions

- **No Hungarian notation for member variables.** Never prefix fields with `m` (e.g. `mListener`, `mTestPoint`);
  use plain camel case (`listener`, `testPoint`). When a constructor/setter parameter has the same name as the
  field, assign with `this.field = field`. Checkstyle's `MemberName` rule enforces this.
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
