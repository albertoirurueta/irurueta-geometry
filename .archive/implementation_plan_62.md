# Implementation Plan

## Task summary

Issue #62 (bug): `Conic.getClosestPoint` / `getShortestDistance` throw `DegenerateConicException` for valid query
points that lie within about 1e-6 of a symmetry axis of a hyperbola (and possibly an ellipse). There the closest point
is not unique (two symmetric solutions) and the roots of the quartic in lambda are almost double, so the candidate
pipeline in `Conic.computeClosestPointInCanonicalFrame` ends with no candidate. The method must return one of the
nearest points for every non-degenerate conic and every query point, including points on or arbitrarily close to an
axis.

Approach (fix the production code, then drop the test workaround):

1. Reproduce first with tests at 1e-6, 1e-9 and exactly 0 from the axis, for hyperbolas and ellipses, and instrument
   (temporarily) which stage drops the near-double roots. Suspects, in order: the imaginary-part filter in
   `addCandidatesFromPolynomialRoots` (almost-double real roots can come back as a conjugate pair), the
   `RESIDUAL_THRESHOLD` verification in `addCandidate` (roots only accurate to about sqrt(machine epsilon)), and the gap
   between the generic path and `addHardCaseCandidates` (`HARD_CASE_THRESHOLD` = 1e-9 applies only to the hard case).
2. Fix in `Conic`, keeping the existing structure. Chosen approach, which handles near-double roots without a new root
   solver: accept nearly real root pairs (use the real part, polished with `polishRoot`, and also the stationary point
   of the polynomial between a conjugate pair), keep the strict residual check for the normal case, but when no
   verified candidate exists fall back to the unverified candidate with the smallest residual and let the existing
   Newton projection onto the conic (final refinement loop) bring it onto the conic, then verify the final residual
   once and throw `DegenerateConicException` only if it still fails (genuinely degenerate input). Exact-axis points
   (`p1 = 0` or `p2 = 0` in the rotated frame) are routed through `addHardCaseCandidates` as the ticket suggests.
3. Add tests (1e-6, 1e-9, 0 from the axis; hyperbola and ellipse; `getShortestDistance` too), remove the
   `|px + py| < 1e-3` redraw and its comment from the random hyperbola test, run the full build.

Choices made on the user's behalf: reuse the existing Laguerre + `polishRoot` machinery instead of a new solver
(CLAUDE.md: reuse irurueta dependencies); no public API change; the fallback keeps the existing `catch (... |
RuntimeException)`/`finally` conventions untouched (this method has no `locked` flag).

Source: GitHub issue #62
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`getClosestPoint` does not throw for points near or on a symmetry axis of a non-degenerate hyperbola or ellipse." | Task 1, Task 2, Task 3 |
| 2 | "The random hyperbola test no longer needs to redraw near-axis points." | Task 4 |
| 3 | derived: tests exist for points at 1e-6, 1e-9 and exactly 0 from the axis of hyperbolas and ellipses (ticket's "Suggested approach") | Task 1, Task 3.2 |
| 4 | derived: the returned point lies on the conic and its distance matches a brute-force minimum (it is one of the nearest points), also through `getShortestDistance` | Task 1, Task 3 |
| 5 | derived: no regression in the other `ConicTest` closest-point tests and quality gates (Checkstyle, PMD, CPD, SpotBugs) and coverage stay green | Task 3.4, Task 5 |

## Current code state

- Java 21 library, Maven (no wrapper), single module, no UI. Antora docs in `docs/` (no docs page describes this
  internal numerical behaviour; `CHANGELOG.md` is updated by the release flow, not here).
- `src/main/java/com/irurueta/geometry/Conic.java`:
  - `computeClosestPointInCanonicalFrame` (~l.1013): normalizes the conic, handles circles in closed form, rotates to
    the eigen frame, builds the lambda quartic (`buildLambdaPolynomial`), calls `addCandidatesFromPolynomialRoots`
    then `addHardCaseCandidates`, throws `DegenerateConicException` if `best[0]` is NaN, then runs 3 Newton projection
    steps onto the conic.
  - `addCandidatesFromPolynomialRoots` (~l.1190): trims the polynomial, `estimateRoots` (Laguerre, with reversed
    polynomial fallback), skips roots with `|imag| > 1e-6 * max(1, |re|)`, `polishRoot`, skips poles
    (`POLE_THRESHOLD` = 1e-10), then `addCandidate(..., verify=true, ...)`.
  - `addCandidate` (~l.1380): residual check `|f(x,y)| <= RESIDUAL_THRESHOLD (1e-6) * (1 + x² + y²)`, keeps the closest.
  - `addHardCaseCandidates` (~l.1332): only when `|p_i| <= HARD_CASE_THRESHOLD (1e-9) * scale`.
  - `polishRoot` (package-private, ~l.836): safeguarded Newton, up to `MAX_NEWTON_STEPS` = 100.
- `src/test/java/com/irurueta/geometry/ConicTest.java`:
  - `getClosestPoint_whenRandomParabolasAndHyperbolas_satisfiesClosestPointProperties` (~l.1407): contains the
    `|px + py| < 1e-3` redraw (l.~1423) plus a 6-line explanatory comment to remove.
  - `getClosestPoint_whenPointIsVeryCloseToHyperbolaAxis_returnsClosestPoint` (~l.1479): 1e-5 case; helpers
    `bruteForceCurve`, `bruteForceEllipse`, `ellipse(cx, cy, ra, rb, theta, scale)`, `inhom`, `ABSOLUTE_ERROR`.
- Precedent: `.archive/implementation_plan_60.md` (introduced the redraw and the `polishRoot` hardening).
- Dependencies (`irurueta-numerical` `LaguerrePolynomialRootsEstimator`, `irurueta-algebra` `Complex`) are already
  used. If the fix needs a double-root-aware polynomial root estimator, report it at the end as a suggested issue for
  `irurueta-numerical` rather than writing a general one here.

## Implementation steps

### Group 1 — Reproduction (Parallelizable: yes, single task)

- [x] Task 1. Reproduce the failures with tests and identify the dropping stage _(java)_ — tests added in ConicTest (reproduction tests intentionally red until Group 2); Conic.java untouched (temporary logging removed); no new quality issues, license header compliant.
  - [x] Task 1.1. In `ConicTest.java` add parameterized tests (`@ParameterizedTest` over offsets `{1e-6, 1e-9, 0.0}`,
    package-private, named `getClosestPoint_whenPointIsNearHyperbolaAxis_returnsClosestPoint` etc.) for hyperbola
    `x y = 2.7` (`new Conic(0.0, 0.5, 0.0, 0.0, 0.0, -2.7)`) with point `(-2.25, 2.25 + offset)`; assert the point is on
    the conic (`k ≈ x*y`), `point.distanceTo(closest) ≈ getShortestDistance(point)`, and the distance equals
    `Math.min(bruteForceCurve(...), bruteForceCurve(... reflected ...))` within 1e-5.
  - [x] Task 1.2. Add the equivalent ellipse tests: query points on both symmetry axes of an ellipse built with
    `ellipse(cx, cy, ra, rb, theta, 1.0)` (offset from the major axis and from the minor axis, with `bruteForceEllipse`
    as reference), including a rotated and translated ellipse, and a point exactly on an axis.
  - [x] Task 1.3. Run only these tests through the `iru-gate-runner` agent (`Skill({skill: "iru-java-test", args:
    "ConicTest#getClosestPoint_whenPointIsNear*"})`); record which cases fail. Temporarily log (and then remove)
    which stage discards the candidates (imaginary filter, pole skip, residual check) so Task 2 targets the real cause.
    - Result (1.3): 4 red cases. Hyperbola x*y=2.7 offset 1e-6: DegenerateConicException (1e-9 and 0 pass via the hard case).
      Ellipse (major axis inside the evolute segment, offsets 1e-6 and 1e-9): silently wrong result, the major vertex
      (a local maximum of the distance, e.g. 3.0 instead of 1.444) is returned; exact-axis point at the centre of a
      rotated/translated ellipse throws DegenerateConicException. Dropping stage: the `addCandidate` residual check
      (near-double real roots split by ~1e-5 come back with residuals 1e-4..1e-1 > 1e-6*(1+x²+y²)); the imaginary
      filter only discarded the unrelated genuine complex pair (hyperbola) and the pole skip is not involved; the hard
      case gate (`|p_i| <= 1e-9*scale`) misses offsets of 1e-6 (and borderline 1e-9). Confirms Task 2.2/2.3.

### Group 2 — Production fix (Parallelizable: yes, single task; depends on Group 1)

- [x] Task 2. Make the closest-point computation robust near axes _(java)_ — Conic.java only; full `mvn clean install` green (4159 tests, Checkstyle/PMD/CPD/SpotBugs clean), Task 1 reproduction tests green; Group 3 will measure coverage.
  - [x] Task 2.1. (SKIPPED, not needed: Group 1 showed the imaginary filter is not the cause; no test requires it.) `Conic.addCandidatesFromPolynomialRoots`: for a conjugate pair whose imaginary part is small
    relative to the root scale (a near-double real root, e.g. `|imag| <= 1e-3 * max(1, |re|)`), also try the real part
    (polished with `polishRoot`, which already maximizes Newton progress near double roots). Keep the existing 1e-6
    filter for isolated complex roots.
  - [x] Task 2.2. (Implemented differently: `addCandidate` now projects candidates failing the residual check onto the conic with up to 10 Newton steps and accepts them if the residual then passes and the displacement is <= 1e-3 relative; garbage roots are still rejected. The existing final Newton loop and DegenerateConicException when no candidate remain.) `Conic.addCandidate`/`computeClosestPointInCanonicalFrame`: keep the strict residual check as is, but
    track the best unverified candidate (smallest residual) in a second array; if no verified candidate was found, use
    it. After the existing Newton projection loop, verify the final residual
    (`|f| <= RESIDUAL_THRESHOLD * (1 + x² + y²)`) and throw `DegenerateConicException` only if it fails or the result is
    not finite. Add Javadoc explaining why (near-double roots are accurate to about sqrt(epsilon)).
  - [x] Task 2.3. (HARD_CASE_THRESHOLD 1e-9 -> 1e-6 with Javadoc; scale now 1 + ..., since the canonical frame has unit size, fixing vanishing scale at the centre; hard case candidates are added before the root candidates so exact ties favour them.) Hard case for near/exact axis points: relax the gate in `addHardCaseCandidates` so that the hard-case
    candidates are also evaluated when `|p_i|` is below a looser relative threshold (for example 1e-6 of `scale`) in
    addition to the lambda-root candidates (both are fed to `addCandidate`, which keeps the closest), so the
    symmetric solutions at the double root are always tried. Keep `HARD_CASE_THRESHOLD` semantics documented; if it is
    changed, update its Javadoc.
  - [x] Task 2.4. Rerun Task 1's tests until green; keep method order by visibility (private helpers after public API),
    `final var` locals, no `volatile`, no Hungarian notation.

### Group 3 — Regression and edge-case tests (Parallelizable: yes, single task; depends on Group 2)

- [x] Task 3. Complete the test coverage _(java)_ — ConicTest only (80 tests, +reflection tests of addCandidate/computeClosestPointInCanonicalFrame); Conic 62 missed of 3545 instr, all new lines covered (remaining misses pre-existing or unreachable NumericalException catch/g2==0 final loop); 20 consecutive ConicTest runs green; full `mvn clean install` green (4179 tests, Checkstyle/PMD/CPD/SpotBugs clean).
  - [x] Task 3.1. Cover every new branch of Task 2 (near-double conjugate pair, unverified-candidate fallback, final
    residual failure still throwing `DegenerateConicException` for a degenerate/NaN conic, hard-case relaxed gate) with
    `methodBeingTested_whenCondition_expectedResult` tests in `ConicTest.java`.
  - [x] Task 3.2. Add `getShortestDistance` variants for 1e-6, 1e-9 and 0 offsets (hyperbola and ellipse), plus scaled
    (`scale` = -1, 3) and translated conics, since the method must be scale-independent.
  - [x] Task 3.3. Run the whole `ConicTest` through `iru-gate-runner` (`iru-java-test` with `ConicTest`) several
    times (at least 20 repetitions of the random tests, e.g. by looping the class) to check there is no new flakiness.
  - [x] Task 3.4. Check coverage of `Conic` with `iru-gate-runner` (`iru-java-coverage` with `ConicTest` and target
    class `Conic`); new lines must be covered.

### Group 4 — Remove the test workaround (Parallelizable: yes, single task; depends on Group 2)

- [x] Task 4. Drop the redraw from the random hyperbola test _(java)_ — ConicTest only (redraw and comment removed, `while`/counter replaced by `for` of 50); 200 consecutive runs green; `mvn verify` (Checkstyle/PMD/CPD/SpotBugs) clean; no production change.
  - [x] Task 4.1. In `ConicTest.getClosestPoint_whenRandomParabolasAndHyperbolas_satisfiesClosestPointProperties`
    remove the `if (Math.abs(px + py) < 1e-3) { continue; }` block and its explanatory comment, and turn the `while (n <
    50)` loop with the manual counter into a plain `for` loop of 50 iterations if the counter is no longer needed.
  - [x] Task 4.2. Run the test 200 consecutive times (`iru-gate-runner`, `iru-java-test` with that method) to confirm it
    no longer throws or flakes.

### Group 5 — Full verification (Parallelizable: yes, single task; depends on Groups 3 and 4)

- [x] Task 5. Run the full quality gates _(java)_ — Javadoc audit of Conic clean (nothing missing, javadoc build OK), license headers compliant, full `mvn clean install` BUILD SUCCESS (Checkstyle main+test, PMD, CPD, SpotBugs clean); build-info.properties restored. No missing dependency feature (optional: near-double-root-aware root estimator in irurueta-numerical).
  - [x] Task 5.1. `iru-gate-runner` with `iru-java-javadoc` for the changed `Conic` Javadoc, `iru-check-license` for new
    files (none expected), and `iru-java-code-quality` (Checkstyle, PMD, CPD, SpotBugs) for `Conic` and `ConicTest`.
  - [x] Task 5.2. `mvn clean install` (unit tests plus `verify` gates); afterwards restore
    `src/main/resources/com/irurueta/geometry/build-info.properties` with `git checkout --`.
  - [x] Task 5.3. In the final report state that no dependency feature was missing, or, if a double-root-aware polynomial
    root estimator was needed, name it as a suggested issue for `irurueta-numerical`.
