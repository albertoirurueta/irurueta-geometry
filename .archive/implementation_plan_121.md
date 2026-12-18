# Implementation Plan

## Task summary

Improve the Antora documentation (GitHub issue #121) so that every triangulator method, every lens distortion model and
every distortion estimator has a detailed page (explanation, MathJax derivation, SVG figures, Mermaid diagrams where
there are branches or loops, Java example, external references), and so that the camera model documentation explains
both `PinholeCamera` and `DistortedPinholeCamera` and how distortion is applied to a pinhole camera.

The body of issue #121 is the detailed scope (`gh issue view 121`): it lists, per page, the topics, figures and
references. This plan orders that work. **Documentation and Javadoc comments only: no behaviour change, public API
untouched, no new dependency.**

Choices made on the user's behalf:
- **Scope**: the whole issue in one branch and one pull request, as was done for #46. The groups follow the numbered
  sections of the issue, so the work can still be split into one pull request per section if preferred.
- **Stubs first**: Group 1 creates all the new pages as stubs, the navigation and the bibliography. Later tasks each own
  one page (plus figures with unique names) and never edit `nav.adoc` or `reference.adoc`, so they can run in parallel.
- **Copy first, trim later**: page tasks copy content from `triangles-polygons.adoc`, `lens-distortion.adoc` and
  `estimators.adoc` without editing them. A single later group trims the old pages, when all the copies exist.
- **Anchors**: a moved section keeps its anchor id in the new page, and the old page keeps the same id on a short
  section that links to it.
- **Figures and numbers are computed**, with throwaway programs outside the repository that call the compiled library.
  These programs are not committed.

Source: GitHub issue #121
Base branch: develop
Evidence: screenshot,text; target: pr
Evidence captures: local temporary folder (not committed)

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The 7 values of `TriangulatorMethod`, the 7 of `DistortionKind` and every distortion estimator are explained in a detailed page reachable from `nav.adoc`." | script: every page of the list below exists, is not a stub and is in `nav.adoc` | Tasks 1, 4-18, 20-25, 31 | text |
| 2 | "The camera model documentation explains `PinholeCamera` and `DistortedPinholeCamera`, when to use each one, and every step of the distorted projection and back-projection, with equations, SVG figures and Java examples." | manual: read both camera pages in the built site | Tasks 18, 19, 31 | screenshot |
| 3 | "Each of those pages has at least one SVG figure, a Java example and links to external references, plus equations and diagrams where they help." | script: count `image::`, `[source,java]`, `[stem]` and `bib-` links per page | Tasks 4-25, 31 | text |
| 4 | "Each estimation algorithm is derived from the cost function to the solution, and matches the code." | manual: compare each estimator page with its fitter class | Tasks 20-25, 31 | none |
| 5 | "Java examples compile against the public API and give the results stated in the page." | compile and run every new snippet outside the repository | Tasks 3, 4-25, 31 | text |
| 6 | "No content of the current pages is lost, and no `xref` or Javadoc link is broken." | diff review of trimmed sections; Antora log; anchor check script over the built HTML and the Javadoc URLs | Tasks 26-30, 31 | text |
| 7 | "`npm run validate:mermaid` and the Antora build finish without errors or warnings, equations and figures are checked in the generated site, and the build has no Javadoc warnings." | `npm run validate:mermaid`, `npm run build`, browser check, `mvn clean install`, `mvn javadoc:javadoc -Dshow=private` | Tasks 30, 31 | text |

## Current code state

Java 21 library, Maven without wrapper, single module. Antora site in `docs/` (`antora.yml`, `antora-playbook.yml`), with
`stem: latexmath`, Mermaid extension and 49 SVG figures in `docs/modules/ROOT/images/`. `docs/node_modules` is installed
locally, including the Mermaid validation tools. The site builds today without any warning, so any warning is new.

| Page (`docs/modules/ROOT/pages/`) | Lines | Content to copy from it |
|---|---|---|
| `triangles-polygons.adoc` | 1061 | lines 372-1009, from `#ear-clipping` to the surface methods and examples; lines 15-371 (triangles, polygons, projection) stay |
| `lens-distortion.adoc` | 385 | `#formulas` (per model), `#distorted-camera`, `#examples`; conventions, models table, tools and inverse stay |
| `estimators.adoc` | 717 | `#radial-distortion-estimators` (line 500) and `#distortion-estimators` (line 567); the rest stays |
| `pinhole-camera.adoc` | 1109 | stays; only a TIP (lines 45-49) and the introduction mention distortion |

Anchors used from other pages or Javadoc: `#delaunay`, `#incircle`, `#insertion`, `#automatic`, `#polygon-indices`,
`#alpha-shapes`, `#cocone`, `#convex-hull-3d` (triangles-polygons); `#radial-distortion-estimators`,
`#distortion-estimators` (estimators); `#rational-non-unique` (lens-distortion).

Javadoc: 18 classes in `src/main/java/com/irurueta/geometry` link to `triangles-polygons.html`. No class of
`distortion` or `distortion.estimators` links to the site.

Facts already checked against the source, to be used by the page tasks (re-read the class before writing anything else):
- `Triangulator2D.create`: `CONVEX_HULL_TRIANGULATOR` and `COCONE_TRIANGULATOR` give `DelaunayTriangulator2D`.
- `DistortionNewtonSolver`: starts at the distorted point, 2x2 Cramer step, halving down to 1e-6 of the step, fails if the
  Jacobian determinant is not positive; tolerance raised to 8 ulps.
- `RadialDistortion.undistort`: fixed point iteration, stops on the change of the radial sum (20 iterations, 1e-5).
- `KannalaBrandtDistortion`: increasing range found with 256 samples and Brent; root with safe Newton-Raphson.
- `DistortionLinearSolver`: columns scaled to unit norm, `EconomyQRDecomposer`, rank tolerance 1e-12.
- Minimum points: Brown-Conrady 3, Kannala-Brandt 4, thin prism 6, rational 6, field of view 1, division 1, radial
  `numKParams`. Robust subset: minimum + 2, or `numKParams` for the radial one.
- `RationalDistortionFitter`: starts from the Brown-Conrady fit and from a two-step linear solution (discarded when a
  denominator is not positive); Levenberg-Marquardt from each; keeps the smallest cost. Standard deviations `s / weight`.
- `FieldOfViewDistortionFitter`: minimises over `q = omega^2`; 128 grid intervals in `[0, pi - 1e-6]`; Brent root of the
  derivative; series below `q max(1, r^2) < 1e-3`; ignores radius 0 and 0.5.
- `DistortionRobustEstimator.attemptRefine`: up to 10 passes, inlier threshold factor 3, 2, 1; LMedS and PROMedS use 3
  times `max(estimated threshold, stop threshold)` as nominal. Radial refinement is a single pass.
- `DistortedPinholeCamera`: reads the intrinsics on every call; calls `camera.decompose(true, false)` when they are not
  available; does not check that points are in front of the camera.

Dependency sources (exact versions of `pom.xml`): `irurueta-numerical` 1.8.0-SNAPSHOT (its `-sources.jar` is in `~/.m2`),
`irurueta-algebra` 1.7.0, `irurueta-statistics` 1.4.2, `irurueta-sorting` 1.4.2. Local books: see
`implementation_plan_46.md`, "Local sources".

Precedents: `.archive/implementation_plan_46.md` (documentation plan, shared files first) and
`.archive/implementation_plan_116.md` (distortion estimators).

### Rules for every page task

1. Edit only the page and the new SVG files named in the task. Do not touch `nav.adoc`, `reference.adoc` or source pages.
   If a bibliography entry is missing, report it instead of adding it.
2. Keep the front matter of the stub (`:description:`, `:keywords:`, AI note). Use `stem:[...]` and `[stem]` blocks, the
   symbols of `notation.adoc` and the order of its `#section-template`. End with `== References`, `== Key classes` and
   `== Related pages`. Lines of at most 120 characters. Plain British English, as in the existing pages.
3. Copy the existing content in full, then extend it. Sections that move keep their anchor id.
4. Check each statement about the library in the source and tests of the class. If code and literature differ, document
   the code and say so. Report bugs; do not fix them.
5. Cite with `xref:reference.adoc#bib-...[]`, and say whether the source was consulted or is only cited.
6. SVG figures: `docs/modules/ROOT/images/`, style of `ear-clipping-step.svg` (`viewBox`, white background, same fonts and
   colours), no external resources or scripts, readable at 900 px, valid with `xmllint --noout`, with alternative text in
   the `image::` macro. Coordinates of curves, grids and triangulations come from the library, as explained in Task 3.
7. Mermaid: escape `<` in labels as the existing pages do, and run `npm run validate:mermaid` from `docs/`.
8. Compile and run every Java example with the harness of Task 3, and write the results that it prints.
9. Never modify `src/` in Groups 2 to 6, so unit test and coverage gates do not apply to them. Validate each group by
   building the site to a folder outside the repository (`npx antora antora-playbook.yml --to-dir <scratch>/site`) without
   warnings, and by looking at the new figures and equations in a browser.

## Implementation steps

### Group 1 — Scaffolding

Parallelizable: no — Task 2 registers the pages that Task 1 creates, and both define the anchors used by the rest.

- [x] Task 1. **Create stub pages and navigation**
  - [x] Task 1.1. Create, each with title, `:description:`, `:keywords:`, `:stem: latexmath`, the AI note and one introductory
    sentence: `triangulation.adoc`, `triangulation-ear-clipping.adoc`, `triangulation-delaunay.adoc`,
    `triangulation-constrained-delaunay.adoc`, `triangulation-convex-hull.adoc`, `triangulation-alpha-shapes.adoc`,
    `triangulation-cocone.adoc`, `triangulation-automatic.adoc`; `distortion-radial.adoc`,
    `distortion-brown-conrady.adoc`, `distortion-rational.adoc`, `distortion-kannala-brandt.adoc`,
    `distortion-field-of-view.adoc`, `distortion-thin-prism-fisheye.adoc`, `distortion-division.adoc`;
    `distorted-pinhole-camera.adoc`; `distortion-estimators.adoc`, `distortion-estimators-radial.adoc`,
    `distortion-estimators-linear.adoc`, `distortion-estimators-rational.adoc`,
    `distortion-estimators-field-of-view.adoc`, `distortion-estimators-robust.adoc`.
  - [x] Task 1.2. Put in the stubs the anchors that other pages will use: `#choosing`, `#pipeline`, `#polygon-indices`
    (`triangulation`); `#delaunay-property`, `#incircle`, `#insertion` (`triangulation-delaunay`); `#undistortion` and
    `#fold` (`lens-distortion`, added in Task 11); `#minimum-points`, `#weights`, `#linear-solver`
    (`distortion-estimators`); `#refinement`, `#covariance` (`distortion-estimators-robust`); `#projection`,
    `#back-projection` (`distorted-pinhole-camera`).
  - [x] Task 1.3. Update `nav.adoc` with the groups Triangulation, Camera model and Lens distortion, and the distortion
    estimator pages under Estimators, as in the "Proposed structure" of the issue. Each page appears once:
    `pinhole-camera.adoc` and `lens-distortion.adoc` leave "Geometric entities".
- [x] Task 2. **Extend the bibliography in `reference.adoc`**
  - [x] Task 2.1. Add entries: `bib-eberly-ear-clipping`, `bib-wikipedia-two-ears`, `bib-shewchuk-delnotes`,
    `bib-wikipedia-cdt`, `bib-barber-quickhull`, `bib-dey-cocone-software`, `bib-weng-1992`, `bib-opencv-fisheye`,
    `bib-wikipedia-distortion`, `bib-zhang-2000`, `bib-marquardt-1963`, `bib-wikipedia-brent`, with the URLs of the issue.
  - [x] Task 2.2. Add the DOI links of the issue to the existing entries that have none.
  - [x] Task 2.3. Update the "Used by" notes and the comment index at the start of the file with the new pages.
- [x] Task 3. **Prepare the harness for figures and examples, outside the repository**
  - [x] Task 3.1. In a folder of the session scratchpad, write a script that compiles and runs a Java file against
    `target/classes` (run `mvn -q compile` first, then restore `build-info.properties` with the `git checkout` command of
    `CLAUDE.md`) and the dependencies given by `mvn dependency:build-classpath`.
  - [x] Task 3.2. Write a small Java helper that samples a `Distortion` (grid and radius curve) and prints SVG paths, and
    another one that prints the triangles of a `Triangulator2D`/`3D` as SVG polygons, so all the figures look alike.
    Record the absolute folder in this task, for the following ones.
    _Done: harness in a temporary folder outside the repository (`run.sh`, `render-svg.mjs`, `helpers/fig/Svg.java`, `Curves.java`)._

### Group 2 — Triangulators (issue section 1)

Parallelizable: yes

- [x] Task 4. **`triangulation.adoc`**: overview
  - [x] Task 4.1. Comparison table of the 7 methods (input, 2D/3D, boundary kept, interior points, parameters, complexity,
    fallbacks) and decision diagram in Mermaid (`#choosing`).
  - [x] Task 4.2. Copy `#pipeline` (method selection) and `#polygon-indices`, with the warnings on the list overload, the
    cached triangles and the 2D mapping of the 3D methods.
  - [x] Task 4.3. Figure `triangulation-methods-comparison.svg`: one concave polygon and one point cloud with each method.
- [x] Task 5. **`triangulation-ear-clipping.adoc`**: copy `#ear-clipping`; add a Mermaid diagram of the scan, a worked
  example and the figure `ear-clipping-sequence.svg` (all the cuts of a polygon until n - 2 triangles). Reuse
  `ear-clipping-step.svg`.
- [x] Task 6. **`triangulation-delaunay.adoc`**: copy `#delaunay-property`, `#incircle` and `#insertion`; explain the 3D
  projection and why it is not a tetrahedralization; add an example checking empty circumcircles. Reuse
  `edge-flip-incircle.svg` and `delaunay-pipeline.svg`. Figures `delaunay-empty-circumcircles.svg`,
  `delaunay-paraboloid-lifting.svg`, `delaunay-planar-projection.svg`.
- [x] Task 7. **`triangulation-constrained-delaunay.adoc`**: copy `#constrained`; state what is not guaranteed; Mermaid
  diagram of the flip sweeps; figure `constrained-delaunay-flips.svg` (before and after, locked edges, smallest angles);
  example comparing the smallest angle with ear clipping.
- [x] Task 8. **`triangulation-convex-hull.adoc`**: copy `#convex-hull-3d`; derive 2n - 4 from Euler's formula; coplanar
  fallback; reuse `convex-hull-3d.svg`; figure `convex-hull-boundary-faces.svg`; example of the unit cube (12 triangles).
- [x] Task 9. **`triangulation-alpha-shapes.adoc`**: copy `#alpha-shapes` and its example; automatic alpha and its limits;
  reuse `alpha-shape-2d.svg`; figure `alpha-shape-circumradius.svg` (kept and discarded triangle).
- [x] Task 10. **`triangulation-cocone.adoc` and `triangulation-automatic.adoc`**
  - [x] Task 10.1. Cocone: copy `#cocone`; explain each stage, with a Mermaid diagram including the repair loop; example
    sampling a sphere or torus; reuse `cocone.svg`; figures `cocone-pole-axis.svg`, `cocone-dual-edge.svg`,
    `cocone-sharp-edge.svg`.
  - [x] Task 10.2. Automatic: copy `#automatic`; Mermaid diagram of the rules and fallback; figure
    `automatic-quad-diagonals.svg`; example with a convex and a concave quad.

### Group 3 — Distortion models (issue section 2)

Parallelizable: yes

Each model page has: formula and its origin, meaning of each parameter, un-distortion, validity range, equivalence with
COLMAP, OpenCV and the other tools, a figure with the distorted grid and the radius curve, and an example with `distort`
and `undistort`.

- [x] Task 11. **`lens-distortion.adoc`**: extend the overview
  - [x] Task 11.1. Add an introduction to barrel, pincushion and mustache distortion, how to choose a model, and which
    models contain others. Link each row of the models table to its page.
  - [x] Task 11.2. Add `#undistortion` (closed form, fixed point, damped Newton with a Mermaid diagram, one dimensional
    root) and `#fold` (Jacobian determinant, uniqueness, `DistortionException`).
  - [x] Task 11.3. Figures `distortion-barrel-pincushion-mustache.svg`, `distortion-directions.svg` (`distort`,
    `undistort`, `InverseDistortion`), `distortion-fold.svg`.
  - [x] Task 11.4. Do not delete the sections being copied by the other tasks: that is Task 27.
- [x] Task 12. **`distortion-radial.adoc`**: center and intrinsics, monotonic range, fixed point iteration and its default
  accuracy. Figure `distortion-radial.svg`.
- [x] Task 13. **`distortion-brown-conrady.adoc`**: tangential terms and lens decentering, Jacobian. Figures
  `distortion-brown-conrady.svg`, `distortion-tangential-field.svg`.
- [x] Task 14. **`distortion-rational.adoc`**: ratio of polynomials, positive denominator, `#rational-non-unique`. Figures
  `distortion-rational.svg`, `distortion-rational-non-unique.svg` (two parameter sets computed with the fitter).
- [x] Task 15. **`distortion-kannala-brandt.adoc`**: angle of the ray, equidistant projection, range of the inverse,
  90 degrees. Figures `distortion-kannala-brandt.svg`, `distortion-fisheye-angle.svg`.
- [x] Task 16. **`distortion-field-of-view.adoc` and `distortion-division.adoc`**
  - [x] Task 16.1. Field of view: both closed forms, series near zero, invariant radius 0.5. Figures
    `distortion-field-of-view.svg`, `distortion-field-of-view-curves.svg`.
  - [x] Task 16.2. Division: derivation of `distort` from the quadratic equation and choice of the root, limits for both
    signs of lambda. Figures `distortion-division.svg`, `distortion-division-curves.svg`.
- [x] Task 17. **`distortion-thin-prism-fisheye.adoc`**: fisheye plane, thin prism terms, Newton in that plane, relation with
  Kannala-Brandt. Figures `distortion-thin-prism-fisheye.svg`, `distortion-thin-prism-terms.svg`.

### Group 4 — Camera model (issue section 3)

Parallelizable: yes

- [x] Task 18. **`distorted-pinhole-camera.adoc`**
  - [x] Task 18.1. Copy `#distorted-camera` and its example from `lens-distortion.adoc`. Explain the four steps of
    `project` with the equations of the issue, and the inverse path of `backProject`.
  - [x] Task 18.2. Explain why distortion acts between the pose and the intrinsic parameters, why the class does not
    extend `Camera`, and the behaviour listed in the issue (normalised models, decomposition of the wrapped camera, no
    check of the side of the camera, exceptions, use with the camera estimators).
  - [x] Task 18.3. Figures `distorted-camera-geometry.svg`, `distorted-camera-pipeline.svg`,
    `distorted-camera-grid.svg` (no distortion, barrel and pincushion).
  - [x] Task 18.4. The five examples of the issue. The first one must give (400, 200) with `PinholeCamera` and about
    (399.721, 200.139) with `DistortedPinholeCamera`.
- [x] Task 19. **`pinhole-camera.adoc`**
  - [x] Task 19.1. Introduce both classes at the start, with the comparison table of the issue.
  - [x] Task 19.2. Replace the TIP of lines 45-49 with a section `[#lens-distortion]`: what it is, where it acts, the figure
    `pinhole-camera-distortion.svg`, a short example and a link to the new page. Mention all the models.
  - [x] Task 19.3. Update the `:description:`, `:keywords:`, `Key classes` and `Related pages`.

### Group 5 — Distortion estimators (issue section 4)

Parallelizable: yes

- [x] Task 20. **`distortion-estimators.adoc`**: overview
  - [x] Task 20.1. Cost function and meaning of the weights; `#minimum-points`, derived from the radial and perpendicular
    equations of each point; `#linear-solver` (column scaling, QR, rank); `#weights` (50 largest by default).
  - [x] Task 20.2. How to obtain normalised correspondences from pixels, with an example; Mermaid diagram from the kind to
    its algorithm. Figures `distortion-estimation-residuals.svg`, `distortion-radial-perpendicular.svg`.
- [x] Task 21. **`distortion-estimators-radial.adoc`**: copy the non-robust part of `#radial-distortion-estimators`; derive
  the two rows of each point; different radii; `setLMSESolutionAllowed`; weighted version with an example. Figure
  `distortion-estimation-radii.svg`.
- [x] Task 22. **`distortion-estimators-linear.adoc`**: design matrices of Brown-Conrady, Kannala-Brandt, thin prism fisheye
  and division; why the last one minimises an algebraic residual; an example per model. Figure
  `distortion-estimation-algebraic-residual.svg`.
- [x] Task 23. **`distortion-estimators-rational.adoc`**: both starting points, Levenberg-Marquardt with its derivatives,
  scaling of the residuals, choice of the result, non-unique parameters; Mermaid diagram; example comparing distorted
  points. Figure `distortion-estimation-rational-starts.svg`.
- [x] Task 24. **`distortion-estimators-field-of-view.adoc`**: `q = omega^2`, grid, Brent, series, ends of the range,
  points without information; example. Figure `distortion-estimation-fov-cost.svg`.
- [x] Task 25. **`distortion-estimators-robust.adoc`**
  - [x] Task 25.1. Copy the robust parts of both sections of `estimators.adoc`. Link to it for the theory, and explain
    subset sizes, residual, thresholds and units, and quality scores. Check the statements on the robust methods in the
    sources of the declared version of `irurueta-numerical`.
  - [x] Task 25.2. `#refinement` (single pass or up to 10 passes, with the existing Mermaid diagram) and `#covariance`.
  - [x] Task 25.3. Table to choose a method, and an example of each of the five with outliers. State results as bounds,
    because the sampling cannot be seeded. Figure `distortion-estimation-outliers.svg`.

### Group 6 — Trim the old pages and integrate the site (issue section 5)

Parallelizable: no — the tasks share links between pages, and Task 29 needs the final anchors.

- [x] Task 26. **`triangles-polygons.adoc`**: first compare each section with its copy; then replace lines 372-1009 with a
  short section per old anchor linking to the new page. Update its description, keywords, references, key classes and
  related pages.
- [x] Task 27. **`lens-distortion.adoc`**: same for `#formulas` (one link per model), `#rational-non-unique` and
  `#distorted-camera`. Keep conventions, models table, tools, `#inverse` and a short `#examples`.
- [x] Task 28. **`estimators.adoc`**: same for `#radial-distortion-estimators` and `#distortion-estimators`. Check the
  statements on `irurueta-numerical` against the declared version and correct the cited version.
- [x] Task 29. **Links, home page and release notes**
  - [x] Task 29.1. Point the `xref`s of `voronoi-diagrams.adoc`, `points-lines-planes.adoc`, `boxes-kdtrees.adoc`,
    `whats-new.adoc` and `reference.adoc` to the new pages where the content moved.
    Link `distorted-pinhole-camera.adoc` from `pinhole-camera-estimators.adoc`.
  - [x] Task 29.2. `index.adoc`: add lens distortion, `DistortedPinholeCamera`, the distortion estimators, all the
    triangulation pages and the package `com.irurueta.geometry.distortion`.
  - [x] Task 29.3. `notation.adoc`: add the symbols of the new pages if they are missing.
  - [x] Task 29.4. Add an entry for #121 to `whats-new.adoc` (Unreleased) and `CHANGELOG.md` (`## [Unreleased]`).

### Group 7 — Javadoc

Parallelizable: yes

- [x] Task 30. **Update Javadoc links and comments, without code changes** _(java)_
  - [x] Task 30.1. In the 18 classes that link to `triangles-polygons.html`, link each triangulator to its page, and
    `Triangulator2D`, `Triangulator3D` and `TriangulatorMethod` to `triangulation.html`. `Triangle3D`, `Polygon2D`,
    `Polygon3D` and `PlanarProjection` keep the current page.
  - [x] Task 30.2. Add links to the new pages in the classes of `distortion` and `distortion.estimators`, in both
    `package-info.java` files, and in `DistortionRefiner` and `RadialDistortionRefiner`, with the format
    `https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/<page>.html`.
  - [x] Task 30.3. In `LMSERadialDistortionEstimator`, replace "only the 6 first correspondences" (3 places) with the first
    `numKParams` correspondences, and correct the sentence of the class that always asks for at least 2 points.
  - [x] Task 30.4. Run `mvn clean install` and `mvn javadoc:javadoc -Dshow=private` (through the `iru-gate-runner` agent),
    without warnings, then restore `build-info.properties`. No new tests: only comments change.

### Group 8 — Final verification

Parallelizable: yes

- [x] Task 31. **Verify the whole site and finish the documentation**
  - [x] Task 31.1. Run `/iru-update-docs` limited to checking that nothing of this branch is missing from the site; it must
    not rewrite the new pages.
  - [x] Task 31.2. Build the site outside the repository without warnings, and run `npm run validate:mermaid`.
  - [x] Task 31.3. Check with a script over the built HTML: every internal link and anchor, every Javadoc URL that points to
    the site, every image, and the contents per page required by criteria 1 and 3.
  - [x] Task 31.4. Open every new page in a browser and check equations, figures and diagrams.
  - [x] Task 31.5. Run again all the Java examples, and compare the trimmed sections with `git show origin/develop:<page>` so that no
    content is lost.
  - [x] Task 31.6. `git status`: only documentation, Javadoc, `CHANGELOG.md` and the plan changed.
