# Implementation Plan

## Task summary

Improve the documentation that explains the algorithms of the library (GitHub issue #46). Today the Antora site
describes the geometric entities well in places, but several algorithms are explained only briefly or by pointing at
code examples (estimating transformations, camera estimation, triangulation, point/line/plane fits, rotations,
KD-trees, robust estimation), and ~130 classes cite no source in their Javadoc. The ticket asks to:

- explain each algorithm in detail **from a mathematical point of view**, in Antora pages, with MathJax equations and
  derivations/proofs, Mermaid diagrams and (preferably SVG) figures, plus code examples that use library classes (or
  other irurueta dependencies);
- cover: lines from points, conics/quadrics from points/lines/planes, planes, points where lines/planes meet,
  tangent and closest points/lines/planes to conics and quadrics, transformations from point/line/plane
  correspondences, pinhole camera decomposition, projection and back-projection, camera estimation, triangulation
  (ear clipping and Delaunay), etc.;
- use the repository's code/comments/references, the PhD thesis (`docs/modules/ROOT/attachments/irurueta-phd-thesis.pdf`)
  or any online source;
- make the Javadoc of classes implementing a well-known algorithm mention it (author, paper, Wikipedia link, ...).

The issue body (already updated with a task checklist and a source map) is the detailed scope; this plan turns it
into ordered, dependency-aware task groups. Documentation and Javadoc only: **no behavior change**, public API
untouched.

Choices made (with the user or on the user's behalf):
- **Scope**: the whole issue in one plan/branch/PR (chosen by the user), grouped so `iru-code` runs it group by group.
- **Shared files first**: `nav.adoc` and `reference.adoc` are edited by many pages, so Group 1 registers every new
  bibliography entry (`[[bib-…]]` anchor) and the notation page *before* the page-level tasks, which then only
  `xref:reference.adoc#bib-…[]` and never touch those two files. That is what makes Group 2 safely parallel.
- **Page conventions**: keep the existing page front matter (`:description:`, `:keywords:`, the "documentation was
  generated with the assistance of AI" NOTE), inline math as `stem:[…]` and display math in `[stem]` blocks
  (`latexmath` with `ams` tags and `boldsymbol` configured in `docs/antora-playbook.yml`), `[#anchor]` on sections,
  and the closing `== References`, `== Key classes`, `== Related pages` sections.
- **Algorithm section template** (from the issue): problem statement → degrees of freedom and minimal sample →
  derivation/proof → degenerate configurations (mapped to the exception the code throws) → numerical considerations
  → complexity → where it lives in code → short code example → references.
- **Accuracy rule**: every statement about library behavior (minimal sample size, residual, normalization, exception,
  tolerance, fallback) is checked against the source and test of the named class before it is written; mathematical
  statements are checked against the cited source (thesis, books, papers). Only sources actually consulted are cited
  (same rule as `.archive/implementation_plan_43.md`). If code and literature disagree, document what the code does
  and flag the difference in the page.
- **Figures**: new SVGs go in `docs/modules/ROOT/images/` in the style of the existing ones (hand-written SVG, no
  external tools), each task using file names unique to it; Mermaid only for flows/decision diagrams and it must pass
  `npm run validate:mermaid`.
- **Code examples** are copied from/checked against the current public API by compiling them in a scratch class
  outside the repository (no new tests, since nothing in `src/` changes behavior); examples that cannot be compiled
  against the API are not published.
- **Javadoc** changes are comments only, wording follows the style already used (e.g. `DelaunayEngine`'s class
  Javadoc), plain `{@code}`/`<a href>` links (no new dependency), and respect Checkstyle/PMD/CPD rules of the build.
  Every new literature reference also exists in `reference.adoc` (Group 1).
- **Dependencies**: no new algorithms are written. `CLAUDE.md` asks to report missing/limited dependency features;
  while documenting, any case where an algorithm is implemented here although a dependency could provide it (or a
  dependency was worked around) is noted in the page and reported to the user at the end (candidate GitHub issues in
  `irurueta-algebra`/`irurueta-numerical`).
- `irurueta-numerical` 1.7.2 sources are not in `~/.m2` (only 1.7.1); tasks that must read them (robust estimators,
  Levenberg–Marquardt) first fetch the 1.7.2 `-sources.jar` (or ask the user) and unzip it in the scratchpad; the
  1.7.1 jar may be used meanwhile only if the relevant classes are verified unchanged.

Source: GitHub issue #46
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

The ticket states no explicit checklist of acceptance criteria; they are derived from its request.

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | derived: every algorithm family named in the ticket (lines/planes/points from correspondences, conics/quadrics, tangent and closest points/lines/planes, transformations from points/lines/planes, camera decomposition, projection/back-projection, camera estimation, ear-clipping and Delaunay triangulation) is explained in the Antora docs from a mathematical point of view, with derivations rather than a pointer to code examples | Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 9 |
| 2 | derived: related algorithms the ticket covers with "etc." (rotations, KD-trees, robust estimation, refinement) are documented to the same level | Task 5, Task 6, Task 8, Task 10, Task 11 |
| 3 | derived: equations use MathJax, and concepts are clarified with SVG figures and/or Mermaid diagrams; the pages render and Mermaid validates | Task 1, Task 3 – Task 11, Task 19 |
| 4 | derived: code examples using library (or irurueta dependency) classes accompany the mathematical explanation and compile against the current API | Task 3 – Task 11, Task 19 |
| 5 | derived: classes implementing a well-known algorithm cite it in their Javadoc (author, paper, Wikipedia link, ...), and each cited source exists in `reference.adoc` | Task 2, Task 12, Task 13, Task 14, Task 15, Task 16, Task 17 |
| 6 | derived: sources named in the ticket (repository code/references, PhD thesis, books/online sources) are used and listed in `reference.adoc`, with a consistent notation across pages | Task 1, Task 2 |
| 7 | derived: the docs site builds, Mermaid validates, `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs) still passes, and release notes record the change | Task 18, Task 19 |

## Current code state

Project: Java 21 library, Maven (no wrapper), single module; Antora docs in `docs/` (component `irurueta-geometry`,
`docs/antora.yml`, playbook `docs/antora-playbook.yml`, scripts in `docs/package.json`: `build`, `search:index`,
`validate:mermaid`). Math via `@djencks/asciidoctor-mathjax` (`stem: latexmath`, `mathjax-tex-tags: ams`,
`mathjax-tex-packages: ams boldsymbol`), Mermaid via `@sntke/antora-mermaid-extension`. Repository host: GitHub.
`docs/node_modules` is present locally. No `.ui-quality.yml`, no UI.

Pages in `docs/modules/ROOT/pages/` (lines / approx. math blocks) and where they stand:

| Page | Lines | Notes for this plan |
|---|---|---|
| `points-lines-planes.adoc` | 359 / ~34 | duality, signed distance, join/meet; no proofs for 3D lines/planes |
| `point-line-plane-estimators.adoc` | 322 / ~7 | shallow: mostly code; fits not derived |
| `conics-quadrics.adoc` | 643 / ~115 | duality, closest point, line–conic intersection exist; missing classification, shape extraction, plane–quadric intersection/tangency |
| `conic-quadric-estimators.adoc` | 356 / ~17 | "why 5/9", SVD null-space; few derivations, no degeneracy analysis |
| `transformations.adoc` | 589 / ~86 | hierarchy, invariants, strata |
| `transformation-estimators.adoc` | 597 / ~73 | Kabsch, metric from lines/planes (#74), DLT covered; affine and refiners thin |
| `rotations.adoc` | 99 / ~2 | shallow |
| `pinhole-camera.adoc` | 674 / ~65 | decomposition, center, cheirality, projection/back-projection present |
| `pinhole-camera-estimators.adoc` | 377 / ~37 | DLT ok; EPnP/UPnP and refiners barely explained |
| `triangles-polygons.adoc` | 191 / ~2 | ear clipping and Delaunay only in prose |
| `boxes-kdtrees.adoc` | 82 / ~1 | shallow |
| `estimators.adoc` | 271 / ~17 | RANSAC/LMedS/MSAC/PROSAC/PROMedS without derivations |
| `reference.adoc` | 350 | bibliography with `[[bib-…]]` anchors (hartley-zisserman, phd-report, numerical-recipes, orourke, diebel, sola-arxiv, shepperd, kabsch, penate-sanchez-upnp, lepetit-epnp, fischler-bolles, torr-zisserman-mlesac, chum-matas-prosac, eberly-point-ellipse, mei-ear-clipping, openflipper-newell, nr-delaunay, wikipedia-*, mathworld-*, …) |
| `index.adoc`, `installation.adoc`, `whats-new.adoc` | – | `whats-new.adoc` has `== Unreleased`; `CHANGELOG.md` has `## [Unreleased]` |

Navigation is `docs/modules/ROOT/nav.adoc` (Geometric entities / Estimators / Reference). 22 SVG figures exist in
`docs/modules/ROOT/images/` (e.g. `pinhole-camera.svg`, `camera-decomposition.svg`, `conic-closest-point.svg`,
`triangle-polygon.svg`, `robust-consensus.svg`).

Javadoc: ~130 non-generated classes in `src/main/java/com/irurueta/geometry/{,estimators,refiners}` contain no
literature reference (full list in the issue, task 9). Classes that already cite sources and set the style to follow:
`DelaunayEngine`, `Quaternion`, `MatrixRotation3D`, `RotationUtils`, `Conic`, `Quadric`, `Triangle2D`, `Ellipse`,
`EPnPPointCorrespondencePinholeCameraEstimator`, `UPnPPointCorrespondencePinholeCameraEstimator`,
`EuclideanTransformation2D/3DEstimator`, `MetricTransformation3DEstimator`, `PlaneCorrespondenceMetricTransformation3DEstimator`.

Dependencies (`pom.xml`): `irurueta-algebra` 1.5.0 (SVD, RQ, QR, LU, Cholesky, `Matrix`), `irurueta-numerical` 1.7.2
(robust estimators, `LevenbergMarquardtMultiDimensionFitter`, `LaguerrePolynomialRootsEstimator`),
`irurueta-statistics` 1.4.1, `irurueta-sorting` 1.4.1.

Local sources (see issue 46, "Sources to check"):
- Thesis `docs/modules/ROOT/attachments/irurueta-phd-thesis.pdf` (309 pages; PDF page = printed page + 12): §1.2–1.4
  (pp. 2–43) homogeneous geometry, conics/quadrics, strata; §2.2–2.9 (pp. 44–88) camera, decomposition, cheirality,
  DLT, RANSAC, triangulation, back-projection; §3.2.5 (pp. 109–124) Sampson/Gold Standard.
- Hartley & Zisserman 2nd ed.: `~/MERIT/PhD Thesis/Hartley - Multiple View Geometry in Computer Vision, 2ed,OUP,2003_672.pdf`
  (ch. 2–8, 21, 22.1, app. 4–6).
- Numerical Recipes 3rd ed.: `~/MERIT/books/NUMERICAL.RECIPES.-.The.Art.of.Scientific.Computing.-.Third Edition(2007).C++.Cambridge.Press.pdf`
  (§2.6 SVD, §11 eigensystems, §15.5 Levenberg–Marquardt, §21.1–21.6 geometry/Delaunay).
- `~/libros`: `springer/2008_Book_ComputationalGeometry.pdf` (de Berg et al.), `springer/2011_Book_ComputerVision.pdf`
  (Szeliski), `Golub_VanLoan.Matr_comp_3ed.pdf`, `springer/2006_Book_NumericalOptimization.pdf` (Nocedal–Wright).
  Read PDFs with PyMuPDF (`import fitz`; `pdftoppm` is not installed so the Read tool cannot render PDFs).
- Not available locally: O'Rourke, *Computational Geometry in C*; Faugeras & Luong (cite from published editions only
  if the content was actually checked, otherwise do not cite).

Precedent plans in `.archive/`: `implementation_plan_43.md` (Delaunay: how NR and Mei et al. were cited, "cite only
what was consulted"), `implementation_plan_39.md` (docs + code + acceptance table), `implementation_plan_74.md`
(latest docs-heavy plan: metric transformation from lines/planes).

Validation for documentation groups (instead of the unit-test/coverage gates, since `src/` does not change):
build the site from `docs/` (`npm run build`, then `npm run search:index` if the pipeline needs it) with no Antora
warnings about unresolved `xref`/images, `npm run validate:mermaid`, and a visual check of every new equation/figure
in the built HTML under `docs/build/site/`. `docs/build/` is generated output: do not commit differences in it unless
it is already tracked (check `git status` after a build). Validation for the Javadoc group: `mvn clean install`
(Checkstyle, PMD, CPD, SpotBugs, tests); afterwards `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`
(never commit that file).

## Implementation steps

### Group 1 — Shared scaffolding (notation page, bibliography)

Parallelizable: yes (Task 1 edits `notation.adoc`, `nav.adoc`, `index.adoc`; Task 2 edits only `reference.adoc`).

- [x] Task 1. Add a Notation page and the algorithm-section template
  - [x] Task 1.1. Create `docs/modules/ROOT/pages/notation.adoc` (front matter `:description:`/`:keywords:` and the AI-assistance NOTE like the other pages) defining the symbols used everywhere: bold lower case vectors, bold upper case matrices, homogeneous vs inhomogeneous coordinates, `\simeq` equality up to scale, `[\mathbf{a}]_\times`, `\|\cdot\|`, `\mathbf{A}^{\mathsf T}`, `\mathbf{A}^{-\mathsf T}`, `\mathbf{A}^+`, stacked-matrix and `\operatorname{vec}` conventions, singular value decomposition `\mathbf{U}\mathbf{\Sigma}\mathbf{V}^{\mathsf T}` and the "right singular vector of the smallest singular value" phrase, and how library names map to math symbols (e.g. `Conic` ↔ stem:[\mathbf{C}], `DualConic` ↔ stem:[\mathbf{C}^*], `PinholeCamera` ↔ stem:[\mathbf{P}]). Check the symbols already used in `transformations.adoc`, `conics-quadrics.adoc` and `pinhole-camera.adoc` and adopt them, not new ones.
  - [x] Task 1.2. In the same page document the section template (problem → degrees of freedom/minimal sample → derivation → degenerate configurations → numerical considerations → complexity → where it lives in code → example → references) so later contributors follow it, and a short "how to read the proofs" paragraph (what is proved, what is cited).
  - [x] Task 1.3. Add `xref:notation.adoc[]` to `docs/modules/ROOT/nav.adoc` (before "Geometric entities") and a link from `index.adoc` ("Next steps" or "Core concepts").
  - Done: created `docs/modules/ROOT/pages/notation.adoc`; `nav.adoc` and `index.adoc` link it. Docs-only, no src/ change; site build (`npm run build`) has no Antora warnings.
- [x] Task 2. Register every new bibliography entry in `docs/modules/ROOT/pages/reference.adoc`
  - [x] Task 2.1. Add, under the existing sections (Books / Papers / Web resources and code) and with `[[bib-…]]` anchors in the existing style, **only the sources that will actually be consulted** by Tasks 3–17 and that are not already listed: de Berg et al. *Computational Geometry* 3rd ed.; Szeliski *Computer Vision*; Golub & Van Loan *Matrix Computations* 3rd ed.; Nocedal & Wright *Numerical Optimization* 2nd ed.; Hartley "In defense of the eight-point algorithm" (1997); Umeyama (1991); Rousseeuw "Least median of squares regression" (1984); Meisters "Polygons have ears" (1975); Lawson (1977); Bowyer (1981) / Watson (1981); Chew "Constrained Delaunay triangulations" (1987); Shewchuk "Robust adaptive floating-point geometric predicates" (1997); Bentley (1975); Friedman–Bentley–Finkel (1977); Wikipedia pages for Rodrigues' rotation formula, Shoelace formula, Delaunay triangulation, Polygon triangulation, k-d tree, Levenberg–Marquardt, RQ decomposition; the thesis chapter references by section. Verify each bibliographic detail (authors, title, venue, year, pages/DOI) against the consulted source or a reliable online record before adding it; drop any entry whose details cannot be verified.
  - [x] Task 2.2. For entries already present (Hartley & Zisserman, Numerical Recipes, thesis, Kabsch, EPnP, UPnP, RANSAC, MLESAC, PROSAC, Mei, Eberly, Newell/OpenFlipper, Sola, Shepperd, Diebel), add where useful the edition/chapter pointers (e.g. which chapters of Hartley & Zisserman are used for which page) without changing existing anchors (other pages link to them).
  - [x] Task 2.3. Record, in a short comment at the top of the bibliography section or in the commit description, the final list of new anchors, so Tasks 3–17 reference exactly those.
  - Done: `reference.adoc` has 22 new `bib-` anchors (list in the comment above `=== Books`); H&Z and NR chapter-map rows added, existing anchors unchanged. DOI/volume/pages checked against Crossref; books against local front matter or Open Library. Docs-only, no src/ change.

### Group 2 — Algorithm documentation pages

Parallelizable: yes — every task edits its own pages and its own new SVG files; `nav.adoc` and `reference.adoc` are not
edited here (Group 1), cross-links between pages use only existing page names/anchors. Each task follows the section
template of Task 1.2 and the accuracy rule in the Task summary. Validation runs once for the group after all tasks.

- [x] Task 3. Points, lines and planes: geometry and estimators (issue task 1) — files `points-lines-planes.adoc`, `point-line-plane-estimators.adoc`, new `docs/modules/ROOT/images/{line-join-meet,plane-three-intersection,least-squares-line-fit}.svg` (or similar unique names)
  - [x] Task 3.1. In `points-lines-planes.adoc`: derive line through two points and intersection of two lines as cross products from the incidence `\mathbf{l}^{\mathsf T}\mathbf{x}=0`; signed distance and closest point of `Line2D`; `Plane` from three points / point+normal, `Plane.intersection` (three planes → point, two planes → `Line3D`), `signedDistance`, `closestPoint`; `Line3D` as the intersection of two planes (direction, `closestPoint`, `getDistance`, intersection with a plane). Check each against `Line2D`, `Line3D`, `Plane`, `Point2D/3D` source and the exceptions they throw (`CoincidentPointsException`, `CoincidentLinesException`, `CoincidentPlanesException`, `ParallelPlanesException`, `ColinearPointsException`, `CoplanarPointsException`). Sources: thesis §1.2.1–1.2.4 (pp. 2–6) and §1.3.1–1.3.4 (pp. 13–15), Hartley & Zisserman ch. 2.2 and 3.2.
  - [x] Task 3.2. In `point-line-plane-estimators.adoc`: derive the least-squares fit of a line (`Line2DRobustEstimator`) and a plane (`PlaneRobustEstimator`) to *n* points and of the point where *n* lines/planes meet (`Point2DRobustEstimator`, `Point3DRobustEstimator`): stack incidence equations, prove that the minimizer of `\|\mathbf{A}\mathbf{x}\|` subject to `\|\mathbf{x}\|=1` is the right singular vector of the smallest singular value; algebraic vs geometric residual and which one each robust estimator scores with; minimal samples and degenerate configurations; refiners `Point2DRefiner`/`Point3DRefiner`/`Homogeneous*Refiner`/`HomogeneousPointGauge` (cost function, parametrisation, gauge fixing of homogeneous coordinates). Sources: Hartley & Zisserman app. 5 (pp. 588–596) and §4.1, Golub & Van Loan (SVD/total least squares), NR §2.6.
  - [x] Task 3.3. Add at least one SVG (geometric construction: join/meet, or least-squares fit with residuals) and runnable-looking code examples using `Line2D`, `Plane`, `Line2DRobustEstimator`/`PlaneRobustEstimator`/`Point3DRobustEstimator` (compile-checked in a scratch class); refresh the page `== References`, `== Key classes`, `== Related pages`.
- [x] Task 4. Conics, quadrics and their estimators (issue task 2) — files `conics-quadrics.adoc`, `conic-quadric-estimators.adoc`, new `docs/modules/ROOT/images/{conic-classification,quadric-plane-intersection,conic-fit-design-matrix}.svg` (unique names)
  - [x] Task 4.1. In `conics-quadrics.adoc`: classification (`ConicType`: signs of the determinant of the 3×3 matrix and of the 2×2 quadratic part → ellipse/circle/hyperbola/parabola and degenerate cases; the equivalent for quadrics: check `Quadric`/`BaseQuadric` source for which types the library distinguishes); extraction of shape parameters (`Ellipse`/`Circle`/`Sphere`/`Ellipsoid`: center, semi-axes, orientation from the eigen-decomposition of the quadratic part — check how the code does it and which dependency routine it calls); tangent line at a point of a conic (`\mathbf{l}=\mathbf{C}\mathbf{x}`) and tangent plane of a quadric (`\boldsymbol{\pi}=\mathbf{Q}\mathbf{X}`), polar line/plane of an exterior point, tangency through the dual (`\mathbf{l}^{\mathsf T}\mathbf{C}^*\mathbf{l}=0`, `\boldsymbol{\pi}^{\mathsf T}\mathbf{Q}^*\boldsymbol{\pi}=0`); plane–quadric intersection and tangency (thesis §1.3.6.1–1.3.6.2, pp. 29–32 PDF) next to the existing line–conic intersection; transformation of conics/quadrics and duals with proof (`\mathbf{C}'=\mathbf{H}^{-\mathsf T}\mathbf{C}\mathbf{H}^{-1}`, `\mathbf{C}^{*\prime}=\mathbf{H}\mathbf{C}^*\mathbf{H}^{\mathsf T}`, 3D analogue). Confirm each claim against `Conic`, `DualConic`, `Quadric`, `DualQuadric`, `Ellipse`, `Ellipsoid` and the exceptions `DegenerateConicException`, `DegenerateQuadricException`, `NoIntersectionException`, `NotLocusException`.
  - [x] Task 4.2. Deepen the existing closest-point derivations (`Conic.getClosestPoint`, `Quadric.getClosestPoint`): Lagrange multipliers, reduction to a polynomial/rational equation in the multiplier, how roots are obtained (check whether `LaguerrePolynomialRootsEstimator` or a bracketed estimator is used), handling of repeated and null eigenvalues (`NULL_EIGENVALUE_THRESHOLD`, `REPEATED_EIGENVALUE_THRESHOLD` and the minimum-denominator constant in `Quadric`), relation to Eberly's method. Sources: PRs #47/#51 (and `.archive/implementation_plan_40.md`, `_42.md`), Eberly (already in the bibliography), Nocedal & Wright ch. 12.
  - [x] Task 4.3. In `conic-quadric-estimators.adoc`: derive the design matrix of `ConicRobustEstimator`/`DualConicRobustEstimator` (5 points / 5 lines), `QuadricRobustEstimator`/`DualQuadricRobustEstimator` (9 points / 9 planes), `CircleRobustEstimator` (3 points) and `SphereRobustEstimator` (4 points); rank conditions and degeneracies (e.g. 4 colinear points, 8 co-quadric points), residual choice, symmetrisation/normalisation of the result, and the SVD null-space proof. Check against the sources of those classes and their minimal-sample constants.
  - [x] Task 4.4. Add SVGs and compile-checked examples (fit a conic from points, closest point to an ellipse, tangent line, plane–quadric intersection); refresh references/key classes/related pages.
- [x] Task 5. Rotations and transformations (issue task 3, entity side) — files `rotations.adoc`, `transformations.adoc`, new `docs/modules/ROOT/images/{rotation-composition,quaternion-slerp}.svg` (unique names)
  - [x] Task 5.1. Expand `rotations.adoc`: `Rotation2D`; `MatrixRotation3D`, `AxisRotation3D`, `Quaternion` and the Euler/roll-pitch-yaw conventions the code uses (verify the exact convention in `Quaternion`, `MatrixRotation3D`, `RotationUtils`); derivation of Rodrigues' formula; quaternion product and conversions (Shepperd's matrix→quaternion), composition and inversion; the interpolation `Quaternion` implements (it documents a linear interpolation — check whether spherical interpolation exists before writing about slerp); the Jacobians `Quaternion`/`RotationUtils` provide (Solà). Sources: Diebel, Solà, Shepperd (already in the bibliography), NR §21.5, Szeliski §2.1.
  - [x] Task 5.2. In `transformations.adoc`: inverse and composition per transformation type; how points, lines, planes, conics, quadrics and cameras transform with short proofs (`\mathbf{l}'=\mathbf{H}^{-\mathsf T}\mathbf{l}` etc.); verify the "From theory to code" section against `Transformation2D/3D`, `TransformationMatrixHelper`, `AffineParameters2D/3D`.
  - [x] Task 5.3. SVGs, compile-checked examples, references/key classes/related pages.
- [x] Task 6. Transformation estimators and refiners (issue task 3, estimator side) — file `transformation-estimators.adoc`, new `docs/modules/ROOT/images/{kabsch-procrustes,homography-dlt-normalization,refinement-pipeline}.svg` (unique names)
  - [x] Task 6.1. Euclidean/metric from points: complete the Kabsch/Umeyama derivation (centering, cross-covariance SVD, reflection correction `\operatorname{diag}(1,1,\det(\mathbf{U}\mathbf{V}^{\mathsf T}))`, scale estimate, minimal samples 2 in 2D and 3 in 3D) checked against `EuclideanTransformation2D/3DEstimator`, `MetricTransformation2D/3DEstimator`; keep (and cross-check) the existing "metric from lines/planes" derivation from #74. Sources: Kabsch (in bibliography), Umeyama, Golub & Van Loan (orthogonal Procrustes), NR §2.6, Szeliski §6.1.
  - [x] Task 6.2. Affine from points (3 in 2D, 4 in 3D) and from lines/planes: linear system, minimal samples, degeneracies; check the closed forms inlined in the `PointCorrespondenceAffineTransformation2D/3DRobustEstimator`, `LineCorrespondenceAffineTransformation2DRobustEstimator`, `PlaneCorrespondenceAffineTransformation3DRobustEstimator` classes.
  - [x] Task 6.3. Projective (DLT) from points and from lines/planes (via duality), 4/5 minimal samples, Hartley normalization (`Point2DNormalizer`, `Point3DNormalizer`) with the proof of why it improves conditioning (Hartley 1997, Hartley & Zisserman §4.4 pp. 104–109); keep the existing section but add the missing proofs.
  - [x] Task 6.4. Refiners (`*TransformationRefiner`, `LineCorrespondence*Refiner`, `PlaneCorrespondence*Refiner`): Levenberg–Marquardt (`LevenbergMarquardtMultiDimensionFitter`), parametrisation per transformation, residual definition, Gold Standard (thesis §3.2.5.2 pp. 128–136 PDF; Hartley & Zisserman §4.3, §4.5, app. 6; NR §15.5; Nocedal & Wright ch. 10), covariance of the result when the code computes it. Read the `irurueta-numerical` sources for what the fitter actually does.
  - [x] Task 6.5. SVGs, compile-checked examples (estimate a `MetricTransformation3D`, a homography), refresh references/key classes/related pages.
- [x] Task 7. Pinhole camera (issue task 4) — file `pinhole-camera.adoc`, new `docs/modules/ROOT/images/{rq-decomposition,backprojection-cone}.svg` (unique names)
  - [x] Task 7.1. Add the missing proofs where only results are stated: RQ decomposition of the left 3×3 block (`RQDecomposer`) and the sign normalisation that makes the diagonal of `\mathbf{K}` positive; camera center by SVD, algebraically and for finite cameras (thesis §2.3.1, pp. 66–70 PDF); principal and axis planes, vanishing points, principal point, principal axis and camera sign (§2.3.2–2.3.5); depth and cheirality (§2.4; Hartley & Zisserman ch. 6 pp. 153–177 and ch. 21 pp. 515–532). Verify against `PinholeCamera`, `PinholeCameraIntrinsicParameters`, `Camera`, `CameraType`.
  - [x] Task 7.2. Projection and back-projection of points (ray), lines (plane `\mathbf{P}^{\mathsf T}\mathbf{l}`), conics (cone `\mathbf{P}^{\mathsf T}\mathbf{C}\mathbf{P}`) and dual quadrics (`\mathbf{C}^*=\mathbf{P}\mathbf{Q}^*\mathbf{P}^{\mathsf T}`), including what is lost and the relation with the absolute conic (IAC/DIAC) (thesis §2.7–2.8; Hartley & Zisserman ch. 8 pp. 195–213). Check which of these `PinholeCamera` exposes (`project`, `backProject` overloads).
  - [x] Task 7.3. SVGs, compile-checked examples (decompose a camera, project and back-project), refresh references/key classes/related pages.
- [x] Task 8. Camera estimators and refiners (issue task 5) — file `pinhole-camera-estimators.adoc`, new `docs/modules/ROOT/images/{epnp-control-points,pnp-planar-ambiguity}.svg` (unique names)
  - [x] Task 8.1. DLT from points (thesis §2.5.1 pp. 80–86 PDF, LMSE §2.5.1.1; Hartley & Zisserman ch. 7 pp. 178–194, 5½-point minimum) and from line/plane correspondences, with normalization, degeneracies (Hartley & Zisserman §22.1 pp. 533–539); check `DLTPointCorrespondencePinholeCameraEstimator`, `DLTLinePlaneCorrespondencePinholeCameraEstimator`.
  - [x] Task 8.2. Weighted estimators (`WeightedPointCorrespondencePinholeCameraEstimator`, `WeightedLinePlaneCorrespondencePinholeCameraEstimator`): weighting scheme read from the source, and when to prefer it over robust estimation.
  - [x] Task 8.3. EPnP (Lepetit et al.) and UPnP (Penate-Sánchez et al.) in detail as implemented in `EPnPPointCorrespondencePinholeCameraEstimator`, `UPnPPointCorrespondencePinholeCameraEstimator`, `AbstractPnPPinholeCameraEstimator`: control points, barycentric coordinates, the 2n×12 system, null-space dimension cases, linearisation, Gauss–Newton refinement, planar case and mirrored-camera ambiguity (see `.archive/implementation_plan_54.md`, `_57.md`, PRs #58/#67 and the SVD tolerance from `irurueta-algebra`).
  - [x] Task 8.4. Robust camera estimation (thesis §2.5.2: algebraic error to fit, reprojection error to score; Hartley & Zisserman §4.7) and camera refiners (`PinholeCameraRefiner`, decomposed vs non-decomposed parametrisation, the "suggested" skewness/principal point/aspect ratio/focal distance/rotation/center terms as soft constraints in the cost function — verify each against `PinholeCameraRefiner` and `DecomposedPinholeCameraRefinerHelper`).
  - [x] Task 8.5. SVGs, compile-checked examples (DLT, EPnP, refiner), refresh references/key classes/related pages.
- [x] Task 9. Triangles, polygons and triangulation (issue task 6) — file `triangles-polygons.adoc`, new `docs/modules/ROOT/images/{ear-clipping-step,edge-flip-incircle,delaunay-pipeline}.svg` (unique names)
  - [x] Task 9.1. Triangle area/orientation (cross product), `isInside` (as implemented: check whether barycentric or same-side), closest point to a triangle in 2D and 3D, circumcircle and incircle derivations (#45/`.archive/implementation_plan_39.md`); polygon signed area (shoelace formula with proof), perimeter, `isInside`, closest point; `Polygon3D` normal by Newell's method and the projection (`PlanarProjection`, `ProjectedTriangulation`). Sources: Numerical Recipes §21.3–21.4 (pp. 1135–1152), O'Rourke only if verified, de Berg et al. ch. 3.
  - [x] Task 9.2. Ear clipping (`VanGoghTriangulator2D/3D`): two-ears theorem (Meisters), convex/reflex vertex test and ear test as implemented, complexity, failure on self-intersecting polygons, 3D via projection. Sources: de Berg et al. ch. 3, Mei et al. (in bibliography), Meisters.
  - [x] Task 9.3. Delaunay (`DelaunayEngine`, `DelaunayTriangulator2D/3D`): empty-circumcircle property, the in-circle determinant and its proof (and why the 4×4 determinant translated to the query point is used instead of the NR radius form — as documented in `DelaunayEngine`), incremental insertion with super-triangle and Lawson edge flips (NR §21.6, pp. 1155–1165), fuzzing of degenerate points, recovery of hull triangles, max-min angle property; constrained variant (`ConstrainedDelaunayTriangulator2D/3D`: ear clipping + Lawson flips over interior diagonals; it is *not* a full CDT — state this explicitly, as `.archive/implementation_plan_43.md` does). Sources: NR §21.6, de Berg et al. ch. 9, Lawson, Bowyer/Watson, Chew, Shewchuk (only those consulted).
  - [x] Task 9.4. SVGs for an ear, an edge flip and the in-circle test; a Mermaid flow of the triangulation pipeline (`Polygon2D/3D.setTriangulatorMethod` → triangulator → triangles); compile-checked examples; refresh references/related pages.
- [x] Task 10. Boxes and KD-trees (issue task 7) — file `boxes-kdtrees.adoc`, new `docs/modules/ROOT/images/kdtree-search-pruning.svg`
  - [x] Task 10.1. Describe construction (verify the splitting rule in `KDTree`, `KDTree2D`, `KDTree3D`), nearest-neighbour search with branch-and-bound pruning and the proof of its correctness, complexity (Bentley 1975, Friedman–Bentley–Finkel 1977, NR §21.1–21.2 pp. 1123–1135, de Berg et al. ch. 5); `Box`, `Box2D`, `Box3D` distance/containment formulas as implemented.
  - [x] Task 10.2. SVG, compile-checked example, refresh references/related pages.
- [x] Task 11. Robust estimation framework (issue task 8) — file `estimators.adoc`, new `docs/modules/ROOT/images/{ransac-iterations,lmeds-threshold}.svg` (unique names)
  - [x] Task 11.1. Read the `irurueta-numerical` 1.7.2 robust package (`RANSACRobustEstimator`, `LMedSRobustEstimator`, `MSACRobustEstimator`, `PROSACRobustEstimator`, `PROMedSRobustEstimator`, `InliersData`) in the scratchpad, then derive and document what they actually do: RANSAC iteration count `N=\log(1-p)/\log(1-w^s)` and its adaptive update; LMedS threshold from the median (check the constant and any finite-sample correction in the code before citing Rousseeuw); MSAC truncated cost; PROSAC growth function and sampling; PROMedS; inlier refinement and covariance computation in this library's refiners.
  - [x] Task 11.2. Keep the "twelve hierarchies" architecture sections consistent with the new detail; SVGs, compile-checked examples, references/related pages.

### Group 3 — Javadoc references

Parallelizable: yes — every task edits a disjoint set of `.java` files (comments only). Each class gets a short,
accurate paragraph (algorithm name, author/paper, link or `reference.adoc` page, and a one-line note of what is
implemented) in the **class Javadoc**; method Javadoc only where the algorithm is in a single method. Do not touch
code, signatures, `@param/@return/@throws` semantics or add imports. Only cite what the page/source of Group 2 verified.
Validate once after the group: `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs, tests), then restore
`build-info.properties`.

- [x] Task 12. Geometry entities _(java)_ — `Line2D`, `Line3D`, `Plane`, `Point2D`/`Point3D` (and the `Homogeneous*`/`Inhomogeneous*` classes where a single reference applies), `DualConic`, `DualQuadric`, `BaseConic`, `BaseQuadric`, `Circle`, `Sphere`, `Ellipsoid`: reference Hartley & Zisserman (chapters per Group 2), Wikipedia "Conic section"/"Quadric" where applicable, and the Antora page via a plain-text mention.
  - [x] Task 12.1. Add the references to the listed classes in `src/main/java/com/irurueta/geometry/`.
- [x] Task 13. Transformations and rotations _(java)_ — `AffineTransformation2D/3D`, `AffineParameters2D/3D`, `EuclideanTransformation2D/3D`, `MetricTransformation2D/3D`, `ProjectiveTransformation2D/3D`, `Transformation2D/3D`, `TransformationMatrixHelper`, `Rotation2D`, `Rotation3D`: reference Hartley & Zisserman ch. 2–3 (hierarchy), Rodrigues/quaternion sources where the page documents them.
  - [x] Task 13.1. Add the references to the listed classes in `src/main/java/com/irurueta/geometry/`.
- [x] Task 14. Camera _(java)_ — `PinholeCamera` (RQ decomposition, camera center, cheirality, projection/back-projection), `PinholeCameraIntrinsicParameters`, `Camera`: reference Hartley & Zisserman ch. 6, 8, 21, thesis §2.2–2.8, Golub & Van Loan / app. 4 for RQ.
  - [x] Task 14.1. Add the references to the listed classes in `src/main/java/com/irurueta/geometry/`.
- [x] Task 15. Triangulation, polygons and spatial structures _(java)_ — `VanGoghTriangulator2D/3D` (Meisters, Mei et al.), `DelaunayTriangulator3D`, `ConstrainedDelaunayTriangulator2D/3D` (Chew, Lawson, Mei et al.; note that they are not a full CDT), `Polygon2D/3D` (shoelace, Newell), `Triangle3D`, `PlanarProjection`, `ProjectedTriangulation`, `Triangulator2D/3D`, `TriangulatorMethod`, `KDTree`, `KDTree2D/3D` (Bentley, NR §21.2), `Box`, `Box2D/3D`, `Rectangle`: reference the sources verified in Task 9/10.
  - [x] Task 15.1. Add the references to the listed classes in `src/main/java/com/irurueta/geometry/`.
- [x] Task 16. Estimators _(java)_ — non-robust and shared classes in `src/main/java/com/irurueta/geometry/estimators/`: `DLTPointCorrespondencePinholeCameraEstimator`, `DLTLinePlaneCorrespondencePinholeCameraEstimator`, `Weighted*PinholeCameraEstimator`, `PinholeCameraEstimator`, `PointCorrespondencePinholeCameraEstimator`, `LinePlaneCorrespondencePinholeCameraEstimator`, `Point2DNormalizer`/`Point3DNormalizer` (Hartley 1997), `MetricTransformation2DEstimator`, `LineCorrespondenceMetricTransformation2DEstimator`, and the robust base classes (`*RobustEstimator`: Fischler & Bolles, Rousseeuw, Torr & Zisserman, Chum & Matas pointing to the `irurueta-numerical` classes). Do not touch the generated-style `RANSAC*/LMedS*/MSAC*/PROSAC*/PROMedS*` per-entity subclasses beyond what keeps CPD happy: a one-line pointer in the abstract base suffices.
  - [x] Task 16.1. Add the references to the listed classes.
- [x] Task 17. Refiners _(java)_ — `src/main/java/com/irurueta/geometry/refiners/`: `Refiner` and its base/transformation/camera/point subclasses (Levenberg–Marquardt via `LevenbergMarquardtMultiDimensionFitter`; Hartley & Zisserman Gold Standard and app. 6; NR §15.5), `HomogeneousPointGauge`, `PinholeCameraRefiner`/`DecomposedPinholeCameraRefinerHelper`. Put the common reference in the base classes (`Refiner`, `InliersDataRefiner`, `SamplesAndInliersDataRefiner`, `PairMatchesAndInliersDataRefiner`, `PinholeCameraRefiner`) and a short class-specific note in the concrete refiners only where the parametrisation is non-obvious.
  - [x] Task 17.1. Add the references to the listed classes.
  - Done: comments only in 114 files under `src/main/java/com/irurueta/geometry/{,estimators,refiners}`. Cited only sources used by the Group 2 pages (Hartley & Zisserman, thesis, Numerical Recipes, de Berg, Mei, OpenFlipper, Fischler-Bolles, Torr-Zisserman, Chum-Matas, Kabsch, Umeyama, Bentley, Diebel, Sola, Wikipedia conic/quadric/circumcircle/incircle); Meisters, Lawson, Chew, Rousseeuw, Hartley 1997, Golub-Van Loan, Nocedal-Wright, Shewchuk, Friedman et al. not cited (not consulted by the pages). Code/literature differences documented in Javadoc: `Polygon2D.getSignedArea` has no 1/2 factor, `Point2D/3DNormalizer` use a bounding-box normalization and are unused, refiners are not the Gold Standard, weighted DLT scales rows instead of weighted normal equations. Pure comment fixes: `Quaternion` slerp Javadoc ("spherical linear interpolation"), `Triangle2D` signed-area sign wording, `Polygon2D.getSignedArea` wording. Validated with `mvn clean install` (see group report).

### Group 4 — Release notes and final verification

Parallelizable: no — Task 19 verifies everything Tasks 1–18 produced.

- [x] Task 18. Release notes
  - [x] Task 18.1. Add a bullet under `== Unreleased` in `docs/modules/ROOT/pages/whats-new.adoc` (📝-style like the existing ✨ bullets: detailed algorithm documentation with derivations and figures, new Notation page, literature references in Javadoc) and a `### Changed`/`### Documentation` entry under `## [Unreleased]` in `CHANGELOG.md` referencing `(#46)`; follow the format the file already uses and update the `:description:`/`:keywords:` of `whats-new.adoc` only if it lists unreleased items.
- [x] Task 19. Final verification (delegate to the `iru-gate-runner` agent where possible so logs do not fill the main context)
  - [x] Task 19.1. Build the site from `docs/` (`npm ci` only if `node_modules` is stale, then `npm run build`): no Antora warnings about unresolved `xref`s, anchors or images; open the built pages under `docs/build/site/` (or the dev server) and check that every new equation renders (no raw `latexmath`), SVGs load and look right in light and dark themes, and navigation includes the Notation page.
  - [x] Task 19.2. `npm run validate:mermaid` in `docs/` passes.
  - [x] Task 19.3. Every code example added in Group 2 compiles against the current API (re-run the scratch compilation against `target/classes`), and every `bib-…` anchor cited in pages or named in Javadoc exists in `reference.adoc`.
  - [x] Task 19.4. `mvn clean install` passes (tests, Checkstyle, PMD, CPD, SpotBugs; JaCoCo coverage unchanged since no code changed); then `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties` and confirm `git status` shows only intended files (docs sources, images, Javadoc, `CHANGELOG.md`), not generated `docs/build/` output unless already tracked.
  - [x] Task 19.5. Report to the user: pages/sections changed, sources actually consulted, anything in the code that disagreed with the literature or looked like a bug (to be filed as separate issues, not fixed here), and the missing or limited dependency features found (candidate issues in `irurueta-algebra`/`irurueta-numerical`, per `CLAUDE.md`).
