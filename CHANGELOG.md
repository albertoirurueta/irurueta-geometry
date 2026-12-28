# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Added `DistanceUncertainty3D`, which computes the distance between two uncertain 3D points, or the length of the path
  through an ordered list of them, with its variance and standard deviation by first-order propagation. It is created
  with `between(point1, covariance1, point2, covariance2)`, `between(..., crossCovariance)`,
  `alongPath(points, covariances)` or `alongPath(points, jointCovariance)`. Coincident consecutive points throw
  `CoincidentPointsException`, and invalid input, including covariances that give a negative variance beyond rounding
  error and values too large to give a finite result, throws `IllegalArgumentException` (#170).
- Added getters of the mode and keyframes of a `KeyframeTrack`: `getMode()`, which returns a value of the new
  `KeyframeTrackMode` enum (`STEP`, `LINEAR`, `HERMITE` or `BEZIER`), `getTimes()`, `getValues()`, `getInTangents()` and
  `getOutTangents()` (null unless the track is cubic Hermite), and `getStartControlTimes()`, `getStartControlValues()`,
  `getEndControlTimes()` and `getEndControlValues()` (null unless the track is cubic Bezier). All of them return copies,
  and rotations are returned with their signs aligned, as they are evaluated (#173).
- Added `Quaternion.rotationVectorToLeftJacobian(double[], Matrix)`, which computes the 3x3 left Jacobian of the exponential
  map of SO(3) at a rotation vector, `J(d)` such that `exp(d + h) = exp(J(d) h) exp(d)` to first order in `h`. It is
  accurate for any angle, is the identity for a null vector and creates no objects (#154).
- Added interpolation of points, vectors, rotations, transformations and pinhole cameras: `GeometryInterpolator`
  between two values; `KeyframeTrack`, with step, linear, cubic Hermite and cubic Bezier modes built on the keyframe
  interpolators of `irurueta-numerical`, evaluated by one `KeyframeTrack.Evaluator` per thread without creating objects;
  and `KeyframeType`, which describes the components of each value (quaternions are (a, b, c, d), scalar first).
  Rotation keyframes are sign aligned when a track is created, which differs from glTF only in cubic tracks with
  consecutive quaternions having a negative dot product (#153).
- Added interpolation of lens distortions and distorted pinhole cameras: `GeometryInterpolator.interpolate` overloads for
  `Distortion` and `DistortedPinholeCamera`, and the `KeyframeType.distortion(template)` and
  `KeyframeType.distortedPinholeCamera(template)` factories. `Distortion` has three new non-abstract methods,
  `getNumberOfParameters()`, `parameters(double[], int)` and `setParameters(double[], int)`, which create no objects in the
  normalised models (`RadialDistortion.setParameters(double[], int)` does), and `NormalizedDistortion` has
  `setInterpolatedParameters` (#153).
- Added `Transform4x4`, with static operations on 4x4 transformation matrices stored in `double[]` or `float[]` arrays with
  offsets that create no objects: `compose`, `multiply`, `invert`, `normalMatrix`, `decompose`, `transformPoints`,
  `transformVectors`, `perspective`, `orthographic` and conversions from and to `Matrix` and the 3D transformation
  classes. Matrices are in column-major order (the one expected by `glUniformMatrix4fv`), quaternions are (a, b, c, d),
  scalar first (glTF stores the scalar last), `decompose` returns a negative X scale for mirrored matrices, and `invert`,
  `normalMatrix`, `decompose` and `toTransformation` of affine transformations return `false` when the result cannot be
  obtained (#152).
- Added static `Quaternion.slerp` overloads for quaternions stored in `double[]` or `float[]` arrays with offsets, with
  components in the order (a, b, c, d), scalar first (#151).
- Added optional triangle groups (`getTriangleGroups`/`setTriangleGroups`) and extra vertex attributes
  (`getExtraAttributes`/`setExtraAttributes`) to `TriangleMesh3D`, kept by `MeshCleaner`,
  `QuadricEdgeCollapseMeshSimplifier` and `VertexClusteringMeshSimplifier` (simplified meshes share no vertex between
  groups), and an optional crease angle to `QuadricEdgeCollapseMeshSimplifier` (`setCreaseAngle`) so that meshes with
  one normal per face can be simplified. Without them, results do not change (#149).
- Added mesh simplification of a `TriangleMesh3D`, without modifying it: `MeshSimplifier` (factory `create()` and
  `create(MeshSimplifierMethod)`) with `QuadricEdgeCollapseMeshSimplifier` (quadric error edge collapse of Garland and
  Heckbert, preserving topology, boundaries and seams) and `VertexClusteringMeshSimplifier` (vertex clustering). Stop
  conditions are a target number of triangles, a target ratio and a maximum absolute or relative error; runs report
  progress to a `MeshSimplifierListener`, can be cancelled (`MeshSimplifierCancelledException`) and return a
  `MeshSimplificationResult` with the new mesh, counts and measured distances (#143).
- Added `MeshCleaner`, with static operations to clean a `TriangleMesh3D` without modifying it: `weld` (merge vertices
  within a tolerance, keeping texture seams), `removeDegenerateTriangles`, `removeDuplicatedTriangles`,
  `removeUnreferencedVertices`, `removeSmallComponents` and `orientConsistently`, each returning a `MeshCleaningResult`
  (new mesh and counts of removed vertices, removed triangles and changed triangles). Added `getTriangleArea(int)` and
  `getSignedVolume()` to `TriangleMesh3D` (#142).
- Added the package `com.irurueta.geometry.mesh` with `TriangleMesh3D`, an indexed triangle mesh stored in primitive
  arrays with optional per-vertex normals, colours and texture coordinates, validation, conversion from and to
  `List<Triangle3D>` (with an optional merge tolerance), area, bounding box, triangle and vertex normals, cached
  adjacency queries (edges, vertex triangles and neighbours, boundary edges, manifold, closed, connected components),
  `Serializable` and `Copyable` support (#141).
- Added `getSeed()`/`setSeed(Long)` to every robust estimator (RANSAC, LMedS, MSAC, PROSAC and PROMedS of transformations,
  rotations, points, lines, planes, conics, quadrics, circles, spheres, pinhole cameras and lens distortions). A non-null
  seed is passed to the inner `irurueta-numerical` estimator and re-applied on every `estimate()`, so the same seed and
  data give the same result; `null` (the default) keeps the previous unseeded behaviour. Requires `irurueta-numerical`
  1.8.0 (#139).
- Added the `Copyable` interface (`copy()`, `copyFrom()`, `copyTo()`), implemented by every entity: points, lines, planes,
  conics, quadrics, circles, ellipses, spheres, ellipsoids, rectangles, triangles, polygons, boxes, rotations, affine
  parameters, transformations, accuracies, `PinholeCamera`, `PinholeCameraIntrinsicParameters`, lens distortions and
  `DistortedPinholeCamera`, and a public copy constructor in every concrete class (except `InverseDistortion`, whose
  `new InverseDistortion(distortion)` still wraps its argument; use `copy()`). Copies are deep and exact, keep the concrete
  type and throw `IllegalArgumentException` for a different concrete class. Nodes of a KD tree (`KDTree.BoxNode`) are
  read-only: they can be copied, but not be the destination of a copy (#36).
- Compatibility of `Copyable`: classes outside the library that extend `Point`, `Point2D`, `Point3D`, `PointND`,
  `BaseConic`, `BaseQuadric`, `Box`, `Camera`, `Rotation3D`, `Transformation2D`, `Transformation3D`, `Accuracy`,
  `Distortion` or `NormalizedDistortion` must implement the new methods. A call with a literal `null` can be ambiguous in
  one-argument constructors (e.g. `new RadialDistortion(null)`, `new Circle(null)`): add a cast. Entities without a
  `serialVersionUID` have a new default one, so instances serialized with previous versions can no longer be read (#36).
- Added estimators of the six remaining lens distortion models (Brown-Conrady, rational, Kannala-Brandt, field of view,
  thin prism fisheye and division), selected by a `DistortionKind`, in `com.irurueta.geometry.distortion.estimators`:
  `DistortionEstimator`, `LMSEDistortionEstimator`, `WeightedDistortionEstimator`, `DistortionRobustEstimator` with its
  RANSAC, LMedS, MSAC, PROSAC and PROMedS versions, and `DistortionRefiner` in `com.irurueta.geometry.refiners`. Their
  thresholds are in normalised coordinates (#116).
- Added the package `com.irurueta.geometry.distortion` with lens distortion models (`RadialDistortion`,
  `BrownConradyDistortion`, `RationalDistortion`, `KannalaBrandtDistortion`, `FieldOfViewDistortion`,
  `ThinPrismFisheyeDistortion`, `DivisionDistortion`), `Distortion.create(kind, parameters)`, `InverseDistortion`
  and `DistortedPinholeCamera`. `RadialDistortion` and the LMSE and weighted `RadialDistortionEstimator`s (with their
  listener, type and exception, in `com.irurueta.geometry.distortion.estimators`) were moved from irurueta-ar (#112).
- Fixed in `RadialDistortion` with respect to irurueta-ar: `setK1` did nothing when parameters already existed, the
  constructor from points did not set the intrinsics (`distort` threw `NullPointerException`), and
  `setFromPointsAndCenter` ignored the focal lengths and skew of the instance (#112).
- Fixed in the radial distortion estimators with respect to irurueta-ar: the estimated parameters were `NaN` when a point
  was aligned with the distortion center, and `WeightedRadialDistortionEstimator` gave more importance to the points with
  the smallest weights (#112).
- Fixed in the radial distortion estimators: `LMSERadialDistortionEstimator` and `WeightedRadialDistortionEstimator` no
  longer divide each row of the system by its squared norm, which gave almost all the weight to the points closest to the
  distortion center. They now solve a true least squares problem (columns are scaled instead of rows), so their results
  change, and are much more accurate, with noisy points, and do not change with exact ones (#118).
- Fixed in the radial distortion estimators: an exception is thrown, instead of returning huge coefficients, when there are
  fewer different distances from the points to the distortion center than coefficients (#118).
- Added the robust radial distortion estimators `RadialDistortionRobustEstimator`, `RANSACRadialDistortionRobustEstimator`,
  `LMedSRadialDistortionRobustEstimator`, `MSACRadialDistortionRobustEstimator`,
  `PROSACRadialDistortionRobustEstimator`, `PROMedSRadialDistortionRobustEstimator` and
  `RadialDistortionRobustEstimatorListener` (moved from irurueta-ar to `com.irurueta.geometry.distortion.estimators`),
  and `RadialDistortionRefiner` in `com.irurueta.geometry.refiners` (#115).
- Changed in the robust radial distortion estimators with respect to irurueta-ar: the minimal sample size is
  `numKParams` (`setNumKParams`), invalid intrinsic parameters make `estimate()` throw `RobustEstimatorException`, and
  the result is refined over the inliers by default (`setResultRefined(false)` disables it) (#115).
- Changed the default stop threshold of `PROMedSRadialDistortionRobustEstimator` from 1e-3 to 0.5, suitable for points in
  pixels. With the previous value there were no inliers with normal pixel noise, and the result was not refined. Set a
  smaller value (i.e. 1e-3) for normalised points (#131).
- Added `triangulate(polygon, indices)` to `Triangulator2D`/`Triangulator3D` (abstract, implemented by every
  triangulator): it keeps the boundary of concave polygons and fills the vertex indices of each triangle (#109).
- Added public strict convexity tests `isConvex()`, `isConvex(threshold)` and static `isConvex(vertices, threshold)` to
  `Polygon2D` and `Polygon3D` (#109).
- Added `TriangulatorMethod.AUTOMATIC_TRIANGULATOR`, implemented by `AutomaticTriangulator2D`/`3D`, which selects the
  algorithm for each polygon (#109).
- Added triangle quality measures `getSmallestAngle()`, `getAspectRatio()` and static `smallestAngle`/`aspectRatio`
  overloads to `Triangle2D` and `Triangle3D` (#109).
- Added estimation of Euclidean transformations from line (2D) and plane (3D) correspondences
  (`LineCorrespondenceEuclideanTransformation2DEstimator`, `PlaneCorrespondenceEuclideanTransformation3DEstimator`,
  refiners and RANSAC/LMedS/MSAC/PROSAC/PROMedS robust estimators; new constructors and
  `setTransformationFromLines`/`setTransformationFromPlanes` on `EuclideanTransformation2D`/`3D`), and estimation
  of pure 2D and 3D rotations from point and line/plane correspondences (`PointCorrespondenceRotation2D/3D…`,
  `LineCorrespondenceRotation2D…`, `PlaneCorrespondenceRotation3D…` estimators, refiners and robust estimators,
  with the abstract `Rotation2DRobustEstimator`/`Rotation3DRobustEstimator`) (#80).
- Added N-dimensional geometry for any number of dimensions `d >= 1`: `PointND` and its implementation
  `InhomogeneousPointND` (inhomogeneous coordinates only; distances, dot product, add/subtract, centroid),
  `BoxND` (axis-aligned box with point-to-box distance, inclusive `contains` and `getVolume`) and `KDTreeND`
  (k-d tree with nearest-neighbor, k-nearest and radius searches; needs at least 3 points of one common dimension
  and rejects query points of a different dimension). `KDTree` gained a protected constructor
  `KDTree(Collection<P>, Class<P>, int dimensions)`, `getStoredDimensions()` and a no-op protected
  `validateQueryPoint(P)` hook; `KDTree2D` and `KDTree3D` behave as before (#85).
- `Triangle2D` can now compute its circumscribed and inscribed circles (`getCircumscribedCircle`,
  `circumscribedCircle`, `getInscribedCircle`, `inscribedCircle`) as `Circle` instances (#39).
- `Conic` can now compute the closest point of the conic to a 2D point (`getClosestPoint`, `closestPoint`) and the
  shortest distance from a 2D point to the conic (`getShortestDistance`), for ellipses, circles, parabolas and
  hyperbolas. Added `DegenerateConicException`, thrown for degenerate conics or conics without real points (#40).
- `Conic` can now compute the intersections of a `Line2D` with the conic (`getIntersections`, `intersections`):
  two points for a secant line and one for a tangent line, returned as `HomogeneousPoint2D` so points at infinity
  are supported. A line that misses the conic or is contained in it throws `NoIntersectionException` (#41).
- `Quadric` can now compute the closest point of the quadric to a 3D point (`getClosestPoint`, `closestPoint`) and
  the shortest distance from a 3D point to the quadric (`getShortestDistance`), for ellipsoids, spheres,
  paraboloids, hyperboloids of one and two sheets and cylinders. Added `DegenerateQuadricException`, thrown for
  degenerate quadrics or quadrics without real points (#42).
- Added Delaunay triangulation: `TriangulatorMethod.DELAUNAY_TRIANGULATOR` and
  `TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR`, implemented in 2D and 3D by `DelaunayTriangulator2D`/`3D`
  and `ConstrainedDelaunayTriangulator2D`/`3D`, and supported by `Triangulator2D`/`3D.create` and
  `Polygon2D`/`3D.setTriangulatorMethod` (#43).
- Metric (similarity) transformations can now be estimated from 2D line and 3D plane correspondences:
  `MetricTransformation2D` gained a constructor from 3 input and 3 output `Line2D` and `setTransformationFromLines`,
  and `MetricTransformation3D` a constructor from 4 input and 4 output `Plane` and `setTransformationFromPlanes`
  (caller's lines and planes are never modified). Added the closed-form, least-squares
  `LineCorrespondenceMetricTransformation2DEstimator` (minimum 3 lines) and
  `PlaneCorrespondenceMetricTransformation3DEstimator` (minimum 4 planes) with their listeners, the
  `LineCorrespondenceMetricTransformation2DRefiner` and `PlaneCorrespondenceMetricTransformation3DRefiner`, and the
  `LineCorrespondenceMetricTransformation2DRobustEstimator` and `PlaneCorrespondenceMetricTransformation3DRobustEstimator`
  families with RANSAC, LMedS, MSAC, PROSAC and PROMedS implementations (#74).
- Added `RadialDistortion.isUndistortedPointValid(distortedPoint, undistortedPoint, tolerance)`, which tells whether the
  result of `undistort` is the point of the branch of the origin of the model: `undistort` does not throw because of the
  model, so it can silently return a wrong point beyond the fold of the model (`k1 = -0.3` at the radius 0.8 returns -0.194) or
  when the fixed point iteration diverges (`k1 = 0.5` and the image of 1.5 returns 2.36). Its results are not changed (#129).

### Changed

- `KeyframeTrack` now throws `IllegalArgumentException` when a track is created with vector values (`vector(length)` and
  `floatVector(length)` types), tangents or control points that are not finite. **Behavior change** with respect to
  earlier snapshots: they were accepted and gave `NaN` results when the track was evaluated (#174).
- Linear `KeyframeTrack`s of types with a rotation now use `SlerpKeyframeInterpolator` of `irurueta-numerical`, which
  interpolates the rotation spherically and the other components linearly in one evaluation. Results only differ by
  rounding (#164).
- Updated `irurueta-numerical` to 1.9.0-SNAPSHOT, `irurueta-algebra` to 1.8.0-SNAPSHOT, `irurueta-sorting` to
  1.5.0-SNAPSHOT and `irurueta-statistics` to 1.5.0-SNAPSHOT. Final versions of all of them are needed before the next
  release (#153).
- `Quaternion.slerp` (static and instance methods, and `slerpAndReturnNew`) no longer normalizes its arguments, which
  are now only read: code that relied on the call to normalize them must call `normalize()` itself. Arguments still do
  not need to be unit quaternions. Results can differ from those of previous versions by rounding (#151).
- **Breaking (source compatibility):** `RadialDistortion.distort(Point2D, Point2D)` and both `undistort` now declare
  `throws DistortionException`, which they raise when a coordinate of the point or of the result is not finite
  (before they returned `(NaN, NaN)`). The change is binary compatible, and callers (for example irurueta-ar) must
  catch or declare the exception. `RadialDistortion.setCenter`, `setSkew` and the constructors `(k1, k2, center)` and
  `(kParams, center)` throw `IllegalArgumentException` for non finite values (#130).
- Reworked the Checkstyle, PMD and SpotBugs configuration (`checkstyle.xml`, `pmd-ruleset.xml`,
  `spotbugs-exclude.xml`, `suppressions.xml`) so that all three tools report no findings (#37).
- Refactored duplicated code (CPD) into shared package-private helpers (`TransformationMatrixHelper`,
  `DecomposedPinholeCameraRefinerHelper`, `AbstractPnPPinholeCameraEstimator`); remaining reviewed duplications are
  listed in `cpd-exclusions.txt`.
- Code quality tools (Checkstyle, PMD, CPD and SpotBugs) now fail the build at the `verify` phase, and can be
  skipped with `-Dquality.skip=true`.
- Robust estimators are documented as not thread-safe (single-thread use) and no longer use `volatile` fields.
- Renamed members using Hungarian notation (`mListener`, `mStopThreshold`, `mGradientEstimator`) to plain camel case.
- Updated compile-scope dependencies: `irurueta-statistics` and `irurueta-sorting` from 1.4.1 to 1.4.2,
  `irurueta-algebra` from 1.5.0 to 1.7.0, and `irurueta-numerical` from 1.7.2 to 1.8.0-SNAPSHOT, resolved from the
  Maven Central snapshots repository (#95).
- The build of a release version now fails if it depends on SNAPSHOT versions (`maven-enforcer-plugin`); development
  (`-SNAPSHOT`) builds are not affected (#147).

### Fixed

- The `DEFAULT_STOP_THRESHOLD` of the LMedS and PROMedS robust DLT line/plane camera estimators was `1.0`, but the
  residual of a line/plane correspondence, `1 - |cos(angle)|`, is never above 1, so by default the search ended at the
  first camera found, even if it had been estimated from outliers. **Behavior change:** the value of the constant is now
  `1e-9` in both classes. In PROMedS the stop threshold is also the inlier threshold, so users with noisy planes (about
  1e-4 or more in the parameters of the unit-norm planes) should set a larger stop threshold; otherwise the estimator does
  all its iterations and reports very few inliers. The stop threshold is also the minimum standard deviation of the
  refinement, and the covariance is proportional to its square: with accurate planes, the covariance kept with the new
  default can be up to 1e18 times smaller than before (the refined camera does not change because of it)
  ([#169](https://github.com/albertoirurueta/irurueta-geometry/issues/169)).
- Fixed flaky tests of the robust DLT line/plane camera estimators. The residual `1 - |cos(angle)|` grows with the
  square of the angle, so the threshold of the tests (`1e-5`) accepted a camera estimated from an outlier (about 4 of
  every 100,000 random scenes with LMedS) or a slightly inaccurate one. The test classes of the five robust methods now
  use `1e-12`, and a seeded regression test was added. The library code does not change
  ([#167](https://github.com/albertoirurueta/irurueta-geometry/issues/167)).
- The residual of the robust DLT line/plane camera estimators (RANSAC, LMedS, MSAC, PROSAC and PROMedS) depended on the
  norm of the input plane. With planes that were not normalized, RANSAC counted outliers as inliers, so it could return a
  wrong camera or no covariance (this was why the covariance could not be estimated in about half of the scenes of its
  tests). The residual now ignores the norm of the plane and no longer depends on whether it was normalized. In addition,
  `RANSACRobustEstimator` of `irurueta-numerical` 1.9.0-SNAPSHOT now ignores the sign of residuals, as the other robust
  methods do ([irurueta-numerical#84](https://github.com/albertoirurueta/irurueta-numerical/issues/84))
  ([#172](https://github.com/albertoirurueta/irurueta-geometry/issues/172)).
- The robust EPnP, UPnP and DLT point correspondence camera estimators (RANSAC, LMedS, MSAC, PROSAC and PROMedS) could
  return a camera with all the 3D points behind it. They now check by default on which side of each candidate camera the
  points lie: a correspondence whose point is behind it is never an inlier, and a candidate with more than half of all
  the points behind it is discarded. `PointCorrespondencePinholeCameraRobustEstimator` has the new
  `DEFAULT_CHEIRALITY_CHECKED` constant and the `isCheiralityChecked()` and `setCheiralityChecked(boolean)` methods.
  **Behavior change:** if the y axis of the images points up, the correct camera has all the points behind it, so
  `setCheiralityChecked(false)` must be called; otherwise a wrong pose can be returned without any error
  ([#166](https://github.com/albertoirurueta/irurueta-geometry/issues/166)).
- `PinholeCamera` no longer returns outdated intrinsic parameters, camera rotation or camera center after a setter
  modifies its matrix. Setters now make the values they outdate unavailable, so their getters throw
  `NotAvailableException` until `decompose()` is called again: `setInternalMatrix`, the vanishing point setters and the
  axis and principal plane setters clear all three values; `setCameraRotation`, `rotate`, `setIntrinsicParameters`,
  `setIntrinsicParametersAndRotation`, `setImageOfWorldOrigin` and the `setIntrinsicAndExtrinsicParameters` overload
  that receives the image of the world origin clear the camera center. In particular, `getCameraCenter()` now throws
  where it returned an outdated center. `rotate` no longer modifies the rotation instance provided by the caller (#158).
- A line built from two points, a plane built from three points, and the meet of two lines or of three planes could
  miss the elements that define them by more than the default locus threshold (about 0.1% of random inputs for lines
  and 0.6% for planes), because the SVD used a convergence tolerance of `1e-12`. A tighter tolerance is now used in
  `Line2D.setParametersFromPairOfPoints`, `Line2D.intersection`, `Plane.setParametersFromThreePoints`,
  `Plane.areColinearPoints` and `Plane.intersection`, without changing which inputs are considered degenerate. The sign
  of a line or plane built from points was already arbitrary, and may differ from that of previous versions (#159).
- Fixed in `Quaternion.slerp`: it creates no objects (it did when the dot product of both quaternions was negative), and
  very close quaternions, whose sine of the angle is almost zero, are interpolated using normalized linear interpolation
  instead of losing precision. The `normalized` flag of the result is no longer left with its previous value (#151).
- The lens distortion models handle invalid arguments in the same way: `distort` and `undistort` of the seven models
  throw `DistortionException` for a point with a `NaN` or infinite coordinate and for a result that is not finite
  (`ThinPrismFisheyeDistortion` and `DivisionDistortion` returned a wrong `(0, 0)` for a huge point), leaving the output
  point unmodified; `RadialDistortion` rejects a `NaN` tolerance and non finite intrinsic parameters, and
  `setIntrinsic` keeps the previous values when it throws, as the setters of `RadialDistortionEstimator`. The residual
  of the radial robust estimators is `Double.MAX_VALUE` when a point cannot be distorted (#130).
- Fixed `DelaunayTriangulator2D` returning fewer triangles than needed, or an empty list without an exception, for very
  thin clouds and convex polygons (e.g. the pentagon `(0,0),(1,0),(2,0.01),(3,0.03),(4,0.06)` gave no triangles). The
  triangles now always cover the convex hull of the distinct points: the result of the engine is accepted only if it
  covers the hull (area within 1e-9), uses every distinct point and has a simple boundary, otherwise the hull is triangulated with a sweep and
  edge flips, and `TriangulatorException` is thrown if it still cannot be covered. This also fixes
  `AutomaticTriangulator2D` for convex polygons of 5 or more vertices, the 3D versions that project on a plane, thin
  `VoronoiDiagram2D`s, which threw `VoronoiException`, and dense circles that lost triangles (#126).
- Fixed `VanGoghTriangulator2D` (the default `Polygon2D` method) with clockwise polygons: they are now always
  triangulated, instead of throwing `TriangulatorException` or silently returning wrong triangles. The triangles are
  counterclockwise and the indices refer to the order of the vertices given by the caller. It also never returns
  triangles of zero area (flat corners are no longer clipped as ears). A polygon with repeated vertices or flat corners
  that remain when no ear is left now returns fewer than n - 2 triangles, and some self-intersecting polygons, which
  gave a meaningless result, now throw `TriangulatorException`. `ConstrainedDelaunayTriangulator2D` and
  `AutomaticTriangulator2D` no longer reverse clockwise lists themselves (#127).
- `getShortestDistance`/`shortestDistance` of `Triangle2D` and `Triangle3D` measured the distance to the infinite lines of
  the sides instead of the sides, and `getShortestDistance`, `getClosestPoint` and `closestPoint` of `Polygon2D` and
  `Polygon3D` ignored the vertices when the point was projected within any side. Results were wrong for many points, and
  now are the ones of the closest point of the sides. `getClosestPoint` of both triangles is also fixed for points on the
  extension of a side. Coincident vertices are supported, so `Polygon3D` no longer throws `CoincidentPointsException` in
  these methods.
- `WeightedPointCorrespondencePinholeCameraEstimator` and `WeightedLinePlaneCorrespondencePinholeCameraEstimator` ignored
  the values of the weights (they were cancelled when normalizing each equation and only selected the correspondences to
  use), and their result depended on the order of the correspondences. Weights now multiply the normalized equations, so
  results change, and with equal weights they match the LMSE DLT.
- Ear clipping (`VanGoghTriangulator2D`/`3D`, and every method delegating to it) now uses tolerances relative to the size
  of the polygon (`1e-12 * L^2` for areas and `1e-12 * L` for distances, `L` being the longest side of its bounding box;
  the area tolerance is never below the rounding error of the coordinates, for polygons far from the origin),
  so tiny and huge polygons give the same triangulation as scaled copies; polygon vertices are matched to triangle
  vertices with the distance tolerance, the 2D orientation test uses the area tolerance, and `Polygon3D` clamps the cosine
  before `acos`, which used to give `NaN` and let reflex corners be clipped, producing triangles outside concave 3D
  polygons. The edge flip of `ConstrainedDelaunayTriangulator2D` (shared with `DelaunayTriangulator2D`) no longer flips
  co-circular ties (relative tolerance `1e-12 * d^4`). The pure Delaunay insertion is unchanged, so the Delaunay and
  automatic methods may still pick another equally valid split of co-circular vertices at a different scale (#111).
- `Triangle3D.getAngleBetweenTriangles` no longer returns `NaN` for parallel or antiparallel triangles (#111).
- `VanGoghTriangulator2D` clears the provided indices list also when it throws (#111).
- **Behaviour change:** a polygon whose vertices are all colinear or coincident (for example 3 colinear vertices) now
  makes ear clipping throw `TriangulatorException` instead of returning an empty list, so `Polygon2D`/`Polygon3D` methods
  that triangulate lazily (`getTriangles()`, `triangulate()`) throw it too (#111).
- `PinholeCamera.pointAt` now always orients the camera towards the point and sets a proper rotation. It used to leave
  the camera looking in the opposite direction in almost half of the cases, and to set a rotation composed with a
  reflection in about three out of four.
- `PinholeCamera.decompose()` now returns a proper rotation (determinant +1) when the matrix has a negative sign
  (`det(Mp) < 0`), instead of a rotation composed with a reflection, and `setCameraRotation`,
  `setIntrinsicParameters` and `setIntrinsicParametersAndRotation` no longer negate the camera center when the matrix
  is negative: setting the current values again keeps it (#101).
- `UPnPPointCorrespondencePinholeCameraEstimator` now applies `skewness / f` in the linear system (refined iteratively
  with the estimated focal length), so cameras with non-zero skewness are estimated accurately (#92).
- `UPnPPointCorrespondencePinholeCameraEstimator` and `EPnPPointCorrespondencePinholeCameraEstimator` no longer stay
  locked after a failed estimation or an unchecked exception (#92).
- Fixed the flaky `MSACLine2DRobustEstimatorTest` and an invalid Javadoc in `MetricTransformation2DTest` (test-only)
  (#92).
- `Accuracy`/`Accuracy2D`/`Accuracy3D` now convert between confidence and standard-deviation factor with the
  chi-square distribution of the number of dimensions, so the ellipse/ellipsoid holds the reported probability
  (#88). **Behaviour change**: for the same confidence, ellipses and ellipsoids are larger; the default (factor 2.0)
  now reports 86.47% (2D) / 73.85% (3D) instead of 95.44%. Downstream users (irurueta-navigation,
  irurueta-navigation-indoor) are affected, so this should ship in a minor or major release.
  `Accuracy3D.flattenTo2D()` keeps the confidence and now returns the marginal covariance of x and y (top-left 2x2
  block of the 3D covariance) instead of the intersection of the ellipsoid with the plane z = 0 (conditional on z),
  so the flattened ellipse holds the reported confidence even when z is correlated with x or y.
  `setStandardDeviationFactor` now rejects NaN, and `setConfidence` (and the constructors taking a confidence)
  now reject NaN and a confidence of 0, which would result in a degenerate factor of 0.
- `KDTree.locateNear` (and so `KDTree2D`/`KDTree3D`) no longer misses stored points equal to the query when the
  radius is zero and the points lie on a splitting plane of the tree (#85).
- Fixed `PinholeCameraIntrinsicParameters.clone`, which threw `CloneNotSupportedException`.
- `Conic.getConicType` now detects circles with a scale-independent tolerance.
- Fixed `UPnPPointCorrespondencePinholeCameraEstimator` reusing a stale vector for its last candidate solution.
- Made `PinholeCameraTest` no longer project a back-projected (degenerate) quadric, which failed intermittently with
  `SingularMatrixException` (#34).
- EPnP and UPnP pinhole camera estimators now always detect points lying exactly on a plane as planar: the
  planar-threshold ratio test is combined with a noise floor relative to the largest singular value (the SVD only
  resolves singular values up to about 1e-12 of the largest one, coarser than the default threshold) plus the
  rounding of the coordinates, instead of misclassifying some scenes as general and failing or returning a wrong
  camera (#53).
- `UPnPPointCorrespondencePinholeCameraEstimator` no longer returns the mirrored camera for planar point
  configurations: since reprojection error cannot tell a camera from its reflection across the plane, planar
  scenes now pick the solution with most points in front of the camera (as EPnP already did) (#54).
- `MetricTransformation3DEstimator` and `MetricTransformation2DEstimator` now correct a reflection (negative
  determinant) by flipping the sign of the last column of `V` and recomputing the rotation as `V*U^T`, instead of
  negating a column of the rotation matrix, which is only equivalent when `U` is the identity. This affected
  planar and degenerate point configurations (also EPnP planar cases) (#54).
- EPnP and UPnP pinhole camera estimators now configure the `SingularValueDecomposer` used for the planar check with
  a tolerance of `4 * Math.ulp(1.0)` (using `SingularValueDecomposer.setEps` from irurueta-algebra 1.5.0) and derive
  the SVD noise floor from it, instead of the fixed `1e-12`. As a result `setPlanarThreshold` is no longer capped near
  `1e11`: thresholds such as the default `1e13` or larger make planar detection stricter again, while exactly planar
  scenes are still detected as planar (#57).
- `PinholeCameraTest` no longer round-trips a back-projected (singular) dual quadric through `project`, which failed
  intermittently on the dual-conic locus assertions; `project(DualQuadric)` is now tested with a non-degenerate dual
  quadric (#68).
- Made the `estimate_*` tests of `RANSACEuclideanTransformation2DRobustEstimatorTest` generate outliers well separated
  from the consensus threshold, so an outlier landing near it can no longer be captured by a slightly wrong model and
  fail the tests intermittently (#70).
- Measured the `estimate_*` tests of the 29 sibling 2D transformation robust estimator test classes of #70 for
  intermittent failures. Four were flaky; three are fixed by conditioning their test data or tolerances rather than by
  separating outliers: `PROSACEuclideanTransformation2DRobustEstimatorTest` now also retries colinear draws whose
  translation is inaccurate (as it already did for the rotation, at most twice per run; root cause tracked in #75),
  `PROMedSLineCorrespondenceAffineTransformation2DRobustEstimatorTest` rejects ill-conditioned random affine
  transformations and uses a tighter stop threshold, and
  `PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimatorTest` uses a tighter stop threshold for its
  non-refined estimate. `MSACPointCorrespondenceAffineTransformation2DRobustEstimatorTest` is left unchanged: its
  non-refined estimate still fails in about 2 of every million datasets, which no tight tolerance can absorb. The other
  25 classes showed no failures (#71).
- `EuclideanTransformation2DRefiner` no longer returns a wrong translation on colinear data: it now fits the signed
  coordinate residuals (x and y), which are smooth at the solution, instead of the unsigned point distance, and uses a
  tighter fitter tolerance, so Levenberg-Marquardt no longer stops early (#75).
- Fixed the `undistort` of the lens distortion models returning a wrong point, without an exception, beyond the fold of
  the model, and rejecting valid points. `BrownConradyDistortion`, `RationalDistortion` and `ThinPrismFisheyeDistortion`
  now return the point of the branch connected to the origin or throw `DistortionException`: `DistortionNewtonSolver`
  validates the result of the Newton iteration and, when it fails, follows the solution from the origin. The point of
  the outer branch is no longer returned (`k1 = -1`, `k2 = 0.4` at the distorted radius 0.6 gave 1.307), and a distorted
  point beyond the fold or the pole of its own start is now solved (`k1 = 0.5`, `k2 = -0.3` at the image of 1.1 threw,
  and rational `k4 = -1` at (1, 0) threw "Non finite residual"). `DivisionDistortion.undistort` throws
  `DistortionException` when `lambda r_d^2 > 1` (`lambda = 1` at (2, 0) returned 0.4). The cost of `undistort` of the
  Newton models rises from about 0.055 to 0.12 microseconds per point, and to about 0.37 for the points that need the
  continuation. `KannalaBrandtDistortion` keeps its behaviour, now documented: the image of a point beyond its fold
  can also be the image of a point inside it (`k1 = -0.9`: the image of 0.8 is un-distorted to 0.5993) (#129).

### Documentation

- Documented the algorithms in depth: derivations, equations and figures across the Antora pages, a new Notation
  page, and literature references in the Javadoc that link to the published pages (#46).
- The documentation site is now published under a stable `latest` path
  (`https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/`) instead of the version number, so
  links to its pages survive releases (#46).
- Documented the triangulators, the lens distortion models, `DistortedPinholeCamera` and the distortion estimators in
  depth. There are now pages per triangulation method (a comparison page, ear clipping, Delaunay, constrained
  Delaunay, convex hull, alpha shapes, Cocone and automatic), per distortion model (`RadialDistortion`,
  Brown-Conrady, rational, Kannala-Brandt, field of view, thin prism fisheye and division), for `DistortedPinholeCamera`
  and for the distortion estimators (overview, Brown radial, linear fits, rational, field of view and robust
  estimators and refiners), each with derivations, figures computed with the library, validity ranges, examples with
  their results and references. The sections that moved from the pages on triangles and polygons, lens distortion and
  estimators keep their anchors as short links to the new pages. The home page, the notation page and the
  bibliography list the new pages and symbols (#121).
- Corrected the Javadoc of `LMSERadialDistortionEstimator`: it said that only the first 6 correspondences were used
  (in three places) and that at least 2 points are always required. The number of correspondences used and required
  depends on the number of coefficients to estimate (`numKParams`). Also corrected the Javadoc of `DivisionDistortion`
  (COLMAP has the division model since version 4.0.0) and of `CoconeTriangulator3D` (the returned surface is always
  closed). Only comments changed (#121).

## [1.6.2] - 2026-11-24

### Changed

- Updated the `irurueta-numerical` compile dependency from 1.6.1 to 1.7.1.

## [1.6.1] - 2026-11-14

### Changed

- Updated compile-scope dependencies: `irurueta-statistics`, `irurueta-sorting` and `irurueta-algebra` from 1.4.0
  to 1.4.1, and `irurueta-numerical` from 1.6.0 to 1.6.1.

## [1.6.0] - 2026-07-23

### Added

- New Antora-based documentation site (`docs/`) covering the library's core geometric entities in depth --
  transformations, rotations, points/lines/planes, conics/quadrics (including their duals), triangles/polygons,
  the pinhole camera model, and boxes/KD-trees -- along with the robust estimator families, each grounded in the
  actual source and cross-referenced against a shared bibliography.

### Changed

- Raised the Java compiler source/target and CI JDK version from 17 to 21.
- Replaced the standalone `sonar-scanner` CLI step in the GitHub workflows with the `sonar-maven-plugin`
  (`mvn sonar:sonar`), so SonarCloud analysis runs under the same JDK 21 toolchain as the rest of the build.
  Sonar organization/project key/host settings moved from `sonar-project.properties` (removed) into
  `pom.xml` properties.

## [1.5.0] - 2026-03-03

### Changed

- Updated the `irurueta-numerical` compile dependency to version 1.5.0.

## [1.4.0] - 2025-12-18

### Changed

- Updated the `irurueta-numerical` compile dependency to version 1.4.0.

## [1.3.2] - 2025-09-22

### Changed

- Bumped compile-scope dependencies `irurueta-algebra` and `irurueta-numerical` to version 1.3.2.

## [1.3.1] - 2025-09-19

No user-facing changes in this release — it consists solely of build tooling, CI workflow, and test-only updates.

## [1.3.0] - 2024-12-05

### Changed

- Raised the minimum required Java version from Java 7 to Java 17 (**breaking change** for consumers still on
  older JDKs).
- Bumped compile-scope dependencies: `irurueta-statistics` to 1.3.2, `irurueta-sorting` to 1.3.1,
  `irurueta-algebra` to 1.3.0, `irurueta-numerical` to 1.3.0.
- Large source-wide, non-behavioral refactor: adoption of local-variable type inference (`var`), removal of the
  `m`-prefix convention from private fields, and migration of the test suite from JUnit 4 to JUnit 5. No
  functional or public API signature changes were found.

## [1.2.0] - 2023-12-04

### Changed

- Renamed `RobustEstimatorMethod` enum constants `LMedS`/`PROMedS` to `LMEDS`/`PROMEDS` throughout every robust
  estimator in `com.irurueta.geometry.estimators` (**breaking change**).
- Renamed `PinholeCameraEstimatorType` enum constants `EPnP_PINHOLE_CAMERA_ESTIMATOR`/`UPnP_PINHOLE_CAMERA_ESTIMATOR`
  to `EPNP_PINHOLE_CAMERA_ESTIMATOR`/`UPNP_PINHOLE_CAMERA_ESTIMATOR` (**breaking change**).
- Bumped dependencies: `irurueta-statistics`, `irurueta-sorting`, `irurueta-algebra` to 1.2.0, `irurueta-numerical`
  to 1.2.1.
- `Rotation3D` now explicitly implements `Serializable`.

### Fixed

- `NotLocusException` changed from package-private to `public`, so it can now be referenced and caught outside
  `com.irurueta.geometry`, even though many public methods (e.g. `Circle.getTangentLineAt`,
  `Conic.getTangentLineAt`, `Ellipse.getTangentLineAt`) already declared it in their `throws` clause.

## [1.1.0] - 2021-12-11

Initial release.

### Added

- Core 2D/3D geometric primitives: points (homogeneous/inhomogeneous), lines, planes, circles, spheres, ellipses,
  ellipsoids, triangles, polygons, boxes, rectangles, conics/dual conics, quadrics/dual quadrics.
- Rotation types and utilities: 2D rotations, 3D rotations (matrix, axis-angle, quaternion) with conversions
  between representations.
- 2D and 3D geometric transformations: Euclidean, similarity/metric, affine, and projective transformations.
- Pinhole camera model: camera representation, intrinsic parameters, and camera estimation via DLT, EPnP, and
  UPnP point/line-plane correspondence estimators.
- Robust estimation framework for fitting geometric entities (points, lines, planes, circles, conics, quadrics,
  transformations, cameras) from noisy/outlier-contaminated data, supporting RANSAC, LMedS, MSAC, PROSAC, and
  PROMedS algorithms.
- Non-linear refiners to improve initial robust-estimator results for transformations, cameras, and points using
  inlier data.
- Point-in-polygon triangulation (Van Gogh triangulator) for 2D and 3D polygons.
- Spatial indexing via KD-trees (2D/3D) for nearest-neighbor queries.
- Accuracy/uncertainty representation classes for 2D/3D estimation results.
- Comprehensive exception hierarchy for geometric error conditions (coincident/colinear/coplanar points,
  degenerate configurations, locking, normalization, etc.).

[Unreleased]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.6.2...HEAD
[1.6.2]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.6.1...1.6.2
[1.6.1]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.6.0...1.6.1
[1.6.0]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.5.0...1.6.0
[1.5.0]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.4.0...1.5.0
[1.4.0]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.3.2...1.4.0
[1.3.2]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.3.1...1.3.2
[1.3.1]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.3.0...1.3.1
[1.3.0]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.2.0...1.3.0
[1.2.0]: https://github.com/albertoirurueta/irurueta-geometry/compare/1.1.0...1.2.0
[1.1.0]: https://github.com/albertoirurueta/irurueta-geometry/releases/tag/1.1.0
