/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.geometry.distortion;

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

/**
 * Scans coefficients, directions and radii of every distortion model with a fold (where the distorted radius stops
 * growing), and checks that {@code undistort(distort(p))} is {@code p} before the fold, and that beyond it
 * {@code undistort} either throws a {@link DistortionException} or returns a point of the branch connected to the
 * origin whose image is the input, never a wrong point.
 * <p>
 * The fold is found with a fine scan of the determinant of the Jacobian of {@code distort}, which does not use any
 * of the code that solves the inverse problem.
 */
class DistortionFoldTest {

    private static final int NUM_DIRECTIONS = 8;

    // maximum radius (normalised coordinates) searched for the fold
    private static final double MAX_RADIUS = 2.0;

    private static final double SCAN_STEP = 2e-3;

    private static final double DERIVATIVE_STEP = 1e-6;

    private static final double FOLD_TOLERANCE = 1e-10;

    private static final double POSITION_ERROR = 1e-6;

    private static final double IMAGE_ERROR = 1e-6;

    // At the fold the image is flat, so a preimage is only known up to about the square root of the machine
    // precision: a point this close (relative) to the fold is not considered to be beyond it.
    private static final double FOLD_RELATIVE_MARGIN = 1e-6;

    private static final double[] INSIDE_FRACTIONS = {0.05, 0.25, 0.5, 0.75, 0.9, 0.95, 0.99};

    private static final double[] BEYOND_FRACTIONS = {1.001, 1.01, 1.05, 1.2, 1.5, 2.0, 3.0};

    private static final double[] DISTORTED_RADIUS_FRACTIONS = {0.1, 0.5, 0.9, 0.99, 1.0, 1.01, 1.1, 1.5, 2.0, 3.0};

    @Test
    void undistort_whenBrownConradyIsRadial_neverReturnsWrongPoint() throws Exception {
        final var cases = new ArrayList<Distortion>();
        for (final var k1 : new double[]{-0.5, -0.3, -0.1, 0.0, 0.2, 0.5}) {
            for (final var k2 : new double[]{-0.2, 0.0, 0.1, 0.3}) {
                for (final var k3 : new double[]{-0.05, 0.0, 0.05}) {
                    cases.add(new BrownConradyDistortion(k1, k2, 0.0, 0.0, k3));
                }
            }
        }

        scan("BrownConrady (no tangential)", cases);
    }

    @Test
    void undistort_whenBrownConradyHasTangentialTerms_neverReturnsWrongPoint() throws Exception {
        final var cases = new ArrayList<Distortion>();
        for (final var k1 : new double[]{-0.4, -0.2, 0.1}) {
            for (final var k2 : new double[]{-0.1, 0.1}) {
                for (final var p1 : new double[]{-0.02, 0.0, 0.02}) {
                    for (final var p2 : new double[]{-0.02, 0.0, 0.02}) {
                        cases.add(new BrownConradyDistortion(k1, k2, p1, p2, 0.0));
                    }
                }
            }
        }

        scan("BrownConrady (tangential)", cases);
    }

    @Test
    void undistort_whenRational_neverReturnsWrongPoint() throws Exception {
        final var cases = new ArrayList<Distortion>();
        for (final var k1 : new double[]{-0.3, 0.0, 0.3}) {
            for (final var k2 : new double[]{0.0, 0.1}) {
                for (final var k4 : new double[]{-0.5, -0.2, 0.3, 1.0}) {
                    for (final var k5 : new double[]{0.0, 0.1}) {
                        for (final var p : new double[]{0.0, 0.01}) {
                            cases.add(new RationalDistortion(k1, k2, p, p, 0.0, k4, k5, 0.0));
                        }
                    }
                }
            }
        }

        scan("Rational", cases);
    }

    @Test
    void undistort_whenKannalaBrandt_neverReturnsWrongPoint() throws Exception {
        final var cases = new ArrayList<Distortion>();
        for (final var k1 : new double[]{-0.9, -0.5, -0.1, 0.0, 0.1}) {
            for (final var k2 : new double[]{-0.1, 0.0, 0.1}) {
                for (final var k4 : new double[]{0.0, 0.01}) {
                    cases.add(new KannalaBrandtDistortion(k1, k2, 0.0, k4));
                }
            }
        }

        scan("KannalaBrandt", cases);
    }

    @Test
    void undistort_whenThinPrismFisheye_neverReturnsWrongPoint() throws Exception {
        final var cases = new ArrayList<Distortion>();
        for (final var k1 : new double[]{-0.3, -0.1, 0.1}) {
            for (final var k2 : new double[]{-0.05, 0.0, 0.05}) {
                for (final var p : new double[]{0.0, 0.01}) {
                    for (final var s : new double[]{0.0, 0.01}) {
                        cases.add(new ThinPrismFisheyeDistortion(k1, k2, p, p, 0.0, 0.0, s, s));
                    }
                }
            }
        }

        scan("ThinPrismFisheye", cases);
    }

    @Test
    void undistort_whenDivision_neverReturnsWrongPoint() throws Exception {
        final var cases = new ArrayList<Distortion>();
        for (final var lambda : new double[]{-1.0, -0.5, -0.1, 0.0, 0.1, 0.5, 1.0, 2.0}) {
            cases.add(new DivisionDistortion(lambda));
        }

        scan("Division", cases);
    }

    @Test
    void isUndistortedPointValid_whenRadialScanned_isTrueExactlyForRightPoints() throws Exception {
        var valid = 0;
        var invalid = 0;
        for (final var k1 : new double[]{-0.5, -0.3, -0.1, 0.0, 0.2, 0.5}) {
            for (final var k2 : new double[]{-0.2, 0.0, 0.1, 0.3}) {
                final var distortion = new RadialDistortion(k1, k2);
                final var label = "Radial k1=" + k1 + " k2=" + k2;

                for (var d = 0; d < NUM_DIRECTIONS; d++) {
                    final var angle = Math.PI * 2.0 * d / NUM_DIRECTIONS + 0.1;
                    final var ux = Math.cos(angle);
                    final var uy = Math.sin(angle);
                    final var fold = findFold(distortion, ux, uy);
                    final var maxRadius = distortedRadius(distortion, ux, uy, fold);

                    for (final var fraction : DISTORTED_RADIUS_FRACTIONS) {
                        checkRadialTarget(distortion, label, ux * maxRadius * fraction, uy * maxRadius * fraction);
                    }
                    for (final var fraction : BEYOND_FRACTIONS) {
                        final var radius = fold * fraction;
                        final var target = new InhomogeneousPoint2D();
                        distortion.distort(new InhomogeneousPoint2D(ux * radius, uy * radius), target);
                        checkRadialTarget(distortion, label, target.getInhomX(), target.getInhomY());

                        // the point itself is valid only when it is before the fold
                        final var point = new InhomogeneousPoint2D(ux * radius, uy * radius);
                        final var expected = isConnected(distortion, point.getInhomX(), point.getInhomY());
                        final var actual = distortion.isUndistortedPointValid(target, point, IMAGE_ERROR);
                        assertEquals(expected, actual,
                                label + " direction=" + angle + " radius=" + radius + " (fold at " + fold + ")");
                        if (actual) {
                            valid++;
                        } else {
                            invalid++;
                        }
                    }
                }
            }
        }

        // the scan must contain points of both kinds, otherwise it checks nothing
        assertTrue(valid > 0);
        assertTrue(invalid > 0);
    }

    private static void scan(final String name, final List<Distortion> cases) throws Exception {
        for (final var distortion : cases) {
            final var label = name + " " + Arrays.toString(distortion.getParameters());

            for (var d = 0; d < NUM_DIRECTIONS; d++) {
                final var angle = Math.PI * 2.0 * d / NUM_DIRECTIONS + 0.1;
                final var ux = Math.cos(angle);
                final var uy = Math.sin(angle);
                final var fold = findFold(distortion, ux, uy);
                final var where = label + " direction=" + angle + " (fold at " + fold + ")";

                // inside the fold the round trip must return the point
                for (final var fraction : INSIDE_FRACTIONS) {
                    final var radius = fold * fraction;
                    final var point = new InhomogeneousPoint2D(ux * radius, uy * radius);
                    final var distorted = new InhomogeneousPoint2D();
                    distortion.distort(point, distorted);

                    final var undistorted = new InhomogeneousPoint2D();
                    try {
                        distortion.undistort(distorted, undistorted);
                    } catch (final DistortionException e) {
                        fail(where + ": valid point rejected at radius " + radius + ": " + e.getMessage());
                    }
                    assertEquals(0.0, distance(point, undistorted), POSITION_ERROR,
                            where + ": wrong round trip at radius " + radius + ", returned "
                                    + undistorted.getInhomX() + "," + undistorted.getInhomY());
                }

                // images of points beyond the fold
                for (final var fraction : BEYOND_FRACTIONS) {
                    final var radius = fold * fraction;
                    final var image = distortOrNull(distortion, ux * radius, uy * radius);
                    if (image != null) {
                        checkTarget(distortion, where + " image of radius " + radius, image.getInhomX(),
                                image.getInhomY());
                    }
                }

                // arbitrary distorted points from below to far beyond the maximum distorted radius
                final var maxRadius = distortedRadius(distortion, ux, uy, fold);
                for (final var fraction : DISTORTED_RADIUS_FRACTIONS) {
                    checkTarget(distortion, where + " distorted radius " + maxRadius * fraction + " (maximum "
                            + maxRadius + ")", ux * maxRadius * fraction, uy * maxRadius * fraction);
                }
            }
        }
    }

    private static void checkTarget(final Distortion distortion, final String where, final double x, final double y)
            throws Exception {
        final var target = new InhomogeneousPoint2D(x, y);
        final var result = new InhomogeneousPoint2D();
        try {
            distortion.undistort(target, result);
        } catch (final DistortionException e) {
            // rejecting a point beyond the fold is allowed
            return;
        }

        final var rx = result.getInhomX();
        final var ry = result.getInhomY();
        assertTrue(Double.isFinite(rx) && Double.isFinite(ry), where + ": not finite result " + rx + "," + ry);

        final var image = distortOrNull(distortion, rx, ry);
        assertTrue(image != null, where + ": result " + rx + "," + ry + " cannot be distorted");
        // the error is relative to the size of the target, as images next to a pole are huge
        assertEquals(0.0, Math.hypot(image.getInhomX() - x, image.getInhomY() - y),
                IMAGE_ERROR * (1.0 + Math.hypot(x, y)),
                where + ": wrong point " + rx + "," + ry + " returned without exception, its image is "
                        + image.getInhomX() + "," + image.getInhomY() + " instead of " + x + "," + y);
        assertTrue(isConnected(distortion, rx, ry),
                where + ": point " + rx + "," + ry + " is beyond the fold, returned without exception");
    }

    private static void checkRadialTarget(final RadialDistortion distortion, final String label, final double x,
                                          final double y) throws DistortionException {
        final var target = new InhomogeneousPoint2D(x, y);
        final var result = new InhomogeneousPoint2D();
        distortion.undistort(new InhomogeneousPoint2D(x, y), result, 2000, 1e-14);

        // independent decision of whether the result is right
        final var image = distortOrNull(distortion, result.getInhomX(), result.getInhomY());
        final var right = image != null
                && Math.hypot(image.getInhomX() - x, image.getInhomY() - y) <= IMAGE_ERROR
                && isConnected(distortion, result.getInhomX(), result.getInhomY());

        assertEquals(right, distortion.isUndistortedPointValid(target, result, IMAGE_ERROR),
                label + " target " + x + "," + y + " result " + result.getInhomX() + "," + result.getInhomY());
    }

    /**
     * Finds the radius, along a direction, where the determinant of the Jacobian of the map stops being positive
     * (the fold) or the map cannot be evaluated, using a fine scan and a bisection.
     */
    private static double findFold(final Distortion distortion, final double ux, final double uy) {
        var previous = 0.0;
        var radius = SCAN_STEP;
        while (radius <= MAX_RADIUS) {
            if (!(determinant(distortion, ux * radius, uy * radius) > 0.0)) {
                var low = previous;
                var high = radius;
                while (high - low > FOLD_TOLERANCE) {
                    final var middle = 0.5 * (low + high);
                    if (determinant(distortion, ux * middle, uy * middle) > 0.0) {
                        low = middle;
                    } else {
                        high = middle;
                    }
                }
                return low;
            }
            previous = radius;
            radius += SCAN_STEP;
        }
        return MAX_RADIUS;
    }

    /**
     * Largest distorted radius between the origin and the fold along a direction.
     */
    private static double distortedRadius(final Distortion distortion, final double ux, final double uy,
                                          final double fold) {
        var max = 0.0;
        final var steps = 500;
        for (var i = 1; i <= steps; i++) {
            final var radius = fold * i / steps;
            final var image = distortOrNull(distortion, ux * radius, uy * radius);
            if (image != null) {
                max = Math.max(max, Math.hypot(image.getInhomX(), image.getInhomY()));
            }
        }
        return max;
    }

    /**
     * Whether the determinant of the Jacobian is positive along the straight segment from the origin to a point,
     * sampled finely.
     */
    private static boolean isConnected(final Distortion distortion, final double x, final double y) {
        final var length = Math.hypot(x, y);
        final var n = (int) Math.ceil(length / (SCAN_STEP / 2.0)) + 1;
        for (var i = 1; i <= n; i++) {
            final var s = (1.0 - FOLD_RELATIVE_MARGIN) * i / n;
            if (!(determinant(distortion, x * s, y * s) > 0.0)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Determinant of the Jacobian of distort at a point, by central differences, or NaN if it cannot be computed.
     */
    private static double determinant(final Distortion distortion, final double x, final double y) {
        final var xp = distortOrNull(distortion, x + DERIVATIVE_STEP, y);
        final var xm = distortOrNull(distortion, x - DERIVATIVE_STEP, y);
        final var yp = distortOrNull(distortion, x, y + DERIVATIVE_STEP);
        final var ym = distortOrNull(distortion, x, y - DERIVATIVE_STEP);
        if (xp == null || xm == null || yp == null || ym == null) {
            return Double.NaN;
        }

        final var scale = 2.0 * DERIVATIVE_STEP;
        final var a = (xp.getInhomX() - xm.getInhomX()) / scale;
        final var b = (yp.getInhomX() - ym.getInhomX()) / scale;
        final var c = (xp.getInhomY() - xm.getInhomY()) / scale;
        final var d = (yp.getInhomY() - ym.getInhomY()) / scale;
        return a * d - b * c;
    }

    private static Point2D distortOrNull(final Distortion distortion, final double x, final double y) {
        final var result = new InhomogeneousPoint2D();
        try {
            distortion.distort(new InhomogeneousPoint2D(x, y), result);
        } catch (final DistortionException | com.irurueta.geometry.NotSupportedException e) {
            return null;
        }
        if (!Double.isFinite(result.getInhomX()) || !Double.isFinite(result.getInhomY())) {
            return null;
        }
        return result;
    }

    private static double distance(final Point2D a, final Point2D b) {
        return Math.hypot(a.getInhomX() - b.getInhomX(), a.getInhomY() - b.getInhomY());
    }
}
