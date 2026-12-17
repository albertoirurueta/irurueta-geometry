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
package com.irurueta.geometry.distortion.estimators;

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Synthetic data used to test the estimators of any kind of lens distortion, in normalised coordinates.
 *
 * @param kind              kind of distortion.
 * @param parameters        real parameters of the distortion.
 * @param undistortedPoints ideal undistorted points.
 * @param exactPoints       distorted points without noise.
 * @param distortedPoints   distorted points with noise.
 */
record DistortionTestData(DistortionKind kind, double[] parameters, List<Point2D> undistortedPoints,
                          List<Point2D> exactPoints, List<Point2D> distortedPoints) {

    private static final int NUM_TEST_POINTS = 400;

    /**
     * Gets parameters of a typical distortion of the given kind.
     *
     * @param kind kind of distortion.
     * @return parameters.
     */
    public static double[] parameters(final DistortionKind kind) {
        return switch (kind) {
            case BROWN_CONRADY_DISTORTION -> new double[]{-0.2, 0.05, 0.001, -0.002, 0.01};
            case RATIONAL_DISTORTION -> new double[]{-0.2, 0.05, 0.001, -0.002, 0.01, 0.05, 0.02, 0.01};
            case KANNALA_BRANDT_DISTORTION -> new double[]{0.05, -0.01, 0.002, -0.0005};
            case THIN_PRISM_FISHEYE_DISTORTION -> new double[]{0.05, -0.01, 0.001, -0.002, 0.003, -0.001, 0.002,
                    -0.003};
            case DIVISION_DISTORTION -> new double[]{-0.2};
            case FIELD_OF_VIEW_DISTORTION -> new double[]{1.2};
            default -> throw new IllegalArgumentException();
        };
    }

    /**
     * Gets the kinds supported by the estimators.
     *
     * @return supported kinds.
     */
    public static DistortionKind[] kinds() {
        return new DistortionKind[]{DistortionKind.BROWN_CONRADY_DISTORTION, DistortionKind.RATIONAL_DISTORTION,
                DistortionKind.KANNALA_BRANDT_DISTORTION, DistortionKind.THIN_PRISM_FISHEYE_DISTORTION,
                DistortionKind.DIVISION_DISTORTION, DistortionKind.FIELD_OF_VIEW_DISTORTION};
    }

    /**
     * Generates points with the typical parameters of the kind.
     *
     * @param kind      kind of distortion.
     * @param numPoints number of points.
     * @param noise     standard deviation of the gaussian noise added to distorted points.
     * @param seed      seed of the random generator.
     * @return generated data.
     * @throws DistortionException if points cannot be distorted.
     */
    public static DistortionTestData generate(final DistortionKind kind, final int numPoints, final double noise,
                                              final long seed) throws DistortionException {
        return generate(kind, parameters(kind), numPoints, noise, seed);
    }

    /**
     * Generates points.
     *
     * @param kind       kind of distortion.
     * @param parameters parameters of the distortion.
     * @param numPoints  number of points.
     * @param noise      standard deviation of the gaussian noise added to distorted points.
     * @param seed       seed of the random generator.
     * @return generated data.
     * @throws DistortionException if points cannot be distorted.
     */
    public static DistortionTestData generate(final DistortionKind kind, final double[] parameters,
                                              final int numPoints, final double noise, final long seed)
            throws DistortionException {
        final var points = DistortionFitterTestSupport.random(kind, parameters, numPoints, seed);
        final var random = new Random(seed + 1);
        final var undistorted = new ArrayList<Point2D>();
        final var exact = new ArrayList<Point2D>();
        final var distorted = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            undistorted.add(new InhomogeneousPoint2D(points.ux[i], points.uy[i]));
            exact.add(new InhomogeneousPoint2D(points.dx[i], points.dy[i]));
            distorted.add(new InhomogeneousPoint2D(points.dx[i] + noise * random.nextGaussian(),
                    points.dy[i] + noise * random.nextGaussian()));
        }
        return new DistortionTestData(kind, parameters, undistorted, exact, distorted);
    }

    /**
     * Distorts the provided undistorted points, without noise.
     *
     * @param kind       kind of distortion.
     * @param parameters parameters of the distortion.
     * @param ux         x coordinates of undistorted points.
     * @param uy         y coordinates of undistorted points.
     * @return generated data.
     * @throws DistortionException if points cannot be distorted.
     */
    public static DistortionTestData fromUndistorted(final DistortionKind kind, final double[] parameters,
                                                     final double[] ux, final double[] uy)
            throws DistortionException {
        final var points = DistortionFitterTestSupport.distort(kind, parameters, ux, uy);
        final var undistorted = new ArrayList<Point2D>();
        final var exact = new ArrayList<Point2D>();
        for (var i = 0; i < ux.length; i++) {
            undistorted.add(new InhomogeneousPoint2D(points.ux[i], points.uy[i]));
            exact.add(new InhomogeneousPoint2D(points.dx[i], points.dy[i]));
        }
        return new DistortionTestData(kind, parameters, undistorted, exact, exact);
    }

    /**
     * Root mean square distance between the points distorted by the estimated parameters and by the real ones, at
     * random points in the range used to generate data.
     *
     * @param kind      kind of distortion.
     * @param result    estimated parameters.
     * @param expected  real parameters.
     * @return root mean square distance.
     * @throws DistortionException if points cannot be distorted.
     */
    public static double rmsError(final DistortionKind kind, final double[] result, final double[] expected)
            throws DistortionException {
        final var expectedPoints = DistortionFitterTestSupport.random(kind, expected, NUM_TEST_POINTS, 4321L);
        final var resultPoints = DistortionFitterTestSupport.distort(kind, result, expectedPoints.ux,
                expectedPoints.uy);
        var sum = 0.0;
        for (var i = 0; i < NUM_TEST_POINTS; i++) {
            final var ex = resultPoints.dx[i] - expectedPoints.dx[i];
            final var ey = resultPoints.dy[i] - expectedPoints.dy[i];
            sum += ex * ex + ey * ey;
        }
        return Math.sqrt(sum / NUM_TEST_POINTS);
    }
}
