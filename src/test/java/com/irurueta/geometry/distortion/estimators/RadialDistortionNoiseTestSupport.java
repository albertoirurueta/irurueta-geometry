/*
 * Copyright (C) 2013 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;
import com.irurueta.geometry.refiners.RadialDistortionRefiner;
import com.irurueta.geometry.refiners.RefinerException;

import java.util.Arrays;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

/**
 * Support code shared by the tests of the radial distortion estimators with noisy points.
 */
final class RadialDistortionNoiseTestSupport {

    /**
     * Number of noisy points used on accuracy tests.
     */
    static final int NOISY_POINTS = 500;

    /**
     * Fixed seeds, so that tests are deterministic.
     */
    static final long[] SEEDS = {1L, 2L, 3L, 4L, 5L, 6L, 7L, 8L, 9L, 10L, 11L};

    /**
     * Focal length used on pixel scenarios.
     */
    private static final double PIXEL_FOCAL_LENGTH = 800.0;

    /**
     * Coefficients (in normalized coordinates) used by the scenarios.
     */
    private static final double[] K_PARAMS = {-0.15, 0.05, -0.01};

    /**
     * Number of grid points per axis used to measure the error of a model.
     */
    private static final int GRID_SIZE = 21;

    private RadialDistortionNoiseTestSupport() {
    }

    /**
     * Describes the geometry of a test: a distortion, the region where undistorted points are generated and the
     * standard deviation of the noise.
     *
     * @param distortion distortion generating the data.
     * @param minX       minimum x coordinate of undistorted points.
     * @param maxX       maximum x coordinate of undistorted points.
     * @param minY       minimum y coordinate of undistorted points.
     * @param maxY       maximum y coordinate of undistorted points.
     * @param noiseStd   standard deviation of the noise.
     * @param numKParams number of coefficients.
     */
    record Scenario(RadialDistortion distortion, double minX, double maxX, double minY, double maxY,
                    double noiseStd, int numKParams) {

        public Point2D center() {
            return distortion.getCenter();
        }

        public double focalLength() {
            return distortion.getHorizontalFocalLength();
        }
    }

    /**
     * Creates a scenario.
     *
     * @param numKParams number of coefficients (1 to 3).
     * @param pixels     true to use pixel coordinates (focal length 800, center not at the origin), false to use
     *                   normalized coordinates.
     * @return scenario.
     * @throws RadialDistortionException never happens.
     */
    public static Scenario scenario(final int numKParams, final boolean pixels) throws RadialDistortionException {
        final var kParams = Arrays.copyOf(K_PARAMS, numKParams);
        if (pixels) {
            final var center = new InhomogeneousPoint2D(640.0, 480.0);
            final var distortion = new RadialDistortion(kParams, center, PIXEL_FOCAL_LENGTH, PIXEL_FOCAL_LENGTH,
                    0.0);
            return new Scenario(distortion, 0.0, 1280.0, 0.0, 960.0, 1.0, numKParams);
        }
        final var center = new InhomogeneousPoint2D(0.05, -0.03);
        final var distortion = new RadialDistortion(kParams, center, 1.0, 1.0, 0.0);
        return new Scenario(distortion, -1.0, 1.0, -1.0, 1.0, 0.002, numKParams);
    }

    /**
     * Generates noisy data without outliers.
     *
     * @param scenario scenario.
     * @param random   random generator.
     * @param numPoints number of points.
     * @param noiseStd standard deviation of noise.
     * @return generated data.
     */
    public static RadialDistortionTestData generate(final Scenario scenario, final Random random, final int numPoints,
                                             final double noiseStd) throws DistortionException {
        return RadialDistortionTestData.generate(random, scenario.distortion(), scenario.minX(), scenario.maxX(),
                scenario.minY(), scenario.maxY(), numPoints, 0, noiseStd, 0.0);
    }

    /**
     * Configures an estimator for a scenario.
     *
     * @param estimator estimator.
     * @param scenario  scenario.
     * @throws Exception if configuration fails.
     */
    public static void configure(final RadialDistortionEstimator estimator, final Scenario scenario) throws Exception {
        estimator.setNumKParams(scenario.numKParams());
        estimator.setIntrinsic(scenario.center(), scenario.focalLength(), scenario.focalLength(), 0.0);
    }

    /**
     * Gets the RMS difference (per coordinate) between the points distorted by two models, over a grid covering
     * the region of the scenario.
     *
     * @param a        1st model.
     * @param b        2nd model.
     * @param scenario scenario.
     * @return RMS difference.
     * @throws DistortionException  never happens.
     * @throws NotSupportedException never happens.
     */
    public static double rmsDifference(final RadialDistortion a, final RadialDistortion b, final Scenario scenario)
            throws DistortionException, NotSupportedException {
        var sum = 0.0;
        for (var i = 0; i < GRID_SIZE; i++) {
            for (var j = 0; j < GRID_SIZE; j++) {
                final var x = scenario.minX() + (scenario.maxX() - scenario.minX()) * i / (GRID_SIZE - 1);
                final var y = scenario.minY() + (scenario.maxY() - scenario.minY()) * j / (GRID_SIZE - 1);
                final var point = new InhomogeneousPoint2D(x, y);
                final var pa = a.distort(point);
                final var pb = b.distort(point);
                final var dx = pa.getInhomX() - pb.getInhomX();
                final var dy = pa.getInhomY() - pb.getInhomY();
                sum += dx * dx + dy * dy;
            }
        }
        return Math.sqrt(sum / (2.0 * GRID_SIZE * GRID_SIZE));
    }

    /**
     * Fits all the points with a {@link RadialDistortionRefiner}, which is an independent unweighted least
     * squares fit.
     *
     * @param scenario  scenario.
     * @param undistorted undistorted points.
     * @param distorted distorted (measured) points.
     * @return fitted distortion.
     * @throws Exception if the fit fails.
     */
    public static RadialDistortion refine(final Scenario scenario, final List<Point2D> undistorted,
                                   final List<Point2D> distorted) throws Exception {
        final var initial = new RadialDistortion(new double[scenario.numKParams()], scenario.center(),
                scenario.focalLength(), scenario.focalLength(), 0.0);
        final var inliers = new BitSet(undistorted.size());
        inliers.set(0, undistorted.size());
        final var refiner = new RadialDistortionRefiner(initial, false, inliers, new double[undistorted.size()],
                undistorted.size(), undistorted, distorted, 1.0);
        try {
            return refiner.refine();
        } catch (final RefinerException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Gets the median of the values.
     *
     * @param values values.
     * @return median.
     */
    public static double median(final double[] values) {
        final var sorted = values.clone();
        Arrays.sort(sorted);
        return sorted[sorted.length / 2];
    }
}
