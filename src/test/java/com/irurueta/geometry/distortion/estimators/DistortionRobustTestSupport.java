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
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Support to test the robust estimators of lens distortions: generates points with a proportion of outliers.
 */
final class DistortionRobustTestSupport {

    /**
     * Percentage of outliers for which the robust estimators are tested.
     */
    static final int PERCENTAGE_OUTLIER = 20;

    /**
     * Number of points used in tests.
     */
    static final int NUM_POINTS = 300;

    /**
     * Standard deviation of the noise used in tests.
     */
    static final double NOISE = 1e-3;

    /**
     * Maximum ratio of test points where the estimated distortion can be undefined.
     */
    static final double MAX_UNDEFINED_RATIO = 0.01;

    private static final int NUM_TEST_POINTS = 400;

    private static final long TEST_SEED = 4321L;

    /**
     * Minimum displacement of an outlier, which is clearly above the default thresholds.
     */
    private static final double MIN_OUTLIER_OFFSET = 0.02;

    /**
     * Maximum displacement of an outlier.
     */
    private static final double MAX_OUTLIER_OFFSET = 0.2;

    private DistortionRobustTestSupport() {
    }

    /**
     * Generates points where a percentage of the distorted ones are replaced by outliers.
     *
     * @param kind      kind of distortion.
     * @param numPoints number of points.
     * @param noise     standard deviation of the noise of inliers.
     * @param seed      seed of the random generator.
     * @return generated data.
     * @throws DistortionException if points cannot be distorted.
     */
    public static Data generate(final DistortionKind kind, final int numPoints, final double noise, final long seed)
            throws DistortionException {
        final var data = DistortionTestData.generate(kind, numPoints, noise, seed);
        final var random = new Random(seed + 2);

        final var numOutliers = numPoints * PERCENTAGE_OUTLIER / 100;
        final var outlier = new boolean[numPoints];
        var count = 0;
        while (count < numOutliers) {
            final var index = random.nextInt(numPoints);
            if (!outlier[index]) {
                outlier[index] = true;
                count++;
            }
        }

        final var distorted = new ArrayList<Point2D>();
        final var qualityScores = new double[numPoints];
        for (var i = 0; i < numPoints; i++) {
            final var point = data.distortedPoints().get(i);
            if (outlier[i]) {
                final var offset = MIN_OUTLIER_OFFSET + (MAX_OUTLIER_OFFSET - MIN_OUTLIER_OFFSET) * random.nextDouble();
                final var angle = 2.0 * Math.PI * random.nextDouble();
                distorted.add(new InhomogeneousPoint2D(point.getInhomX() + offset * Math.cos(angle),
                        point.getInhomY() + offset * Math.sin(angle)));
                qualityScores[i] = 0.4 * random.nextDouble();
            } else {
                distorted.add(point);
                qualityScores[i] = 0.6 + 0.4 * random.nextDouble();
            }
        }
        return new Data(data.parameters(), data.undistortedPoints(), distorted, qualityScores);
    }

    /**
     * Root mean square distance between the points distorted by the estimated distortion and by the real one, at
     * random points in the range of the data. The points where the estimated distortion is not defined (which can
     * only happen with {@code RationalDistortion}, a few thousandths beyond the range covered by the inliers) are
     * not taken into account, although at most {@link #MAX_UNDEFINED_RATIO} of them are allowed.
     *
     * @param kind   kind of distortion.
     * @param result estimated distortion.
     * @return root mean square distance, or {@link Double#POSITIVE_INFINITY} if the result is not defined at too
     * many points.
     * @throws DistortionException if points cannot be distorted by the real distortion.
     */
    public static double error(final DistortionKind kind, final NormalizedDistortion result)
            throws DistortionException {
        final var expected = DistortionTestData.parameters(kind);
        final var points = DistortionFitterTestSupport.random(kind, expected, NUM_TEST_POINTS, TEST_SEED);
        final var undistorted = new InhomogeneousPoint2D();
        final var distorted = new InhomogeneousPoint2D();
        var sum = 0.0;
        var numDefined = 0;
        for (var i = 0; i < NUM_TEST_POINTS; i++) {
            undistorted.setInhomogeneousCoordinates(points.ux[i], points.uy[i]);
            try {
                result.distort(undistorted, distorted);
            } catch (final NotSupportedException | DistortionException e) {
                continue;
            }
            final var ex = distorted.getInhomX() - points.dx[i];
            final var ey = distorted.getInhomY() - points.dy[i];
            sum += ex * ex + ey * ey;
            numDefined++;
        }
        if (numDefined < NUM_TEST_POINTS * (1.0 - MAX_UNDEFINED_RATIO)) {
            return Double.POSITIVE_INFINITY;
        }
        return Math.sqrt(sum / numDefined);
    }

    /**
     * Points with outliers.
     *
     * @param parameters        real parameters.
     * @param undistortedPoints undistorted points.
     * @param distortedPoints   distorted points, with noise and outliers.
     * @param qualityScores     quality scores, larger for inliers.
     */
    record Data(double[] parameters, List<Point2D> undistortedPoints, List<Point2D> distortedPoints,
                double[] qualityScores) {
    }
}
