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
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Synthetic data used to test robust radial distortion estimators.
 *
 * @param distortion       radial distortion used to generate the data.
 * @param undistortedPoints ideal undistorted points.
 * @param exactPoints      distorted points without noise nor outliers.
 * @param measuredPoints   distorted points with noise and outliers.
 * @param qualityScores    quality score of each point (larger for inliers).
 */
record RadialDistortionTestData(RadialDistortion distortion, List<Point2D> undistortedPoints,
                                List<Point2D> exactPoints, List<Point2D> measuredPoints, double[] qualityScores) {

    /**
     * Generates data.
     *
     * @param random              random generator.
     * @param distortion          radial distortion used to generate the data.
     * @param minX                minimum x coordinate of undistorted points.
     * @param maxX                maximum x coordinate of undistorted points.
     * @param minY                minimum y coordinate of undistorted points.
     * @param maxY                maximum y coordinate of undistorted points.
     * @param numPoints           number of points to generate.
     * @param percentageOutliers  percentage of points being outliers.
     * @param noiseStd            standard deviation of noise added to all the points.
     * @param outlierStd          standard deviation of the additional error added to outliers.
     * @return generated data.
     */
    public static RadialDistortionTestData generate(
            final Random random, final RadialDistortion distortion, final double minX, final double maxX,
            final double minY, final double maxY, final int numPoints, final int percentageOutliers,
            final double noiseStd, final double outlierStd) throws DistortionException {
        final var undistorted = new ArrayList<Point2D>();
        final var exact = new ArrayList<Point2D>();
        final var measured = new ArrayList<Point2D>();
        final var scores = new double[numPoints];
        for (var i = 0; i < numPoints; i++) {
            final var undistortedPoint = new InhomogeneousPoint2D(
                    minX + random.nextDouble() * (maxX - minX), minY + random.nextDouble() * (maxY - minY));
            final var exactPoint = new InhomogeneousPoint2D();
            distortion.distort(undistortedPoint, exactPoint);

            var errorX = noiseStd * random.nextGaussian();
            var errorY = noiseStd * random.nextGaussian();
            if (random.nextInt(100) < percentageOutliers) {
                errorX += outlierStd * random.nextGaussian();
                errorY += outlierStd * random.nextGaussian();
                scores[i] = random.nextDouble() * 0.5;
            } else {
                scores[i] = 1.0 + random.nextDouble();
            }

            undistorted.add(undistortedPoint);
            exact.add(exactPoint);
            measured.add(new InhomogeneousPoint2D(exactPoint.getInhomX() + errorX, exactPoint.getInhomY() + errorY));
        }

        return new RadialDistortionTestData(distortion, undistorted, exact, measured, scores);
    }

    /**
     * Creates a radial distortion with provided coefficients, center and intrinsic parameters.
     *
     * @param kParams coefficients.
     * @param center  distortion center, or null.
     * @param fx      horizontal focal length.
     * @param fy      vertical focal length.
     * @param skew    skew.
     * @return radial distortion.
     * @throws RadialDistortionException if intrinsic parameters are not valid.
     */
    public static RadialDistortion createDistortion(
            final double[] kParams, final Point2D center, final double fx, final double fy, final double skew)
            throws RadialDistortionException {
        return new RadialDistortion(kParams, center, fx, fy, skew);
    }
}
