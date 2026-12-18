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
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;

import java.util.Random;

/**
 * Generates pairs of undistorted and distorted points in normalised coordinates, as arrays, for any kind of
 * distortion.
 */
final class DistortionFitterTestSupport {

    /**
     * Minimum radius of random points.
     */
    private static final double MIN_RADIUS = 0.05;

    /**
     * Maximum radius of random points.
     */
    private static final double MAX_RADIUS = 0.8;

    private DistortionFitterTestSupport() {
    }

    /**
     * Generates random points of different radii and distorts them.
     *
     * @param kind       kind of distortion.
     * @param parameters parameters of the distortion.
     * @param n          number of points.
     * @param seed       seed of the random generator.
     * @return points.
     */
    public static Points random(final DistortionKind kind, final double[] parameters, final int n, final long seed)
            throws DistortionException {
        final var random = new Random(seed);
        final var ux = new double[n];
        final var uy = new double[n];
        for (var i = 0; i < n; i++) {
            final var radius = MIN_RADIUS + (MAX_RADIUS - MIN_RADIUS) * random.nextDouble();
            final var angle = 2.0 * Math.PI * random.nextDouble();
            ux[i] = radius * Math.cos(angle);
            uy[i] = radius * Math.sin(angle);
        }
        return distort(kind, parameters, ux, uy);
    }

    /**
     * Distorts the provided undistorted points.
     *
     * @param kind       kind of distortion.
     * @param parameters parameters of the distortion.
     * @param ux         x coordinates of undistorted points.
     * @param uy         y coordinates of undistorted points.
     * @return points.
     */
    public static Points distort(final DistortionKind kind, final double[] parameters, final double[] ux,
                          final double[] uy) throws DistortionException {
        final var distortion = (NormalizedDistortion) Distortion.create(kind, parameters);
        final var n = ux.length;
        final var points = new Points(n);
        final var undistorted = new InhomogeneousPoint2D();
        final var distorted = new InhomogeneousPoint2D();
        for (var i = 0; i < n; i++) {
            undistorted.setInhomogeneousCoordinates(ux[i], uy[i]);
            try {
                distortion.distort(undistorted, distorted);
            } catch (final NotSupportedException e) {
                throw new IllegalStateException(e);
            }
            points.ux[i] = ux[i];
            points.uy[i] = uy[i];
            points.dx[i] = distorted.getInhomX();
            points.dy[i] = distorted.getInhomY();
        }
        return points;
    }

    /**
     * Coordinates of the points.
     */
    public static final class Points {
        public final double[] ux;
        public final double[] uy;
        public final double[] dx;
        public final double[] dy;

        public Points(final int n) {
            ux = new double[n];
            uy = new double[n];
            dx = new double[n];
            dy = new double[n];
        }
    }
}
