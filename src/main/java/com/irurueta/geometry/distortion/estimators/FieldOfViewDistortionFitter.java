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

import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.roots.BrentSingleRootEstimator;

/**
 * Fitter of {@link com.irurueta.geometry.distortion.FieldOfViewDistortion}, whose only parameter is {@code omega}.
 * The distorted radius of a point of radius {@code r} is {@code rho = atan(2 r tan(omega / 2)) / omega}, and the
 * point is scaled by {@code rho / r}, so the distance between the observed distorted point and the one predicted by
 * the model is minimised. The model is not linear, so the problem is solved for {@code q = omega^2}, since the
 * derivative of the cost with respect to {@code omega} is zero at {@code omega = 0}:
 * <ol>
 *     <li>The cost is evaluated on a coarse grid of values of {@code omega} in {@code [0, pi)}.</li>
 *     <li>The root of the derivative of the cost with respect to {@code q} is found with
 *     {@link BrentSingleRootEstimator} between the neighbours of the smallest value of the grid. The result is
 *     {@code omega = 0} when the minimum is at the first value and the derivative there is not negative.</li>
 * </ol>
 * Near {@code q = 0} the series of the distorted radius is used, which otherwise loses precision:
 * <pre>
 * rho = r (1 + q (1/12 - r^2/3) + q^2 (1/120 - r^2/12 + r^4/5) + ...)
 * </pre>
 * Points at the origin, and at a radius of {@code 0.5}, where the distorted radius does not depend on
 * {@code omega}, carry no information. At least 1 point with a different radius and non-zero weight is required.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-field-of-view.html">Distortion estimators: field of view</a>.
 */
class FieldOfViewDistortionFitter extends DistortionFitter {

    /**
     * Minimum number of points.
     */
    static final int MIN_POINTS = 1;

    /**
     * Radius where the distorted radius does not depend on {@code omega}.
     */
    static final double INVARIANT_RADIUS = 0.5;

    /**
     * Points whose radius is closer than this to {@code 0} or to {@link #INVARIANT_RADIUS} are discarded.
     */
    static final double RADIUS_TOLERANCE = 1e-12;

    /**
     * Values of {@code q max(1, r^2)} below this use the series of the distorted radius. The series is an expansion in
     * {@code r^2 q}, so its truncation error grows with the radius {@code r} of the point.
     */
    static final double SERIES_THRESHOLD = 1e-3;

    /**
     * Upper limit of {@code omega}, strictly below {@code pi}.
     */
    private static final double MAX_OMEGA = Math.PI - 1e-6;

    /**
     * Number of intervals of the grid of values of {@code omega}.
     */
    private static final int GRID_INTERVALS = 128;

    /**
     * Absolute tolerance of the root of the derivative, in {@code q}.
     */
    private static final double ROOT_TOLERANCE = 1e-14;

    /**
     * Constructor.
     */
    FieldOfViewDistortionFitter() {
        super();
    }

    @Override
    DistortionKind getKind() {
        return DistortionKind.FIELD_OF_VIEW_DISTORTION;
    }

    @Override
    int getMinNumberOfPoints() {
        return MIN_POINTS;
    }

    @Override
    double[] fit(final double[] ux, final double[] uy, final double[] dx, final double[] dy, final double[] weights,
                 final int n) throws DistortionEstimatorException {
        if (n < MIN_POINTS) {
            throw new DistortionEstimatorException("At least " + MIN_POINTS + " point is required");
        }

        // radius of the undistorted point, radius of the observed distorted point along the same direction, and
        // squared weight
        final var radii = new double[n];
        final var observed = new double[n];
        final var squaredWeights = new double[n];
        var count = 0;
        for (var i = 0; i < n; i++) {
            final var weight = weights != null ? weights[i] : 1.0;
            final var radius = Math.hypot(ux[i], uy[i]);
            if (weight == 0.0 || radius < RADIUS_TOLERANCE
                    || Math.abs(radius - INVARIANT_RADIUS) < RADIUS_TOLERANCE) {
                continue;
            }

            radii[count] = radius;
            observed[count] = (ux[i] * dx[i] + uy[i] * dy[i]) / radius;
            squaredWeights[count] = weight * weight;
            count++;
        }
        if (count == 0) {
            throw new DistortionEstimatorException(
                    "At least 1 point with non-zero weight, and a radius other than 0 and 0.5 is required");
        }

        final var q = findMinimum(radii, observed, squaredWeights, count);
        final var omega = Math.sqrt(q);
        if (!Double.isFinite(omega)) {
            throw new DistortionEstimatorException("Estimated omega is not finite");
        }
        return new double[]{omega};
    }

    /**
     * Evaluates the cost, up to a constant, of a value of {@code q}.
     *
     * @param q              square of {@code omega}.
     * @param radii          radii of the undistorted points.
     * @param observed       radii of the observed distorted points, along the direction of the undistorted ones.
     * @param squaredWeights squared weights of the points.
     * @param count          number of points.
     * @return cost.
     */
    static double cost(final double q, final double[] radii, final double[] observed,
                       final double[] squaredWeights, final int count) {
        var sum = 0.0;
        for (var i = 0; i < count; i++) {
            final var rho = distortedRadius(radii[i], q);
            sum += squaredWeights[i] * rho * (rho - 2.0 * observed[i]);
        }
        return sum;
    }

    /**
     * Evaluates half the derivative of the cost with respect to {@code q}.
     *
     * @param q              square of {@code omega}.
     * @param radii          radii of the undistorted points.
     * @param observed       radii of the observed distorted points, along the direction of the undistorted ones.
     * @param squaredWeights squared weights of the points.
     * @param count          number of points.
     * @return half the derivative of the cost.
     */
    static double costDerivative(final double q, final double[] radii, final double[] observed,
                                 final double[] squaredWeights, final int count) {
        var sum = 0.0;
        for (var i = 0; i < count; i++) {
            final var rho = distortedRadius(radii[i], q);
            sum += squaredWeights[i] * (rho - observed[i]) * distortedRadiusDerivative(radii[i], q);
        }
        return sum;
    }

    /**
     * Computes the distorted radius of a point.
     *
     * @param r radius of the undistorted point.
     * @param q square of {@code omega}.
     * @return distorted radius.
     */
    static double distortedRadius(final double r, final double q) {
        if (useSeries(r, q)) {
            final var r2 = r * r;
            final var c1 = 1.0 / 12.0 - r2 / 3.0;
            final var c2 = 1.0 / 120.0 - r2 / 12.0 + r2 * r2 / 5.0;
            final var c3 = 17.0 / 20160.0 - r2 * (11.0 / 720.0 - r2 * (1.0 / 12.0 - r2 / 7.0));
            final var c4 = 31.0 / 362880.0 - r2 * (11.0 / 4536.0 - r2 * (1.0 / 45.0 - r2 * (1.0 / 12.0 - r2 / 9.0)));
            return r * (1.0 + q * (c1 + q * (c2 + q * (c3 + q * c4))));
        }
        final var omega = Math.sqrt(q);
        return Math.atan(2.0 * r * Math.tan(omega / 2.0)) / omega;
    }

    /**
     * Computes the derivative of the distorted radius of a point with respect to {@code q}.
     *
     * @param r radius of the undistorted point.
     * @param q square of {@code omega}.
     * @return derivative of the distorted radius.
     */
    static double distortedRadiusDerivative(final double r, final double q) {
        if (useSeries(r, q)) {
            final var r2 = r * r;
            final var c1 = 1.0 / 12.0 - r2 / 3.0;
            final var c2 = 1.0 / 120.0 - r2 / 12.0 + r2 * r2 / 5.0;
            final var c3 = 17.0 / 20160.0 - r2 * (11.0 / 720.0 - r2 * (1.0 / 12.0 - r2 / 7.0));
            final var c4 = 31.0 / 362880.0 - r2 * (11.0 / 4536.0 - r2 * (1.0 / 45.0 - r2 * (1.0 / 12.0 - r2 / 9.0)));
            final var c5 = 691.0 / 79833600.0
                    - r2 * (641.0 / 1814400.0 - r2 * (289.0 / 60480.0
                    - r2 * (7.0 / 240.0 - r2 * (1.0 / 12.0 - r2 / 11.0))));
            return r * (c1 + q * (2.0 * c2 + q * (3.0 * c3 + q * (4.0 * c4 + q * 5.0 * c5))));
        }
        final var omega = Math.sqrt(q);
        final var t = Math.tan(omega / 2.0);
        final var rho = Math.atan(2.0 * r * t) / omega;
        // d rho / d q = (r (1 + t^2) / (1 + 4 r^2 t^2) - rho) / (2 q)
        return (r * (1.0 + t * t) / (1.0 + 4.0 * r * r * t * t) - rho) / (2.0 * q);
    }

    /**
     * Indicates whether the series of the distorted radius is used for a point.
     * The series is accurate when {@code r^2 q} is small, while the closed form loses precision in the derivative
     * when {@code q} is small.
     *
     * @param r radius of the undistorted point.
     * @param q square of {@code omega}.
     * @return true if the series is used, false if the closed form is used.
     */
    private static boolean useSeries(final double r, final double q) {
        return q * Math.max(1.0, r * r) < SERIES_THRESHOLD;
    }

    /**
     * Finds the value of {@code q} that minimises the cost.
     *
     * @param radii          radii of the undistorted points.
     * @param observed       radii of the observed distorted points.
     * @param squaredWeights squared weights of the points.
     * @param count          number of points.
     * @return value of {@code q} in {@code [0, MAX_OMEGA^2]}.
     */
    private static double findMinimum(final double[] radii, final double[] observed, final double[] squaredWeights,
                                      final int count) {
        var best = 0;
        var bestCost = Double.POSITIVE_INFINITY;
        for (var k = 0; k <= GRID_INTERVALS; k++) {
            final var c = cost(gridQ(k), radii, observed, squaredWeights, count);
            if (c < bestCost) {
                bestCost = c;
                best = k;
            }
        }

        if (best == 0 && costDerivative(0.0, radii, observed, squaredWeights, count) >= 0.0) {
            return 0.0;
        }
        if (best == GRID_INTERVALS
                && costDerivative(gridQ(GRID_INTERVALS), radii, observed, squaredWeights, count) <= 0.0) {
            return gridQ(GRID_INTERVALS);
        }

        final var min = gridQ(Math.max(best - 1, 0));
        final var max = gridQ(Math.min(best + 1, GRID_INTERVALS));
        try {
            final var estimator = new BrentSingleRootEstimator(
                    q -> costDerivative(q, radii, observed, squaredWeights, count), min, max, ROOT_TOLERANCE);
            estimator.estimate();
            return estimator.getRoot();
        } catch (final NumericalException | RuntimeException e) {
            // the derivative does not change sign in the bracket: keep the smallest value of the grid
            return gridQ(best);
        }
    }

    /**
     * Gets the value of {@code q} of a node of the grid.
     *
     * @param k index of the node.
     * @return square of the value of {@code omega} at the node.
     */
    private static double gridQ(final int k) {
        final var omega = MAX_OMEGA * k / GRID_INTERVALS;
        return omega * omega;
    }
}
