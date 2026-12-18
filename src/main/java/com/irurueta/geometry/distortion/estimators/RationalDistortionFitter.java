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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;

import java.util.ArrayList;
import java.util.Arrays;

/**
 * Fitter of {@link com.irurueta.geometry.distortion.RationalDistortion}. Parameters are ordered as
 * {@code k1, k2, p1, p2, k3, k4, k5, k6}. The model is not linear in its parameters, so it is fitted by
 * Levenberg-Marquardt from two starting points, and the result with the smallest weighted cost is kept:
 * <ul>
 *     <li>The fit of {@link BrownConradyDistortionFitter} with {@code k4 = k5 = k6 = 0}. It always has a positive
 *     denominator.</li>
 *     <li>A linear solution in two steps, which is exact for exact points: {@code p1} and {@code p2} are found from
 *     the perpendicular equation {@code x y_d - y x_d = r^2 (p1 x - p2 y)}; then, with the tangential part
 *     {@code T} subtracted, {@code (x_d - T_x) - x = x (k1 r^2 + k2 r^4 + k3 r^6) - (x_d - T_x) (k4 r^2 + k5 r^4 +
 *     k6 r^6)}, and the same for {@code y}. It is discarded when it fails or when a denominator is not positive.
 *     With noisy points it is rarely valid, which is why it is not the only starting point.</li>
 * </ul>
 * At least 6 points are required, because radial coefficients only appear in the component of the equations along
 * the radius (once {@code p1} and {@code p2} are known from the perpendicular equations).
 * <p>
 * The parameters of this model are not unique, because different parameters can give the same mapping, so results
 * should be compared by the points they distort and not by their parameters.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-rational.html">Distortion estimators: rational model</a>.
 */
class RationalDistortionFitter extends DistortionFitter {

    /**
     * Minimum number of points.
     */
    static final int MIN_POINTS = 6;

    /**
     * Number of coordinates of each point, which is the number of samples that each point gives.
     */
    private static final int NUM_COORDINATES = 2;

    /**
     * Root mean square weighted residual below which a starting point is considered exact, and is not refined.
     */
    private static final double NEGLIGIBLE_RESIDUAL = 1e-12;

    /**
     * Fitter used to obtain the first starting point.
     */
    private final BrownConradyDistortionFitter brownConradyFitter = new BrownConradyDistortionFitter();

    /**
     * Constructor.
     */
    RationalDistortionFitter() {
    }

    @Override
    DistortionKind getKind() {
        return DistortionKind.RATIONAL_DISTORTION;
    }

    @Override
    int getMinNumberOfPoints() {
        return MIN_POINTS;
    }

    @Override
    double[] fit(final double[] ux, final double[] uy, final double[] dx, final double[] dy, final double[] weights,
                 final int n) throws DistortionEstimatorException {
        if (n < MIN_POINTS) {
            throw new DistortionEstimatorException("At least " + MIN_POINTS + " points are required");
        }

        // points with zero weight do not contribute
        final var m = countActive(weights, n);
        if (m < MIN_POINTS) {
            throw new DistortionEstimatorException("Minimum " + MIN_POINTS + " points with non-zero weight are "
                    + "required");
        }
        final var data = new Data(m);
        var j = 0;
        for (var i = 0; i < n; i++) {
            final var weight = weights != null ? weights[i] : 1.0;
            if (weight != 0.0) {
                data.ux[j] = ux[i];
                data.uy[j] = uy[i];
                data.dx[j] = dx[i];
                data.dy[j] = dy[i];
                data.weights[j] = weight;
                j++;
            }
        }

        final var starts = new ArrayList<double[]>(2);
        final var brown = brownConradyFitter.fit(data.ux, data.uy, data.dx, data.dy, data.weights, m);
        starts.add(new double[]{brown[0], brown[1], brown[2], brown[3], brown[4], 0.0, 0.0, 0.0});
        final var linear = linearStart(data);
        if (linear != null) {
            starts.add(linear);
        }

        double[] best = null;
        var bestCost = Double.POSITIVE_INFINITY;
        for (final var start : starts) {
            final var candidate = refine(start, data);
            final var cost = cost(candidate, data);
            if (cost < bestCost) {
                bestCost = cost;
                best = candidate;
            }
        }

        if (best == null) {
            throw new DistortionEstimatorException("No valid solution was found");
        }
        return best;
    }

    /**
     * Counts the points with non-zero weight.
     *
     * @param weights weights, or null when all of them are 1.
     * @param n       number of points.
     * @return number of points with non-zero weight.
     */
    private static int countActive(final double[] weights, final int n) {
        if (weights == null) {
            return n;
        }
        var count = 0;
        for (var i = 0; i < n; i++) {
            if (weights[i] != 0.0) {
                count++;
            }
        }
        return count;
    }

    /**
     * Computes the linear solution in two steps.
     *
     * @param data points with non-zero weight.
     * @return parameters, or null when the solution cannot be computed or the denominator is not positive at some
     * point.
     */
    private static double[] linearStart(final Data data) {
        final var m = data.size();
        try {
            // step 1: tangential coefficients from the equation perpendicular to the radius
            final var a1 = new Matrix(m, 2);
            final var b1 = new double[m];
            for (var i = 0; i < m; i++) {
                final var x = data.ux[i];
                final var y = data.uy[i];
                final var weight = data.weights[i];
                final var r2 = x * x + y * y;
                a1.setElementAt(i, 0, weight * r2 * x);
                a1.setElementAt(i, 1, -weight * r2 * y);
                b1[i] = weight * (x * data.dy[i] - y * data.dx[i]);
            }
            final var tangential = DistortionLinearSolver.solve(a1, b1);
            final var p1 = tangential[0];
            final var p2 = tangential[1];

            // step 2: radial coefficients, once the tangential part has been subtracted
            final var a2 = new Matrix(NUM_COORDINATES * m, 6);
            final var b2 = new double[NUM_COORDINATES * m];
            for (var i = 0; i < m; i++) {
                final var x = data.ux[i];
                final var y = data.uy[i];
                final var weight = data.weights[i];
                final var r2 = x * x + y * y;
                final var r4 = r2 * r2;
                final var r6 = r4 * r2;
                final var tx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
                final var ty = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
                final var rx = data.dx[i] - tx;
                final var ry = data.dy[i] - ty;

                fillRadialRow(a2, NUM_COORDINATES * i, weight, x, rx, r2, r4, r6);
                b2[NUM_COORDINATES * i] = weight * (rx - x);
                fillRadialRow(a2, NUM_COORDINATES * i + 1, weight, y, ry, r2, r4, r6);
                b2[NUM_COORDINATES * i + 1] = weight * (ry - y);
            }
            final var radial = DistortionLinearSolver.solve(a2, b2);

            final var result = new double[]{radial[0], radial[1], p1, p2, radial[2], radial[3], radial[4],
                    radial[5]};
            for (var i = 0; i < m; i++) {
                final var r2 = data.ux[i] * data.ux[i] + data.uy[i] * data.uy[i];
                final var denominator = denominator(result, r2);
                if (Double.isNaN(denominator) || denominator <= 0.0) {
                    return null;
                }
            }
            return result;
        } catch (final AlgebraException | DistortionEstimatorException e) {
            return null;
        }
    }

    /**
     * Fills a row of the second step of the linear solution.
     *
     * @param a      matrix where the row is stored.
     * @param row    index of the row.
     * @param weight weight of the point.
     * @param value  coordinate of the undistorted point.
     * @param target coordinate of the distorted point without its tangential part.
     * @param r2     squared radius.
     * @param r4     radius to the power of 4.
     * @param r6     radius to the power of 6.
     */
    private static void fillRadialRow(final Matrix a, final int row, final double weight, final double value,
                                      final double target, final double r2, final double r4, final double r6) {
        a.setElementAt(row, 0, weight * value * r2);
        a.setElementAt(row, 1, weight * value * r4);
        a.setElementAt(row, 2, weight * value * r6);
        a.setElementAt(row, 3, -weight * target * r2);
        a.setElementAt(row, 4, -weight * target * r4);
        a.setElementAt(row, 5, -weight * target * r6);
    }

    /**
     * Refines a starting point with Levenberg-Marquardt.
     * <p>
     * The multidimension fitter is used with two samples per point (the third dimension of a sample selects the
     * coordinate) because the degrees of freedom of the multivariate one do not count the outputs of each sample,
     * and with 8 or fewer points and 8 parameters its chi square is infinite or negative. Standard deviations are
     * {@code s / weight}, where {@code s} is the root mean square weighted residual of the start, because the
     * convergence tolerance of the solver is also absolute, and so residuals must be scaled to have a chi square
     * close to 1.
     *
     * @param start starting parameters.
     * @param data  points with non-zero weight.
     * @return refined parameters, or the start when the refinement is not needed, fails or does not improve it.
     */
    private static double[] refine(final double[] start, final Data data) {
        final var m = data.size();
        final var startCost = cost(start, data);
        final var s = Math.sqrt(startCost / (NUM_COORDINATES * m));
        if (Double.isNaN(s) || s <= NEGLIGIBLE_RESIDUAL) {
            return start;
        }

        try {
            final var x = new Matrix(NUM_COORDINATES * m, 3);
            final var y = new double[NUM_COORDINATES * m];
            final var sig = new double[NUM_COORDINATES * m];
            for (var i = 0; i < m; i++) {
                for (var c = 0; c < NUM_COORDINATES; c++) {
                    final var row = NUM_COORDINATES * i + c;
                    x.setElementAt(row, 0, data.ux[i]);
                    x.setElementAt(row, 1, data.uy[i]);
                    x.setElementAt(row, 2, c);
                    y[row] = c == 0 ? data.dx[i] : data.dy[i];
                    sig[row] = s / data.weights[i];
                }
            }

            final var fitter = new LevenbergMarquardtMultiDimensionFitter(new RationalEvaluator(start), x, y, sig);
            fitter.fit();
            final var refined = fitter.getA();
            if (cost(refined, data) < startCost) {
                return refined;
            }
        } catch (final AlgebraException | NumericalException | RuntimeException e) {
            // refinement failed, keep the start
            return start;
        }
        return start;
    }

    /**
     * Computes the sum of squared weighted distances between distorted and estimated points.
     *
     * @param parameters parameters of the model.
     * @param data       points with non-zero weight.
     * @return cost, or infinity when the denominator is not positive at some point or the cost is not finite.
     */
    private static double cost(final double[] parameters, final Data data) {
        var sum = 0.0;
        for (var i = 0; i < data.size(); i++) {
            final var weight = data.weights[i];
            final var ex = evaluate(parameters, data.ux[i], data.uy[i], 0, null);
            final var ey = evaluate(parameters, data.ux[i], data.uy[i], 1, null);
            final var rx = weight * (ex - data.dx[i]);
            final var ry = weight * (ey - data.dy[i]);
            sum += rx * rx + ry * ry;
        }
        return Double.isFinite(sum) ? sum : Double.POSITIVE_INFINITY;
    }

    /**
     * Computes the denominator of the model.
     *
     * @param parameters parameters of the model.
     * @param r2         squared radius.
     * @return denominator.
     */
    private static double denominator(final double[] parameters, final double r2) {
        final var r4 = r2 * r2;
        return 1.0 + parameters[5] * r2 + parameters[6] * r4 + parameters[7] * r4 * r2;
    }

    /**
     * Evaluates a coordinate of the distorted point, and its derivatives with respect to the parameters.
     *
     * @param parameters  parameters of the model.
     * @param x           x coordinate of the undistorted point.
     * @param y           y coordinate of the undistorted point.
     * @param coordinate  0 for the x coordinate of the distorted point, 1 for the y coordinate.
     * @param derivatives array where derivatives are stored, or null when they are not needed.
     * @return the coordinate, or NaN when the denominator is not positive.
     */
    private static double evaluate(final double[] parameters, final double x, final double y, final int coordinate,
                                   final double[] derivatives) {
        final var r2 = x * x + y * y;
        final var r4 = r2 * r2;
        final var r6 = r4 * r2;
        final var numerator = 1.0 + parameters[0] * r2 + parameters[1] * r4 + parameters[4] * r6;
        final var denominator = denominator(parameters, r2);
        if (Double.isNaN(denominator) || denominator <= 0.0) {
            if (derivatives != null) {
                Arrays.fill(derivatives, Double.NaN);
            }
            return Double.NaN;
        }

        final var f = numerator / denominator;
        final var p1 = parameters[2];
        final var p2 = parameters[3];
        // value is the coordinate of the undistorted point that is along the one that is evaluated
        final var value = coordinate == 0 ? x : y;
        final var xy = x * y;
        final var dp1 = coordinate == 0 ? 2.0 * xy : r2 + 2.0 * y * y;
        final var dp2 = coordinate == 0 ? r2 + 2.0 * x * x : 2.0 * xy;
        final var result = value * f + p1 * dp1 + p2 * dp2;

        if (derivatives != null) {
            final var g = -value * numerator / (denominator * denominator);
            derivatives[0] = value * r2 / denominator;
            derivatives[1] = value * r4 / denominator;
            derivatives[2] = dp1;
            derivatives[3] = dp2;
            derivatives[4] = value * r6 / denominator;
            derivatives[5] = g * r2;
            derivatives[6] = g * r4;
            derivatives[7] = g * r6;
        }
        return result;
    }

    /**
     * Points with non-zero weight.
     */
    private static final class Data {

        /**
         * x coordinates of undistorted points.
         */
        private final double[] ux;

        /**
         * y coordinates of undistorted points.
         */
        private final double[] uy;

        /**
         * x coordinates of distorted points.
         */
        private final double[] dx;

        /**
         * y coordinates of distorted points.
         */
        private final double[] dy;

        /**
         * Weights of the points.
         */
        private final double[] weights;

        /**
         * Constructor.
         *
         * @param size number of points.
         */
        private Data(final int size) {
            ux = new double[size];
            uy = new double[size];
            dx = new double[size];
            dy = new double[size];
            weights = new double[size];
        }

        /**
         * Gets the number of points.
         *
         * @return number of points.
         */
        private int size() {
            return ux.length;
        }
    }

    /**
     * Evaluator of the model for Levenberg-Marquardt. Each sample is a coordinate of a distorted point, and its
     * input is the undistorted point followed by the index of the coordinate.
     */
    private static final class RationalEvaluator implements LevenbergMarquardtMultiDimensionFunctionEvaluator {

        /**
         * Initial parameters.
         */
        private final double[] initialParameters;

        /**
         * Constructor.
         *
         * @param initialParameters initial parameters.
         */
        private RationalEvaluator(final double[] initialParameters) {
            this.initialParameters = initialParameters.clone();
        }

        @Override
        public int getNumberOfDimensions() {
            return 3;
        }

        @Override
        public double[] createInitialParametersArray() {
            return initialParameters.clone();
        }

        @Override
        public double evaluate(final int i, final double[] point, final double[] params,
                               final double[] derivatives) throws EvaluationException {
            return RationalDistortionFitter.evaluate(params, point[0], point[1], (int) point[2], derivatives);
        }
    }
}
