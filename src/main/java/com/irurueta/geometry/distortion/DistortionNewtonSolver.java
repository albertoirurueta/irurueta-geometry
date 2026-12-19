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

/**
 * Inverts a map of the plane {@code (x, y) -> (xd, yd)} using Newton steps, returning only the point that is
 * connected to the origin through points where the map is locally invertible.
 * <p>
 * Beyond the fold of a distortion model (where the Jacobian determinant of the map stops being positive) the map is
 * not injective, and a plain Newton iteration may converge to a point of another branch, which is a wrong
 * solution. This class returns the point of the branch of the origin, or throws an exception.
 * <p>
 * This class is written here because irurueta-numerical only provides single-variable root finders and has no
 * multidimensional root finder nor continuation method (they would belong there).
 * <p>
 * The algorithm has three stages:
 * <ol>
 *     <li><b>Fast path</b>: Newton iterations with the full step, starting at the target point and solving
 *     {@code J * delta = -(f(p) - target)} where {@code J} is the Jacobian of the map. It is abandoned (without an
 *     exception) when the residual or the determinant is not valid, or when a full step does not decrease the
 *     residual, since needing a damped step is the sign of a start in a wrong place.</li>
 *     <li><b>Validation</b>: the result of the fast path is accepted only if the determinant of the Jacobian is
 *     positive along the straight segment from the origin to it (see
 *     {@link #isConnected(PlaneMap, double, double, double, double)}).</li>
 *     <li><b>Continuation</b>, when the fast path fails: the solution of {@code f(p) = f(0) + s (target - f(0))} is
 *     followed from {@code s = 0}, where the solution is the origin, up to {@code s = 1}, with an adaptive step
 *     in {@code s}. Each step is solved with undamped Newton iterations starting at the last accepted point, and
 *     it is rejected (and retried with half the step) if the determinant is not valid, if the Newton steps do not
 *     shrink at least by half on each iteration, or if the new and the last points are not connected.</li>
 * </ol>
 * "Valid" means that the image and the determinant of the Jacobian are finite and the determinant is positive.
 * <p>
 * Limits: the connection check is sampled, so a determinant that dips below zero between samples narrower than the
 * refinement can resolve might be missed. Besides, the path from the origin is a straight segment, so with strong
 * tangential terms it may cross the fold even though the solution is valid: such a valid point is then rejected
 * with an exception, but never replaced by a wrong one.
 * <p>
 * Tolerances below the rounding error of the target are raised to that error, since a smaller residual may not be
 * reachable.
 * <p>
 * Instances cannot be created. This class is not thread-safe nor needs to be: it only holds local state.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/lens-distortion.html">Lens Distortion</a>.
 */
final class DistortionNewtonSolver {

    /**
     * Smallest usable tolerance, in units in the last place of the target coordinates (or of one, if larger).
     */
    private static final double MIN_TOLERANCE_ULPS = 8.0;

    /**
     * Number of values returned by {@link PlaneMap#evaluate(double, double, double[])}.
     */
    private static final int EVALUATION_LENGTH = 6;

    /**
     * Maximum distance between consecutive samples of the determinant along a segment, near the origin. The determinant of the
     * models varies smoothly at the scale of normalised coordinates, so a quarter of a unit resolves their folds.
     */
    private static final double SAMPLE_LENGTH = 0.25;

    /**
     * Maximum distance between consecutive samples, as a fraction of the distance to the origin, when it is larger than
     * {@link #SAMPLE_LENGTH}. Far from the origin the models vary at the scale of the radius, so the number of samples
     * only grows with its logarithm.
     */
    private static final double RELATIVE_SAMPLE_LENGTH = 0.1;

    /**
     * Maximum number of times an interval is split in two when the determinant does not behave linearly (2^24
     * subdivisions are well below the resolution of any double precision sample of the models).
     */
    private static final int MAX_REFINEMENT_DEPTH = 24;

    /**
     * Fraction of the smallest determinant by which the determinant at the midpoint of an interval may differ from
     * the linear interpolation of its ends: a dip of the determinant between the samples shows up as a larger
     * difference, and then the interval is refined.
     */
    private static final double DIP_TOLERANCE = 0.5;

    /**
     * Minimum number of intervals of the segment checked after the fast path (needs at least two so that the
     * midpoint test can detect a dip).
     */
    private static final int FAST_PATH_INTERVALS = 2;

    /**
     * Minimum number of intervals of the segment checked in each step of the continuation (its steps are short).
     */
    private static final int CONTINUATION_INTERVALS = 1;

    /**
     * Initial increment of the continuation parameter.
     */
    private static final double INITIAL_CONTINUATION_STEP = 0.25;

    /**
     * Increment of the continuation parameter below which the point is declared beyond the fold.
     */
    private static final double MIN_CONTINUATION_STEP = 1e-12;

    /**
     * Newton step, in units in the last place of the largest coordinate, below which the continuation considers that
     * it has converged even if the residual cannot reach the tolerance because of rounding (next to a pole).
     */
    private static final double CONVERGENCE_ULPS = 4.0;

    /**
     * Message of the exception thrown when the point is beyond the fold of the model.
     */
    private static final String BEYOND_FOLD = "Point is beyond the fold of the distortion model";

    /**
     * Constructor.
     */
    private DistortionNewtonSolver() {
    }

    /**
     * Finds the point {@code (x, y)} such that {@code map(x, y) = (xd, yd)}, on the branch of the origin.
     * <p>
     * The 2x2 linear system of each step is solved with Cramer's rule rather than with {@code Utils.solve} of
     * irurueta-algebra, because the latter allocates matrices and decompositions for every call, which is
     * unaffordable when un-distorting every pixel of an image.
     *
     * @param map       map to be inverted.
     * @param xd        x coordinate of the target.
     * @param yd        y coordinate of the target.
     * @param maxIters  maximum number of Newton iterations, both of the fast path and of each step of the
     *                  continuation.
     * @param tolerance residual norm at which iterations stop.
     * @param result    array of at least 2 elements where the solution is stored.
     * @throws DistortionException if the input is not finite, the point is beyond the fold of the model (the
     *                             Jacobian determinant is not positive and finite between the origin and the
     *                             solution, where the inverse is not unique) or there is no convergence.
     */
    static void solve(final PlaneMap map, final double xd, final double yd, final int maxIters,
                      final double tolerance, final double[] result) throws DistortionException {
        if (!Double.isFinite(xd) || !Double.isFinite(yd)) {
            throw new DistortionException("Non finite input");
        }

        final var minTolerance = MIN_TOLERANCE_ULPS * Math.ulp(Math.max(1.0, Math.max(Math.abs(xd), Math.abs(yd))));
        final var usedTolerance = Math.max(tolerance, minTolerance);

        final var current = new double[EVALUATION_LENGTH];
        final var trial = new double[EVALUATION_LENGTH];
        final var probe = new double[EVALUATION_LENGTH];

        if (fastPath(map, xd, yd, maxIters, usedTolerance, result, current, trial)
                && isConnected(map, 0.0, 0.0, result[0], result[1], FAST_PATH_INTERVALS, probe)) {
            return;
        }
        continuation(map, xd, yd, maxIters, usedTolerance, result, current, trial, probe);
    }

    /**
     * Checks whether the determinant of the Jacobian of a map is valid (finite and positive) along the segment
     * from point {@code a} to point {@code b}.
     * <p>
     * The segment is split in at least 2 intervals, each not longer than the largest of 0.25 and a tenth of the
     * distance from its start to the origin, so that far points are also checked with few evaluations. The
     * determinant is evaluated at the midpoint of each one, which is accepted when it is close to the average of the determinants at its ends.
     * Otherwise, the interval is split in two and the test is repeated, up to a maximum depth.
     *
     * @param map map being checked.
     * @param ax  x coordinate of the first point.
     * @param ay  y coordinate of the first point.
     * @param bx  x coordinate of the second point.
     * @param by  y coordinate of the second point.
     * @return true if the determinant stays valid along the segment, false otherwise (also if the segment is not
     * finite).
     */
    static boolean isConnected(final PlaneMap map, final double ax, final double ay, final double bx,
                               final double by) {
        return isConnected(map, ax, ay, bx, by, FAST_PATH_INTERVALS, new double[EVALUATION_LENGTH]);
    }

    /**
     * Newton iterations with full steps starting at the target point.
     *
     * @param map       map to be inverted.
     * @param xd        x coordinate of the target.
     * @param yd        y coordinate of the target.
     * @param maxIters  maximum number of iterations.
     * @param tolerance residual norm at which iterations stop.
     * @param result    array where the solution is stored.
     * @param current   buffer for the evaluation at the current point.
     * @param trial     buffer for the evaluation at the next point.
     * @return true if it converged, false if it was abandoned because the residual or the determinant were not
     * valid or a full step did not decrease the residual.
     * @throws DistortionException if the maximum number of iterations is reached.
     */
    private static boolean fastPath(final PlaneMap map, final double xd, final double yd, final int maxIters,
                                    final double tolerance, final double[] result, final double[] current,
                                    final double[] trial) throws DistortionException {
        var x = xd;
        var y = yd;
        map.evaluate(x, y, current);
        var rx = current[0] - xd;
        var ry = current[1] - yd;
        var residual = Math.sqrt(rx * rx + ry * ry);

        for (var iter = 0; iter <= maxIters; iter++) {
            if (!Double.isFinite(residual)) {
                return false;
            }
            if (residual <= tolerance) {
                result[0] = x;
                result[1] = y;
                return true;
            }
            if (iter == maxIters) {
                break;
            }

            final var det = determinant(current);
            if (!Double.isFinite(det) || det <= 0.0) {
                return false;
            }
            x -= (current[5] * rx - current[3] * ry) / det;
            y -= (current[2] * ry - current[4] * rx) / det;

            map.evaluate(x, y, trial);
            rx = trial[0] - xd;
            ry = trial[1] - yd;
            final var trialResidual = Math.sqrt(rx * rx + ry * ry);
            if (Double.isNaN(trialResidual) || trialResidual >= residual) {
                return false;
            }
            residual = trialResidual;
            System.arraycopy(trial, 0, current, 0, EVALUATION_LENGTH);
        }

        throw new DistortionException("Newton iterations did not converge");
    }

    /**
     * Follows the solution of {@code f(p) = f(0) + s (target - f(0))} from the origin ({@code s = 0}) up to the
     * target ({@code s = 1}).
     *
     * @param map       map to be inverted.
     * @param xd        x coordinate of the target.
     * @param yd        y coordinate of the target.
     * @param maxIters  maximum number of Newton iterations on each step.
     * @param tolerance residual norm at which iterations stop.
     * @param result    array where the solution is stored.
     * @param current   buffer for the evaluation at the last accepted point.
     * @param trial     buffer for the evaluation of the Newton iterations.
     * @param probe     buffer for the connection checks.
     * @throws DistortionException if the point is beyond the fold of the model.
     */
    private static void continuation(final PlaneMap map, final double xd, final double yd, final int maxIters,
                                     final double tolerance, final double[] result, final double[] current,
                                     final double[] trial, final double[] probe) throws DistortionException {
        map.evaluate(0.0, 0.0, current);
        if (!isValid(current)) {
            throw new DistortionException(BEYOND_FOLD);
        }
        final var originX = current[0];
        final var originY = current[1];

        var x = 0.0;
        var y = 0.0;
        var s = 0.0;
        var ds = INITIAL_CONTINUATION_STEP;
        while (s < 1.0) {
            if (ds < MIN_CONTINUATION_STEP) {
                throw new DistortionException(BEYOND_FOLD);
            }
            final var nextS = Math.min(1.0, s + ds);
            final var targetX = nextS == 1.0 ? xd : originX + nextS * (xd - originX);
            final var targetY = nextS == 1.0 ? yd : originY + nextS * (yd - originY);

            System.arraycopy(current, 0, trial, 0, EVALUATION_LENGTH);
            final var point = new double[]{x, y};
            if (newtonStep(map, targetX, targetY, maxIters, tolerance, point, trial)
                    && isConnected(map, x, y, point[0], point[1], CONTINUATION_INTERVALS, probe)) {
                x = point[0];
                y = point[1];
                s = nextS;
                System.arraycopy(trial, 0, current, 0, EVALUATION_LENGTH);
                ds *= 2.0;
            } else {
                ds = (nextS - s) / 2.0;
            }
        }
        result[0] = x;
        result[1] = y;
    }

    /**
     * Undamped Newton iterations of one step of the continuation.
     *
     * @param map       map to be inverted.
     * @param tx        x coordinate of the target of this step.
     * @param ty        y coordinate of the target of this step.
     * @param maxIters  maximum number of iterations.
     * @param tolerance residual norm at which iterations stop.
     * @param point     on input the starting point, on output the solution (only valid if it returns true).
     * @param values    on input the evaluation at the starting point, on output at the solution.
     * @return true if it converged, false if the step must be rejected.
     */
    private static boolean newtonStep(final PlaneMap map, final double tx, final double ty, final int maxIters,
                                      final double tolerance, final double[] point, final double[] values) {
        var x = point[0];
        var y = point[1];
        var limit = 0.0;
        for (var iter = 0; iter <= maxIters; iter++) {
            final var rx = values[0] - tx;
            final var ry = values[1] - ty;
            if (Math.sqrt(rx * rx + ry * ry) <= tolerance) {
                point[0] = x;
                point[1] = y;
                return true;
            }

            final var det = determinant(values);
            final var dx = -(values[5] * rx - values[3] * ry) / det;
            final var dy = -(values[2] * ry - values[4] * rx) / det;
            final var length = Math.sqrt(dx * dx + dy * dy);
            if (iter > 0 && length <= CONVERGENCE_ULPS * Math.ulp(Math.max(Math.abs(x), Math.abs(y)))) {
                point[0] = x;
                point[1] = y;
                return true;
            }
            if (iter == 0) {
                limit = length;
            } else {
                limit /= 2.0;
                if (length > limit) {
                    return false;
                }
            }

            x += dx;
            y += dy;
            map.evaluate(x, y, values);
            if (!isValid(values)) {
                return false;
            }
        }
        return false;
    }

    /**
     * Implementation of {@link #isConnected(PlaneMap, double, double, double, double)}.
     *
     * @param map          map being checked.
     * @param ax           x coordinate of the first point.
     * @param ay           y coordinate of the first point.
     * @param bx           x coordinate of the second point.
     * @param by           y coordinate of the second point.
     * @param minIntervals minimum number of intervals of the segment.
     * @param buffer       buffer for evaluations.
     * @return true if the determinant stays valid along the segment.
     */
    private static boolean isConnected(final PlaneMap map, final double ax, final double ay, final double bx,
                                       final double by, final int minIntervals, final double[] buffer) {
        final var length = Math.hypot(bx - ax, by - ay);
        if (!Double.isFinite(length)) {
            return false;
        }
        final var maxStep = length / minIntervals;
        // a shorter step would be lost by rounding when it is added to the distance, and the loop would not advance
        final var minStep = Math.max(SAMPLE_LENGTH, Math.ulp(length));

        map.evaluate(ax, ay, buffer);
        if (!isValid(buffer)) {
            return false;
        }
        var previousX = ax;
        var previousY = ay;
        var previousDet = determinant(buffer);
        var distance = 0.0;
        while (distance < length) {
            final var sampleLength = Math.max(minStep, RELATIVE_SAMPLE_LENGTH * Math.hypot(previousX, previousY));
            distance = Math.min(length, distance + Math.min(maxStep, sampleLength));
            final var t = distance / length;
            final var nextX = ax + t * (bx - ax);
            final var nextY = ay + t * (by - ay);
            map.evaluate(nextX, nextY, buffer);
            if (!isValid(buffer)) {
                return false;
            }
            final var nextDet = determinant(buffer);
            if (!isIntervalValid(map, previousX, previousY, previousDet, nextX, nextY, nextDet, 0, buffer)) {
                return false;
            }
            previousX = nextX;
            previousY = nextY;
            previousDet = nextDet;
        }
        return true;
    }

    /**
     * Checks the determinant at the midpoint of an interval, refining it when it is not close to the linear
     * interpolation of the determinants at the ends.
     *
     * @param map    map being checked.
     * @param ax     x coordinate of the first end.
     * @param ay     y coordinate of the first end.
     * @param detA   determinant at the first end.
     * @param bx     x coordinate of the second end.
     * @param by     y coordinate of the second end.
     * @param detB   determinant at the second end.
     * @param depth  current depth of refinement.
     * @param buffer buffer for evaluations.
     * @return true if the determinant is valid along the interval.
     */
    private static boolean isIntervalValid(final PlaneMap map, final double ax, final double ay, final double detA,
                                           final double bx, final double by, final double detB, final int depth,
                                           final double[] buffer) {
        final var mx = 0.5 * (ax + bx);
        final var my = 0.5 * (ay + by);
        map.evaluate(mx, my, buffer);
        if (!isValid(buffer)) {
            return false;
        }
        final var detM = determinant(buffer);
        if (Math.abs(detM - 0.5 * (detA + detB)) <= DIP_TOLERANCE * Math.min(detM, Math.min(detA, detB))) {
            return true;
        }
        if (depth >= MAX_REFINEMENT_DEPTH) {
            return false;
        }
        return isIntervalValid(map, ax, ay, detA, mx, my, detM, depth + 1, buffer)
                && isIntervalValid(map, mx, my, detM, bx, by, detB, depth + 1, buffer);
    }

    /**
     * Gets the determinant of the Jacobian of an evaluation.
     *
     * @param values evaluation of the map.
     * @return determinant of the Jacobian.
     */
    private static double determinant(final double[] values) {
        return values[2] * values[5] - values[3] * values[4];
    }

    /**
     * Checks whether an evaluation has a finite image and a finite and positive Jacobian determinant.
     *
     * @param values evaluation of the map.
     * @return true if valid.
     */
    private static boolean isValid(final double[] values) {
        final var det = determinant(values);
        return Double.isFinite(values[0]) && Double.isFinite(values[1]) && Double.isFinite(det) && det > 0.0;
    }

    /**
     * Map of the plane that also provides its Jacobian.
     */
    @FunctionalInterface
    interface PlaneMap {
        /**
         * Evaluates the map and its Jacobian at a point.
         *
         * @param x      x coordinate of the point.
         * @param y      y coordinate of the point.
         * @param result array of at least 6 elements where {@code {xd, yd, dxd/dx, dxd/dy, dyd/dx, dyd/dy}}
         *               is stored.
         */
        void evaluate(double x, double y, double[] result);
    }
}
