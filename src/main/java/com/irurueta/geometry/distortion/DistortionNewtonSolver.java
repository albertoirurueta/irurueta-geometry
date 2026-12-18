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
 * Inverts a map of the plane {@code (x, y) -> (xd, yd)} using damped Newton steps.
 * <p>
 * This class is written here because irurueta-numerical only provides single-variable root finders and has no
 * multidimensional root finder (a multidimensional Newton-Raphson root finder would belong there).
 * <p>
 * Starting at the target point, each iteration solves {@code J * delta = -(f(p) - target)} where {@code J} is the
 * Jacobian of the map. The step is halved while the residual does not decrease, giving up when the step falls
 * below {@link #MIN_STEP_FRACTION} of the full step.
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
     * Minimum fraction of the full Newton step that is tried before giving up.
     */
    private static final double MIN_STEP_FRACTION = 1e-6;

    /**
     * Smallest usable tolerance, in units in the last place of the target coordinates (or of one, if larger).
     */
    private static final double MIN_TOLERANCE_ULPS = 8.0;

    /**
     * Number of values returned by {@link PlaneMap#evaluate(double, double, double[])}.
     */
    private static final int EVALUATION_LENGTH = 6;

    /**
     * Constructor.
     */
    private DistortionNewtonSolver() {
    }

    /**
     * Finds the point {@code (x, y)} such that {@code map(x, y) = (xd, yd)}.
     * <p>
     * The 2x2 linear system of each step is solved with Cramer's rule rather than with {@code Utils.solve} of
     * irurueta-algebra, because the latter allocates matrices and decompositions for every call, which is
     * unaffordable when un-distorting every pixel of an image.
     *
     * @param map       map to be inverted.
     * @param xd        x coordinate of the target.
     * @param yd        y coordinate of the target.
     * @param maxIters  maximum number of Newton iterations.
     * @param tolerance residual norm at which iterations stop.
     * @param result    array of at least 2 elements where the solution is stored.
     * @throws DistortionException if the input is not finite, the Jacobian determinant is not positive and finite
     *                             (the point is beyond the fold of the model, where the inverse is not unique) or
     *                             there is no convergence.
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
        var x = xd;
        var y = yd;
        map.evaluate(x, y, current);
        var rx = current[0] - xd;
        var ry = current[1] - yd;
        var residual = Math.sqrt(rx * rx + ry * ry);

        for (var iter = 0; iter <= maxIters; iter++) {
            if (!Double.isFinite(residual)) {
                throw new DistortionException("Non finite residual");
            }
            if (residual <= usedTolerance) {
                result[0] = x;
                result[1] = y;
                return;
            }
            if (iter == maxIters) {
                break;
            }

            final var det = current[2] * current[5] - current[3] * current[4];
            if (!Double.isFinite(det) || det <= 0.0) {
                throw new DistortionException("Point is beyond the fold of the distortion model");
            }
            final var dx = -(current[5] * rx - current[3] * ry) / det;
            final var dy = -(current[2] * ry - current[4] * rx) / det;

            var step = 1.0;
            var accepted = false;
            while (step >= MIN_STEP_FRACTION) {
                final var tx = x + step * dx;
                final var ty = y + step * dy;
                map.evaluate(tx, ty, trial);
                final var trx = trial[0] - xd;
                final var tryy = trial[1] - yd;
                final var trialResidual = Math.sqrt(trx * trx + tryy * tryy);
                if (trialResidual < residual) {
                    x = tx;
                    y = ty;
                    rx = trx;
                    ry = tryy;
                    residual = trialResidual;
                    System.arraycopy(trial, 0, current, 0, EVALUATION_LENGTH);
                    accepted = true;
                    break;
                }
                step /= 2.0;
            }
            if (!accepted) {
                throw new DistortionException("Newton iterations stalled");
            }
        }

        throw new DistortionException("Newton iterations did not converge");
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
