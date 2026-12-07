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
package com.irurueta.geometry.refiners;

import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Utils;

/**
 * Gauge constraint used when refining points in homogeneous coordinates.
 * Homogeneous coordinates are defined up to scale, hence a Levenberg-Marquardt fit of
 * point-to-line or point-to-plane residuals has a rank-deficient normal matrix, and its
 * covariance cannot be estimated once residuals vanish. Refiners add one extra sample
 * whose residual is this constraint, {@code weight * (||point||^2 - 1)}, which keeps the
 * refined point at unit norm.
 * The weight makes the constraint gradient comparable to the gradients of the other
 * residuals, so that the fit stays well-conditioned. It is the root mean square of the
 * gradients of the residuals collected during the first evaluation pass (at the initial
 * estimation), which the fitter completes before evaluating the extra sample.
 * Instances of this class are not thread-safe: they are meant to be used from a single
 * thread for performance reasons.
 * <p>
 * The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/point-line-plane-estimators.html">Point,
 * Line and Plane Estimators</a> (gauge fixing).
 */
final class HomogeneousPointGauge {

    /**
     * Number of residuals other than the gauge constraint.
     */
    private final int numResiduals;

    /**
     * Sum of the squared gradients of the residuals collected during the first pass.
     */
    private double sqrGradientSum;

    /**
     * Weight of the constraint, or zero until the first pass has been completed.
     */
    private double weight;

    /**
     * Constructor.
     *
     * @param numResiduals number of residuals other than the gauge constraint.
     */
    HomogeneousPointGauge(final int numResiduals) {
        this.numResiduals = numResiduals;
    }

    /**
     * Scales provided homogeneous coordinates to unit norm, where the constraint is zero.
     *
     * @param params homogeneous coordinates to be normalized in place.
     */
    static void normalize(final double[] params) {
        ArrayUtils.multiplyByScalar(params, 1.0 / Utils.normF(params), params);
    }

    /**
     * Collects the gradient of a residual until the weight of the constraint is set.
     *
     * @param derivatives gradient of a residual respect to the point coordinates.
     */
    void accumulate(final double[] derivatives) {
        if (weight == 0.0) {
            for (final var derivative : derivatives) {
                sqrGradientSum += derivative * derivative;
            }
        }
    }

    /**
     * Evaluates the constraint, setting its weight on the first call.
     *
     * @param params      homogeneous coordinates of the point being refined.
     * @param derivatives array where derivatives of the constraint respect to each
     *                    coordinate are stored.
     * @return weighted value of the constraint, which is zero for unit-norm points.
     */
    double evaluate(final double[] params, final double[] derivatives) {
        if (weight == 0.0) {
            final var rmsGradient = Math.sqrt(sqrGradientSum / numResiduals);
            weight = rmsGradient > 0.0 ? rmsGradient : 1.0;
        }

        var sqrNorm = 0.0;
        for (var j = 0; j < params.length; j++) {
            sqrNorm += params[j] * params[j];
            derivatives[j] = 2.0 * weight * params[j];
        }
        return weight * (sqrNorm - 1.0);
    }
}
