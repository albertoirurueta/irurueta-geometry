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
 * Division distortion model (Fitzgibbon, "Simultaneous linear estimation of multiple view geometry and lens
 * distortion", CVPR 2001) in normalised image coordinates.
 * <p>
 * With {@code r^2 = x^2 + y^2}, the undistorted point is obtained from the distorted one as:
 * <pre>
 *     x_u = x_d / (1 + lambda r_d^2)
 *     y_u = y_d / (1 + lambda r_d^2)
 * </pre>
 * and the inverse (distortion) is the root of the resulting quadratic that is continuous at the origin:
 * <pre>
 *     x_d = 2 x_u / (1 + sqrt(1 - 4 lambda r_u^2))
 *     y_d = 2 y_u / (1 + sqrt(1 - 4 lambda r_u^2))
 * </pre>
 * Both directions have a closed form, so no iteration is needed and the {@code maxIters} and {@code tolerance}
 * arguments of un-distortion have no effect.
 * <p>
 * Parameters (see {@link DistortionKind#DIVISION_DISTORTION}): {@code lambda}. A zero value means no distortion;
 * negative values produce barrel distortion and positive values pincushion distortion.
 * <p>
 * Validity range: un-distortion requires {@code 1 + lambda r_d^2 > 0} and {@code lambda r_d^2 <= 1}, and distortion
 * requires {@code 1 - 4 lambda r_u^2 >= 0}. Otherwise a {@link DistortionException} is raised. The latter two only
 * restrict points when {@code lambda > 0}. The condition {@code lambda r_d^2 <= 1} is the fold of the model: the
 * distorted radius is largest at {@code lambda r_d^2 = 1}, and beyond it the closed form of un-distortion would
 * return a point that does not distort back to the given one, so the point is rejected instead.
 * <p>
 * This model is not available in OpenCV. COLMAP provides it since version 4.0.0 ({@code SIMPLE_DIVISION} and
 * {@code DIVISION}). It is also used by tools that estimate lens distortion linearly together with multi-view geometry,
 * and as a simple approximation of radial distortion.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-division.html">Lens distortion: division model</a>.
 */
public class DivisionDistortion extends NormalizedDistortion {

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Margin allowed above the fold ({@code lambda r_d^2 = 1}), because the distorted image of the fold itself can
     * exceed it by rounding.
     */
    private static final double FOLD_MARGIN = 8.0 * Math.ulp(1.0);

    /**
     * Constructor. All parameters are zero, which means no distortion.
     */
    public DivisionDistortion() {
        super(DistortionKind.DIVISION_DISTORTION, new double[1]);
    }

    /**
     * Constructor.
     *
     * @param lambda division coefficient.
     * @throws IllegalArgumentException if lambda is not finite.
     */
    public DivisionDistortion(final double lambda) {
        super(DistortionKind.DIVISION_DISTORTION, new double[]{lambda});
    }

    /**
     * Constructor.
     *
     * @param parameters parameters, containing only {@code lambda}.
     * @throws IllegalArgumentException if parameters is null, its length is not 1 or any value is not finite.
     */
    public DivisionDistortion(final double[] parameters) {
        super(DistortionKind.DIVISION_DISTORTION, parameters);
    }

    /**
     * Copy constructor.
     *
     * @param other instance to copy from.
     * @throws NullPointerException if provided instance is {@code null}.
     */
    public DivisionDistortion(final DivisionDistortion other) {
        this();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public DivisionDistortion copy() {
        return new DivisionDistortion(this);
    }

    /**
     * Gets the division coefficient.
     *
     * @return division coefficient.
     */
    public double getLambda() {
        return getInternalParameters()[0];
    }

    /**
     * Sets the division coefficient.
     *
     * @param lambda division coefficient.
     * @throws IllegalArgumentException if lambda is not finite.
     */
    public void setLambda(final double lambda) {
        setParameters(new double[]{lambda});
    }

    /**
     * Indicates that distorting a point has a closed form.
     *
     * @return always true.
     */
    @Override
    public boolean isDistortClosedForm() {
        return true;
    }

    /**
     * Indicates that un-distorting a point has a closed form.
     *
     * @return always true.
     */
    @Override
    public boolean isUndistortClosedForm() {
        return true;
    }

    /**
     * Distorts a point in normalised coordinates.
     *
     * @param x      x coordinate of the undistorted point.
     * @param y      y coordinate of the undistorted point.
     * @param result array of at least 2 elements where the distorted coordinates are stored.
     * @throws DistortionException if {@code 1 - 4 lambda r^2} is negative or not finite.
     */
    @Override
    protected void distort(final double x, final double y, final double[] result) throws DistortionException {
        final var lambda = getInternalParameters()[0];
        final var radicand = 1.0 - 4.0 * lambda * (x * x + y * y);
        if (radicand < 0.0) {
            throw new DistortionException();
        }
        if (!Double.isFinite(radicand)) {
            throw new DistortionException(NON_FINITE_RESULT);
        }
        final var scale = 2.0 / (1.0 + Math.sqrt(radicand));
        result[0] = x * scale;
        result[1] = y * scale;
    }

    /**
     * Un-distorts a point in normalised coordinates. The closed form does not use maxIters nor tolerance.
     *
     * @param x         x coordinate of the distorted point.
     * @param y         y coordinate of the distorted point.
     * @param maxIters  ignored.
     * @param tolerance ignored.
     * @param result    array of at least 2 elements where the undistorted coordinates are stored.
     * @throws DistortionException if {@code 1 + lambda r^2} is not positive, or if the point is beyond the fold of
     *                             the model ({@code lambda r^2} is greater than 1, with a small tolerance for
     *                             rounding).
     */
    @Override
    protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                             final double[] result) throws DistortionException {
        final var lambda = getInternalParameters()[0];
        final var scaledRadius = lambda * (x * x + y * y);
        final var denominator = 1.0 + scaledRadius;
        if (Double.isNaN(denominator) || denominator <= 0.0) {
            throw new DistortionException();
        }
        if (scaledRadius > 1.0 + FOLD_MARGIN) {
            throw new DistortionException("Point is beyond the fold of the distortion model");
        }
        result[0] = x / denominator;
        result[1] = y / denominator;
    }
}
