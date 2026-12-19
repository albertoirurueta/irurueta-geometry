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
 * Field of view distortion model of Devernay and Faugeras, in normalised image coordinates.
 * <p>
 * Formula, with {@code r^2 = x^2 + y^2} the squared radius of the undistorted point and {@code r_d} the radius of
 * the distorted point:
 * <ul>
 *     <li>{@code r_d = atan(2 r tan(omega / 2)) / omega}</li>
 *     <li>{@code r = tan(r_d omega) / (2 tan(omega / 2))}</li>
 * </ul>
 * and the coordinates are scaled by {@code r_d / r} (the identity when {@code omega = 0}).
 * <p>
 * Parameter order (see {@link DistortionKind#FIELD_OF_VIEW_DISTORTION}): {@code omega}.
 * <p>
 * Validity: {@code 0 <= omega < pi}, otherwise {@link IllegalArgumentException} is thrown. {@code omega = 0} means no
 * distortion. Un-distorting a point whose distorted radius satisfies {@code r_d omega >= pi / 2} raises a
 * {@link DistortionException}, because it has no counterpart on the image plane.
 * <p>
 * Used by COLMAP (camera model {@code FOV}), with a single parameter.
 * <p>
 * Both directions have a closed form, so no iteration is needed. Series expansions are used when {@code r} or
 * {@code omega} are close to zero, so that no division by zero happens and no precision is lost.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-field-of-view.html">Lens distortion: field of view model</a>.
 */
public class FieldOfViewDistortion extends NormalizedDistortion {

    /**
     * Below this argument the series expansions of {@code atan(u) / u} and {@code tan(v) / v} are used. Truncation
     * error is lower than {@code 1e-32}.
     */
    private static final double SERIES_THRESHOLD = 1e-4;

    /**
     * Number of parameters of this distortion.
     */
    private static final int NUM_PARAMETERS = 1;

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Constructor. All parameters are zero, which means no distortion.
     */
    public FieldOfViewDistortion() {
        this(0.0);
    }

    /**
     * Constructor.
     *
     * @param omega field of view of the ideal fisheye lens, in radians. Must be in range {@code [0, pi)}.
     * @throws IllegalArgumentException if omega is not in range {@code [0, pi)}.
     */
    public FieldOfViewDistortion(final double omega) {
        this(new double[]{omega});
    }

    /**
     * Constructor.
     *
     * @param parameters array containing {@code omega}. It is copied.
     * @throws IllegalArgumentException if parameters is null, does not have exactly one element or omega is not in
     *                                  range {@code [0, pi)}.
     */
    public FieldOfViewDistortion(final double[] parameters) {
        super(DistortionKind.FIELD_OF_VIEW_DISTORTION, parameters);
    }

    /**
     * Copy constructor.
     *
     * @param other instance to copy from.
     * @throws NullPointerException if provided instance is {@code null}.
     */
    public FieldOfViewDistortion(final FieldOfViewDistortion other) {
        this();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public FieldOfViewDistortion copy() {
        return new FieldOfViewDistortion(this);
    }

    /**
     * Gets the field of view of the ideal fisheye lens.
     *
     * @return omega, in radians.
     */
    public double getOmega() {
        return getInternalParameters()[0];
    }

    /**
     * Sets the field of view of the ideal fisheye lens.
     *
     * @param omega omega, in radians. Must be in range {@code [0, pi)}.
     * @throws IllegalArgumentException if omega is not in range {@code [0, pi)}.
     */
    public void setOmega(final double omega) {
        setParameters(new double[]{omega});
    }

    /**
     * Sets the parameters of this distortion. The array is copied.
     *
     * @param parameters array containing {@code omega}.
     * @throws IllegalArgumentException if parameters is null, does not have exactly one element or omega is not in
     *                                  range {@code [0, pi)}.
     */
    @Override
    public void setParameters(final double[] parameters) {
        if (parameters != null && parameters.length == NUM_PARAMETERS
                && !(parameters[0] >= 0.0 && parameters[0] < Math.PI)) {
            throw new IllegalArgumentException();
        }
        super.setParameters(parameters);
    }

    /**
     * Indicates whether distorting a point has a closed form.
     *
     * @return always true.
     */
    @Override
    public boolean isDistortClosedForm() {
        return true;
    }

    /**
     * Indicates whether un-distorting a point has a closed form.
     *
     * @return always true.
     */
    @Override
    public boolean isUndistortClosedForm() {
        return true;
    }

    /**
     * Distorts a point in normalised coordinates, in closed form.
     *
     * @param x      x coordinate of the undistorted point.
     * @param y      y coordinate of the undistorted point.
     * @param result array of at least 2 elements where the distorted coordinates are stored.
     * @throws DistortionException if the point is not finite.
     */
    @Override
    protected void distort(final double x, final double y, final double[] result) throws DistortionException {
        final var radius = Math.hypot(x, y);
        if (!Double.isFinite(radius)) {
            throw new DistortionException();
        }
        final var omega = getOmega();
        final var s = 2.0 * Math.tan(omega / 2.0);
        // r_d / r = (s / omega) * atan(r s) / (r s)
        final var scale = ratioSOverOmega(s, omega) * atanc(radius * s);
        result[0] = x * scale;
        result[1] = y * scale;
    }

    /**
     * Un-distorts a point in normalised coordinates, in closed form. The number of iterations and the tolerance
     * have no effect.
     *
     * @param x         x coordinate of the distorted point.
     * @param y         y coordinate of the distorted point.
     * @param maxIters  maximum number of iterations (not used).
     * @param tolerance tolerance of the residual (not used).
     * @param result    array of at least 2 elements where the undistorted coordinates are stored.
     * @throws DistortionException if the point is not finite or {@code r_d omega >= pi / 2}.
     */
    @Override
    protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                             final double[] result) throws DistortionException {
        final var radius = Math.hypot(x, y);
        final var omega = getOmega();
        final var v = radius * omega;
        if (!Double.isFinite(v) || v >= Math.PI / 2.0) {
            throw new DistortionException();
        }
        final var s = 2.0 * Math.tan(omega / 2.0);
        // r / r_d = (omega / s) * tan(v) / v
        final var scale = tanc(v) / ratioSOverOmega(s, omega);
        result[0] = x * scale;
        result[1] = y * scale;
    }

    /**
     * Computes {@code s / omega} where {@code s = 2 tan(omega / 2)}, which tends to one when omega tends to zero.
     *
     * @param s     value of {@code 2 tan(omega / 2)}.
     * @param omega field of view.
     * @return {@code s / omega}, or one if omega is zero.
     */
    private static double ratioSOverOmega(final double s, final double omega) {
        return omega == 0.0 ? 1.0 : s / omega;
    }

    /**
     * Computes {@code atan(u) / u}, which tends to one when u tends to zero.
     *
     * @param u argument.
     * @return {@code atan(u) / u}.
     */
    private static double atanc(final double u) {
        if (Math.abs(u) < SERIES_THRESHOLD) {
            final var u2 = u * u;
            return 1.0 + u2 * (-1.0 / 3.0 + u2 * (1.0 / 5.0 + u2 * (-1.0 / 7.0)));
        }
        return Math.atan(u) / u;
    }

    /**
     * Computes {@code tan(v) / v}, which tends to one when v tends to zero.
     *
     * @param v argument.
     * @return {@code tan(v) / v}.
     */
    private static double tanc(final double v) {
        if (Math.abs(v) < SERIES_THRESHOLD) {
            final var v2 = v * v;
            return 1.0 + v2 * (1.0 / 3.0 + v2 * (2.0 / 15.0 + v2 * (17.0 / 315.0)));
        }
        return Math.tan(v) / v;
    }
}
