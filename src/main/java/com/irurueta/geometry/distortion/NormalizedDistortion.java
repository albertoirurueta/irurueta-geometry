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

import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;

import java.util.Arrays;

/**
 * Base class of the distortion models that work in normalised image coordinates, that is, coordinates of the
 * image plane of a camera with unit focal length and the principal point at the origin.
 * <p>
 * Subclasses implement {@link #distort(double, double, double[])} and
 * {@link #undistort(double, double, int, double, double[])}. Points are converted using their inhomogeneous
 * coordinates.
 * <p>
 * If a coordinate of a point to be mapped is not finite (including points at infinity), or a coordinate of the
 * result is not finite (e.g. because of an overflow), a {@link DistortionException} is raised and the output point is
 * not modified.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/lens-distortion.html">Lens Distortion</a>.
 */
public abstract class NormalizedDistortion extends Distortion {

    /**
     * Default maximum number of iterations of iterative un-distortion.
     */
    public static final int DEFAULT_MAX_ITERS = 50;

    /**
     * Default tolerance of iterative un-distortion, as the norm of the residual in normalised coordinates.
     */
    public static final double DEFAULT_TOLERANCE = 1e-12;

    /**
     * Message of the exception raised when a coordinate of the result is not finite.
     */
    static final String NON_FINITE_RESULT = "Non finite result";

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Message of the exception raised when a coordinate of the input point is not finite.
     */
    private static final String NON_FINITE_INPUT = "Non finite input";

    /**
     * Kind of this distortion.
     */
    private final DistortionKind kind;

    /**
     * Parameters of this distortion.
     */
    private double[] parameters;

    /**
     * Constructor.
     *
     * @param kind       kind of this distortion.
     * @param parameters parameters, in the order documented by the kind.
     * @throws IllegalArgumentException if parameters is null, its length is not valid for the kind or any value is
     *                                  not finite.
     */
    protected NormalizedDistortion(final DistortionKind kind, final double[] parameters) {
        this.kind = kind;
        setParameters(parameters);
    }

    /**
     * Creates a deep copy of this instance. Concrete subclasses must override it to return an instance of their own
     * class.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public abstract NormalizedDistortion copy();

    /**
     * Replaces the whole state of this instance with the state of provided instance. Subclasses that cache values
     * derived from the parameters must override it, call this method first and copy their cached values.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if provided instance is {@code null}.
     * @throws IllegalArgumentException if provided instance is not of the same concrete class as this instance or
     *                                  has a different kind (this instance is left unmodified).
     */
    @Override
    public void copyFrom(final Distortion other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        final var source = (NormalizedDistortion) other;
        if (source.kind != kind) {
            throw new IllegalArgumentException("Instances must be of the same kind");
        }
        parameters = source.parameters.clone();
    }

    /**
     * Distorts provided 2D point and stores result into provided distorted point.
     * Both points may be the same instance.
     *
     * @param undistortedPoint undistorted point to be distorted.
     * @param distortedPoint   distorted point where result is stored.
     * @throws NotSupportedException never raised by this implementation.
     * @throws DistortionException   raised if distortion computation failed, or if a coordinate of the point or of
     *                               the result is not finite (the distorted point is not modified).
     */
    @Override
    public void distort(final Point2D undistortedPoint, final Point2D distortedPoint)
            throws NotSupportedException, DistortionException {
        final var x = undistortedPoint.getInhomX();
        final var y = undistortedPoint.getInhomY();
        checkFinite(x, y, NON_FINITE_INPUT);
        final var result = new double[2];
        distort(x, y, result);
        checkFinite(result[0], result[1], NON_FINITE_RESULT);
        distortedPoint.setInhomogeneousCoordinates(result[0], result[1]);
    }

    /**
     * Un-distorts provided 2D point and stores result into provided undistorted point, using
     * {@link #DEFAULT_MAX_ITERS} and {@link #DEFAULT_TOLERANCE}.
     * Both points may be the same instance.
     *
     * @param distortedPoint   distorted point to be undistorted.
     * @param undistortedPoint undistorted point where result is stored.
     * @throws NotSupportedException never raised by this implementation.
     * @throws DistortionException   raised if un-distortion computation failed, or if a coordinate of the point or
     *                               of the result is not finite (the undistorted point is not modified).
     */
    @Override
    public void undistort(final Point2D distortedPoint, final Point2D undistortedPoint)
            throws NotSupportedException, DistortionException {
        undistort(distortedPoint, undistortedPoint, DEFAULT_MAX_ITERS, DEFAULT_TOLERANCE);
    }

    /**
     * Un-distorts provided 2D point and stores result into provided undistorted point.
     * Both points may be the same instance.
     *
     * @param distortedPoint   distorted point to be undistorted.
     * @param undistortedPoint undistorted point where result is stored.
     * @param maxIters         maximum number of iterations. Must be positive.
     * @param tolerance        tolerance of the residual in normalised coordinates. Must be positive.
     * @throws IllegalArgumentException if maxIters or tolerance are not positive.
     * @throws NotSupportedException    never raised by this implementation.
     * @throws DistortionException      raised if un-distortion computation failed, or if a coordinate of the point
     *                                  or of the result is not finite (the undistorted point is not modified).
     */
    public void undistort(final Point2D distortedPoint, final Point2D undistortedPoint, final int maxIters,
                          final double tolerance) throws NotSupportedException, DistortionException {
        if (maxIters <= 0 || Double.isNaN(tolerance) || tolerance <= 0.0) {
            throw new IllegalArgumentException();
        }
        final var x = distortedPoint.getInhomX();
        final var y = distortedPoint.getInhomY();
        checkFinite(x, y, NON_FINITE_INPUT);
        final var result = new double[2];
        undistort(x, y, maxIters, tolerance, result);
        checkFinite(result[0], result[1], NON_FINITE_RESULT);
        undistortedPoint.setInhomogeneousCoordinates(result[0], result[1]);
    }

    /**
     * Indicates whether this instance can distort points.
     *
     * @return always true.
     */
    @Override
    public boolean canDistort() {
        return true;
    }

    /**
     * Indicates whether this instance can un-distort points.
     *
     * @return always true.
     */
    @Override
    public boolean canUndistort() {
        return true;
    }

    /**
     * Returns kind of distortion.
     *
     * @return kind of distortion.
     */
    @Override
    public DistortionKind getKind() {
        return kind;
    }

    /**
     * Gets a copy of the parameters of this distortion.
     *
     * @return a new array containing the parameters.
     */
    @Override
    public double[] getParameters() {
        return Arrays.copyOf(parameters, parameters.length);
    }

    /**
     * Sets the parameters of this distortion. The array is copied.
     *
     * @param parameters parameters to be set.
     * @throws IllegalArgumentException if parameters is null, its length is not valid for this distortion or any
     *                                  value is not finite.
     */
    @Override
    public void setParameters(final double[] parameters) {
        if (parameters == null) {
            throw new IllegalArgumentException();
        }
        final var expected = getKind().getNumParameters();
        if (expected != DistortionKind.VARIABLE_NUM_PARAMETERS && parameters.length != expected) {
            throw new IllegalArgumentException();
        }
        for (final var parameter : parameters) {
            if (!Double.isFinite(parameter)) {
                throw new IllegalArgumentException();
            }
        }
        this.parameters = Arrays.copyOf(parameters, parameters.length);
    }

    /**
     * Distorts a point in normalised coordinates.
     *
     * @param x      x coordinate of the undistorted point.
     * @param y      y coordinate of the undistorted point.
     * @param result array of at least 2 elements where the distorted coordinates are stored.
     * @throws DistortionException if distortion computation failed.
     */
    protected abstract void distort(double x, double y, double[] result) throws DistortionException;

    /**
     * Un-distorts a point in normalised coordinates.
     *
     * @param x         x coordinate of the distorted point.
     * @param y         y coordinate of the distorted point.
     * @param maxIters  maximum number of iterations.
     * @param tolerance tolerance of the residual.
     * @param result    array of at least 2 elements where the undistorted coordinates are stored.
     * @throws DistortionException if un-distortion computation failed.
     */
    protected abstract void undistort(double x, double y, int maxIters, double tolerance, double[] result)
            throws DistortionException;

    /**
     * Gets the internal array of parameters, without copying it, to avoid an allocation for every mapped point.
     * It must not be modified.
     *
     * @return internal array of parameters.
     */
    double[] getInternalParameters() {
        return parameters;
    }

    /**
     * Checks that provided coordinates are finite.
     *
     * @param x       x coordinate.
     * @param y       y coordinate.
     * @param message message of the exception to be raised.
     * @throws DistortionException if any coordinate is not finite.
     */
    private static void checkFinite(final double x, final double y, final String message)
            throws DistortionException {
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            throw new DistortionException(message);
        }
    }
}
