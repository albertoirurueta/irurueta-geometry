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

import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.List;

/**
 * Base class of the estimators of lens distortion models other than {@code RadialDistortion}, which are found from
 * pairs of distorted and undistorted points expressed in normalised coordinates. The model is selected with a
 * {@link DistortionKind}, and {@link #estimate()} returns a {@link NormalizedDistortion} that can be cast to the
 * class of the kind when typed getters are needed.
 * <p>
 * {@link DistortionKind#BROWN_RADIAL_DISTORTION} is not supported: {@link RadialDistortionEstimator} must be used
 * instead, because it has a distortion center, intrinsic parameters and a variable number of coefficients.
 * <p>
 * The minimum number of points depends on the kind, because radial coefficients only appear in the component of the
 * equations along the radius, so each point gives a single equation for them:
 * <table>
 * <caption>Minimum number of points</caption>
 * <tr><th>Kind</th><th>Parameters</th><th>Minimum points</th></tr>
 * <tr><td>BROWN_CONRADY_DISTORTION</td><td>5</td><td>3</td></tr>
 * <tr><td>KANNALA_BRANDT_DISTORTION</td><td>4</td><td>4</td></tr>
 * <tr><td>THIN_PRISM_FISHEYE_DISTORTION</td><td>8</td><td>6</td></tr>
 * <tr><td>DIVISION_DISTORTION</td><td>1</td><td>1</td></tr>
 * <tr><td>RATIONAL_DISTORTION</td><td>8</td><td>6</td></tr>
 * <tr><td>FIELD_OF_VIEW_DISTORTION</td><td>1</td><td>1</td></tr>
 * </table>
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators.html">Distortion estimators: overview</a>.
 */
public abstract class DistortionEstimator {

    /**
     * Default type of estimator.
     */
    public static final DistortionEstimatorType DEFAULT_ESTIMATOR_TYPE =
            DistortionEstimatorType.LMSE_DISTORTION_ESTIMATOR;

    /**
     * Indicates if this estimator is locked because an estimation is being computed.
     */
    protected boolean locked;

    /**
     * Listener to be notified of events such as when estimation starts or ends.
     */
    protected DistortionEstimatorListener listener;

    /**
     * List of distorted points.
     */
    protected List<Point2D> distortedPoints;

    /**
     * List of undistorted points.
     */
    protected List<Point2D> undistortedPoints;

    /**
     * Kind of distortion to be estimated.
     */
    private DistortionKind kind;

    /**
     * Fitter of the current kind.
     */
    private DistortionFitter fitter;

    /**
     * Constructor.
     *
     * @param kind kind of distortion to be estimated.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    protected DistortionEstimator(final DistortionKind kind) {
        this.fitter = DistortionFitterFactory.create(kind);
        this.kind = kind;
    }

    /**
     * Constructor.
     *
     * @param kind     kind of distortion to be estimated.
     * @param listener listener to be notified of events.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    protected DistortionEstimator(final DistortionKind kind, final DistortionEstimatorListener listener) {
        this(kind);
        this.listener = listener;
    }

    /**
     * Gets the kind of distortion to be estimated.
     *
     * @return kind of distortion.
     */
    public DistortionKind getKind() {
        return kind;
    }

    /**
     * Sets the kind of distortion to be estimated. Points are kept.
     *
     * @param kind kind of distortion.
     * @throws LockedException          if this estimator is locked.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    public void setKind(final DistortionKind kind) throws LockedException {
        if (locked) {
            throw new LockedException();
        }
        this.fitter = DistortionFitterFactory.create(kind);
        this.kind = kind;
    }

    /**
     * Gets the minimum number of points required by the current kind.
     *
     * @return minimum number of points.
     */
    public int getMinNumberOfPoints() {
        return fitter.getMinNumberOfPoints();
    }

    /**
     * Gets the minimum number of points required by a kind of distortion.
     *
     * @param kind kind of distortion.
     * @return minimum number of points.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    public static int getMinNumberOfPoints(final DistortionKind kind) {
        return DistortionFitterFactory.create(kind).getMinNumberOfPoints();
    }

    /**
     * Gets the listener.
     *
     * @return listener.
     */
    public DistortionEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets the listener.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if this estimator is locked.
     */
    public void setListener(final DistortionEstimatorListener listener) throws LockedException {
        if (locked) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Indicates whether this estimator is locked because an estimation is being computed.
     *
     * @return true if locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Sets the lists of corresponding distorted and undistorted points.
     *
     * @param distortedPoints   distorted points, which are obtained after distortion is applied to undistorted ones.
     * @param undistortedPoints undistorted points.
     * @throws LockedException          if this estimator is locked.
     * @throws IllegalArgumentException if lists are null, have different sizes or fewer points than the minimum of
     *                                  the current kind.
     */
    public void setPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints)
            throws LockedException {
        if (locked) {
            throw new LockedException();
        }
        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Gets the distorted points.
     *
     * @return distorted points.
     */
    public List<Point2D> getDistortedPoints() {
        return distortedPoints;
    }

    /**
     * Gets the undistorted points.
     *
     * @return undistorted points.
     */
    public List<Point2D> getUndistortedPoints() {
        return undistortedPoints;
    }

    /**
     * Indicates whether the lists of points are valid for the current kind: not null, with the same size and at
     * least the minimum number of points.
     *
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @return true if valid, false otherwise.
     */
    public boolean areValidPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        return distortedPoints != null && undistortedPoints != null
                && distortedPoints.size() == undistortedPoints.size()
                && distortedPoints.size() >= getMinNumberOfPoints();
    }

    /**
     * Indicates whether points are available.
     *
     * @return true if available, false otherwise.
     */
    public boolean arePointsAvailable() {
        return distortedPoints != null && undistortedPoints != null;
    }

    /**
     * Indicates whether this estimator is ready to start the estimation, which requires valid points for the
     * current kind.
     *
     * @return true if ready, false otherwise.
     */
    public boolean isReady() {
        return arePointsAvailable() && areValidPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Estimates the distortion.
     *
     * @return estimated distortion, of the class that corresponds to the kind.
     * @throws LockedException              if this estimator is locked.
     * @throws NotReadyException            if input has not been provided.
     * @throws DistortionEstimatorException if a numerical error occurs (for instance, degenerate points).
     */
    public abstract NormalizedDistortion estimate() throws LockedException, NotReadyException,
            DistortionEstimatorException;

    /**
     * Gets the type of estimator.
     *
     * @return type of estimator.
     */
    public abstract DistortionEstimatorType getType();

    /**
     * Creates an estimator of the default type.
     *
     * @param kind kind of distortion.
     * @return a new estimator.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    public static DistortionEstimator create(final DistortionKind kind) {
        return create(kind, DEFAULT_ESTIMATOR_TYPE);
    }

    /**
     * Creates an estimator of the given type.
     *
     * @param kind kind of distortion.
     * @param type type of estimator.
     * @return a new estimator.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    public static DistortionEstimator create(final DistortionKind kind, final DistortionEstimatorType type) {
        return type == DistortionEstimatorType.WEIGHTED_DISTORTION_ESTIMATOR
                ? new WeightedDistortionEstimator(kind) : new LMSEDistortionEstimator(kind);
    }

    /**
     * Sets the points without checking whether this estimator is locked.
     *
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @throws IllegalArgumentException if points are not valid.
     */
    protected void internalSetPoints(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        if (!areValidPoints(distortedPoints, undistortedPoints)) {
            throw new IllegalArgumentException();
        }
        this.distortedPoints = distortedPoints;
        this.undistortedPoints = undistortedPoints;
    }

    /**
     * Fits the current kind of distortion to the points whose flag is set, multiplying residuals by the weights.
     * Callers are responsible for locking and for notifying the listener.
     *
     * @param weights  weights of each point, or null if all of them are 1.
     * @param selected flags of the points to be used, or null to use all of them.
     * @return estimated distortion.
     * @throws DistortionEstimatorException if the fit fails.
     */
    protected NormalizedDistortion fit(final double[] weights, final boolean[] selected)
            throws DistortionEstimatorException {
        final var total = distortedPoints.size();
        var n = 0;
        for (var i = 0; i < total; i++) {
            if (selected == null || selected[i]) {
                n++;
            }
        }

        final var ux = new double[n];
        final var uy = new double[n];
        final var dx = new double[n];
        final var dy = new double[n];
        final var w = weights != null ? new double[n] : null;

        var counter = 0;
        for (var i = 0; i < total; i++) {
            if (selected == null || selected[i]) {
                final var undistorted = undistortedPoints.get(i);
                final var distorted = distortedPoints.get(i);
                ux[counter] = undistorted.getInhomX();
                uy[counter] = undistorted.getInhomY();
                dx[counter] = distorted.getInhomX();
                dy[counter] = distorted.getInhomY();
                if (w != null) {
                    w[counter] = weights[i];
                }
                counter++;
            }
        }

        try {
            final var parameters = fitter.fit(ux, uy, dx, dy, w, n);
            return (NormalizedDistortion) Distortion.create(kind, parameters);
        } catch (final DistortionEstimatorException e) {
            throw e;
        } catch (final RuntimeException e) {
            throw new DistortionEstimatorException(e);
        }
    }
}
