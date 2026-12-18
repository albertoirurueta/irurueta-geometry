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
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.List;

/**
 * Estimates a lens distortion using all the points, with the same weight (1), minimising the sum of squared
 * distances between the measured distorted points and the ones predicted from the undistorted points (or an
 * equivalent algebraic residual for {@link DistortionKind#DIVISION_DISTORTION}).
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators.html">Distortion estimators: overview</a>.
 */
public class LMSEDistortionEstimator extends DistortionEstimator {

    /**
     * Constructor.
     *
     * @param kind kind of distortion to be estimated.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    public LMSEDistortionEstimator(final DistortionKind kind) {
        super(kind);
    }

    /**
     * Constructor.
     *
     * @param kind     kind of distortion to be estimated.
     * @param listener listener to be notified of events.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}, which
     *                                  must be estimated with {@link RadialDistortionEstimator}.
     */
    public LMSEDistortionEstimator(final DistortionKind kind, final DistortionEstimatorListener listener) {
        super(kind, listener);
    }

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @throws IllegalArgumentException if kind is not valid, or points are null, have different sizes or fewer
     *                                  points than the minimum of the kind.
     */
    public LMSEDistortionEstimator(final DistortionKind kind, final List<Point2D> distortedPoints,
                                   final List<Point2D> undistortedPoints) {
        super(kind);
        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Constructor.
     *
     * @param kind              kind of distortion to be estimated.
     * @param distortedPoints   distorted points.
     * @param undistortedPoints undistorted points.
     * @param listener          listener to be notified of events.
     * @throws IllegalArgumentException if kind is not valid, or points are null, have different sizes or fewer
     *                                  points than the minimum of the kind.
     */
    public LMSEDistortionEstimator(final DistortionKind kind, final List<Point2D> distortedPoints,
                                   final List<Point2D> undistortedPoints,
                                   final DistortionEstimatorListener listener) {
        super(kind, listener);
        internalSetPoints(distortedPoints, undistortedPoints);
    }

    /**
     * Estimates the distortion.
     *
     * @return estimated distortion, of the class that corresponds to the kind.
     * @throws LockedException              if this estimator is locked.
     * @throws NotReadyException            if input has not been provided.
     * @throws DistortionEstimatorException if a numerical error occurs (for instance, degenerate points).
     */
    @Override
    public NormalizedDistortion estimate() throws LockedException, NotReadyException, DistortionEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        try {
            locked = true;
            if (listener != null) {
                listener.onEstimateStart(this);
            }

            final var result = fit(null, null);

            if (listener != null) {
                listener.onEstimateEnd(this);
            }
            return result;
        } finally {
            locked = false;
        }
    }

    /**
     * Gets the type of estimator.
     *
     * @return type of estimator.
     */
    @Override
    public DistortionEstimatorType getType() {
        return DistortionEstimatorType.LMSE_DISTORTION_ESTIMATOR;
    }
}
