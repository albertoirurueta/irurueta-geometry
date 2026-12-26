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
package com.irurueta.geometry.estimators;

import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;

import java.util.List;

/**
 * Tells which 3D points are behind a pinhole camera. Neither the camera nor the points are modified.
 * <p>
 * The camera is provided once with {@link #setCamera(PinholeCamera)}, which computes its sign, and then any
 * number of points can be checked against it. Points at infinity (those whose homogeneous {@code w} coordinate
 * is zero) have no side, hence they are never considered to be behind the camera.
 * <p>
 * {@link PinholeCamera#isPointInFrontOfCamera(Point3D)} is not used because it normalizes, and hence modifies,
 * the point it receives (and the camera), and it computes a determinant on each call.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 */
final class CameraSideChecker {

    /**
     * Third row of the camera matrix, with the sign of the camera fixed. All values are zero until a camera is set,
     * so that no point is considered to be behind.
     */
    private final double[] row = new double[PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS];

    /**
     * Camera that points are currently checked against, or {@code null} if none has been set.
     */
    private PinholeCamera camera;

    /**
     * Constructor.
     */
    CameraSideChecker() {
    }

    /**
     * Sets the camera that points will be checked against. Its current state is copied, so this method must be
     * called again if the camera is changed afterwards in a way that moves the points to a different side.
     *
     * @param camera camera to check points against; must not be {@code null}.
     * @throws CameraException if the sign of the camera cannot be determined because of numerical instability.
     */
    void setCamera(final PinholeCamera camera) throws CameraException {
        this.camera = null;
        final var sign = camera.getCameraSign();
        final var matrix = camera.getInternalMatrix();
        for (var i = 0; i < row.length; i++) {
            row[i] = sign * matrix.getElementAt(2, i);
        }
        this.camera = camera;
    }

    /**
     * Sets the camera that points will be checked against, only if it is not the same instance that was set last.
     * Hence, changes made to that instance afterwards are not taken into account.
     *
     * @param camera camera to check points against; must not be {@code null}.
     * @throws CameraException if the sign of the camera cannot be determined because of numerical instability.
     */
    // instances are intentionally compared by reference
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    void setCameraIfChanged(final PinholeCamera camera) throws CameraException {
        if (camera != this.camera) {
            setCamera(camera);
        }
    }

    /**
     * Indicates whether a point is behind the camera.
     *
     * @param point point to be checked; must not be {@code null}.
     * @return {@code true} if the point is behind the camera, {@code false} if it is in front of it, on its
     * principal plane or at infinity.
     */
    boolean isBehind(final Point3D point) {
        final var w = point.getHomW();
        return w * (row[0] * point.getHomX() + row[1] * point.getHomY() + row[2] * point.getHomZ() + row[3] * w) < 0.0;
    }

    /**
     * Indicates whether more than half of the points are behind the camera.
     *
     * @param points points to be checked; must not be {@code null}.
     * @return {@code true} if more than half of the points are behind the camera, {@code false} otherwise (also
     * when the list is empty).
     */
    boolean areMostBehind(final List<Point3D> points) {
        return 2 * points.stream().filter(this::isBehind).count() > points.size();
    }
}
