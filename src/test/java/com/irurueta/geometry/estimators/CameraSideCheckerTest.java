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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Unit tests for {@link CameraSideChecker}.
 */
class CameraSideCheckerTest {

    /**
     * Seed making the random scenes repeatable.
     */
    private static final long SEED = 1L;

    /**
     * Number of random scenes to be checked.
     */
    private static final int TIMES = 20;

    /**
     * Number of random points checked in each scene.
     */
    private static final int N_POINTS = 50;

    /**
     * Focal length of the cameras.
     */
    private static final double FOCAL_LENGTH = 1000.0;

    /**
     * Maximum absolute value of the coordinates of camera centers and of points relative to them.
     */
    private static final double MAX_COORDINATE = 10.0;

    /**
     * Maximum absolute value of the rotation angles, in radians.
     */
    private static final double MAX_ANGLE = Math.PI;

    /**
     * Minimum absolute value of the homogeneous coordinate of homogeneous points.
     */
    private static final double MIN_W = 0.5;

    /**
     * Maximum absolute value of the homogeneous coordinate of homogeneous points.
     */
    private static final double MAX_W = 2.0;

    /**
     * Factor changing the sign of a camera matrix.
     */
    private static final double NEGATE = -1.0;

    @Test
    void isBehind_whenInhomogeneousPoints_agreesWithCamera() throws CameraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var checker = new CameraSideChecker();
        var behind = 0;
        for (var t = 0; t < TIMES; t++) {
            final var center = createCenter(randomizer);
            final var camera = createCamera(randomizer, center);
            checker.setCamera(camera);

            for (var i = 0; i < N_POINTS; i++) {
                final var point = createPoint(randomizer, center);
                final var expected = !new PinholeCamera(camera).isPointInFrontOfCamera(
                        new InhomogeneousPoint3D(point));

                assertEquals(expected, checker.isBehind(point));
                behind += expected ? 1 : 0;
            }
        }

        assertTrue(behind > 0);
        assertTrue(behind < TIMES * N_POINTS);
    }

    @Test
    void isBehind_whenHomogeneousPointsWithAnySignOfW_agreesWithCamera() throws CameraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var checker = new CameraSideChecker();
        var behind = 0;
        var negativeW = 0;
        for (var t = 0; t < TIMES; t++) {
            final var center = createCenter(randomizer);
            final var camera = createCamera(randomizer, center);
            checker.setCamera(camera);

            for (var i = 0; i < N_POINTS; i++) {
                final var inhomogeneous = createPoint(randomizer, center);
                final var absW = randomizer.nextDouble(MIN_W, MAX_W);
                final var w = i % 2 == 0 ? absW : -absW;
                final var point = createHomogeneousPoint(inhomogeneous, w);
                final var expected = !new PinholeCamera(camera).isPointInFrontOfCamera(
                        new InhomogeneousPoint3D(inhomogeneous));

                assertEquals(expected, checker.isBehind(point));
                behind += expected ? 1 : 0;
                negativeW += w < 0.0 ? 1 : 0;
            }
        }

        assertTrue(behind > 0);
        assertTrue(behind < TIMES * N_POINTS);
        assertTrue(negativeW > 0);
    }

    @Test
    void isBehind_whenCameraMatrixIsNegated_returnsSameResult() throws CameraException, AlgebraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var center = createCenter(randomizer);
        final var camera = createCamera(randomizer, center);
        final var matrix = camera.getInternalMatrix();
        matrix.multiplyByScalar(NEGATE);
        final var negated = new PinholeCamera(matrix);

        final var checker = new CameraSideChecker();
        checker.setCamera(camera);
        final var negatedChecker = new CameraSideChecker();
        negatedChecker.setCamera(negated);

        for (var i = 0; i < N_POINTS; i++) {
            final var point = createPoint(randomizer, center);

            assertEquals(checker.isBehind(point), negatedChecker.isBehind(point));
        }
    }

    @Test
    void isBehind_whenPointIsAtInfinity_returnsFalse() throws CameraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var checker = new CameraSideChecker();
        checker.setCamera(createCamera(randomizer, createCenter(randomizer)));

        for (var i = 0; i < N_POINTS; i++) {
            final var point = createHomogeneousPoint(createPoint(randomizer, new InhomogeneousPoint3D()), 1.0);
            point.setHomogeneousCoordinates(point.getHomX(), point.getHomY(), point.getHomZ(), 0.0);

            assertFalse(checker.isBehind(point));
        }
    }

    @Test
    void isBehind_whenNoCameraIsSet_returnsFalse() {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var checker = new CameraSideChecker();

        assertFalse(checker.isBehind(createPoint(randomizer, new InhomogeneousPoint3D())));
    }

    @Test
    void setCamera_whenCalled_doesNotModifyCamera() throws CameraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var center = createCenter(randomizer);
        final var camera = createCamera(randomizer, center);
        final var matrix = camera.getInternalMatrix();

        final var checker = new CameraSideChecker();
        checker.setCamera(camera);
        checker.isBehind(createPoint(randomizer, center));

        assertEquals(matrix, camera.getInternalMatrix());
        assertFalse(camera.isNormalized());
        assertFalse(camera.isCameraSignFixed());
    }

    @Test
    void setCameraIfChanged_whenSameInstance_keepsPreviousState() throws CameraException, WrongSizeException {
        final var camera = new PinholeCamera();
        final var checker = new CameraSideChecker();
        final var point = new InhomogeneousPoint3D(0.0, 0.0, -1.0);
        checker.setCameraIfChanged(camera);
        assertTrue(checker.isBehind(point));

        // turn the same instance around, so that the point is now in front of it
        final var matrix = new Matrix(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS);
        matrix.setElementAt(0, 0, NEGATE);
        matrix.setElementAt(1, 1, 1.0);
        matrix.setElementAt(2, 2, NEGATE);
        camera.setInternalMatrix(matrix);

        checker.setCameraIfChanged(camera);
        assertTrue(checker.isBehind(point));

        checker.setCamera(camera);
        assertFalse(checker.isBehind(point));
    }

    @Test
    void setCameraIfChanged_whenDifferentInstance_setsIt() throws CameraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var center = createCenter(randomizer);
        final var camera = createCamera(randomizer, center);
        final var checker = createIdentityChecker();

        checker.setCameraIfChanged(camera);

        for (var i = 0; i < N_POINTS; i++) {
            final var point = createPoint(randomizer, center);
            assertEquals(!camera.isPointInFrontOfCamera(new InhomogeneousPoint3D(point)), checker.isBehind(point));
        }
    }

    @Test
    void areMostBehind_whenMoreThanHalfAreBehind_returnsTrue() throws CameraException {
        final var checker = createIdentityChecker();

        assertTrue(checker.areMostBehind(createPoints(3, 2)));
    }

    @Test
    void areMostBehind_whenExactlyHalfAreBehind_returnsFalse() throws CameraException {
        final var checker = createIdentityChecker();

        assertFalse(checker.areMostBehind(createPoints(2, 2)));
    }

    @Test
    void areMostBehind_whenLessThanHalfAreBehind_returnsFalse() throws CameraException {
        final var checker = createIdentityChecker();

        assertFalse(checker.areMostBehind(createPoints(2, 3)));
    }

    @Test
    void areMostBehind_whenThereAreNoPoints_returnsFalse() throws CameraException {
        final var checker = createIdentityChecker();

        assertFalse(checker.areMostBehind(List.of()));
    }

    @Test
    void areMostBehind_whenHomogeneousPoints_doesNotModifyThem() throws CameraException {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var center = createCenter(randomizer);
        final var checker = new CameraSideChecker();
        checker.setCamera(createCamera(randomizer, center));
        final var point = createHomogeneousPoint(createPoint(randomizer, center), MAX_W);
        final var x = point.getHomX();
        final var y = point.getHomY();
        final var z = point.getHomZ();

        checker.areMostBehind(List.of(point));

        assertEquals(x, point.getHomX(), 0.0);
        assertEquals(y, point.getHomY(), 0.0);
        assertEquals(z, point.getHomZ(), 0.0);
        assertEquals(MAX_W, point.getHomW(), 0.0);
    }

    /**
     * Creates a random camera center.
     *
     * @param randomizer source of random values.
     * @return the camera center.
     */
    private static Point3D createCenter(final UniformRandomizer randomizer) {
        return createPoint(randomizer, new InhomogeneousPoint3D());
    }

    /**
     * Creates a camera with a random rotation located at provided center.
     *
     * @param randomizer source of random values.
     * @param center     camera center.
     * @return the camera.
     */
    private static PinholeCamera createCamera(final UniformRandomizer randomizer, final Point3D center) {
        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, 0.0, 0.0, 0.0);
        final var rotation = new Quaternion(
                randomizer.nextDouble(-MAX_ANGLE, MAX_ANGLE),
                randomizer.nextDouble(-MAX_ANGLE, MAX_ANGLE),
                randomizer.nextDouble(-MAX_ANGLE, MAX_ANGLE));
        return new PinholeCamera(intrinsic, rotation, center);
    }

    /**
     * Creates a random point around provided one.
     *
     * @param randomizer source of random values.
     * @param center     point around which the new one is created.
     * @return the point.
     */
    private static InhomogeneousPoint3D createPoint(final UniformRandomizer randomizer, final Point3D center) {
        return new InhomogeneousPoint3D(
                center.getInhomX() + randomizer.nextDouble(-MAX_COORDINATE, MAX_COORDINATE),
                center.getInhomY() + randomizer.nextDouble(-MAX_COORDINATE, MAX_COORDINATE),
                center.getInhomZ() + randomizer.nextDouble(-MAX_COORDINATE, MAX_COORDINATE));
    }

    /**
     * Creates the homogeneous representation of a point having provided homogeneous coordinate.
     *
     * @param point point to be represented.
     * @param w     homogeneous coordinate.
     * @return the homogeneous point.
     */
    private static HomogeneousPoint3D createHomogeneousPoint(final Point3D point, final double w) {
        return new HomogeneousPoint3D(w * point.getInhomX(), w * point.getInhomY(), w * point.getInhomZ(), w);
    }

    /**
     * Creates a checker for the identity camera, which is located at the origin and looks towards positive z.
     *
     * @return the checker.
     * @throws CameraException if the sign of the camera cannot be determined.
     */
    private static CameraSideChecker createIdentityChecker() throws CameraException {
        final var checker = new CameraSideChecker();
        checker.setCamera(new PinholeCamera());
        return checker;
    }

    /**
     * Creates points behind and in front of the identity camera.
     *
     * @param behind  number of points behind the camera.
     * @param inFront number of points in front of the camera.
     * @return the points.
     */
    private static List<Point3D> createPoints(final int behind, final int inFront) {
        final var points = new ArrayList<Point3D>(behind + inFront);
        for (var i = 0; i < behind; i++) {
            points.add(new InhomogeneousPoint3D(0.0, 0.0, -1.0));
        }
        for (var i = 0; i < inFront; i++) {
            points.add(new InhomogeneousPoint3D(0.0, 0.0, 1.0));
        }
        return points;
    }
}
