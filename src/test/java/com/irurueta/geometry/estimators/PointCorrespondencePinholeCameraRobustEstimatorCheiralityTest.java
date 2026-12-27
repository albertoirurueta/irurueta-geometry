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
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests the cheirality check of the point correspondence based pinhole camera robust estimators (EPnP, UPnP and
 * DLT, each with every robust method), i.e. that the side of the camera where 3D points lie is taken into account.
 */
class PointCorrespondencePinholeCameraRobustEstimatorCheiralityTest {

    /**
     * Number of random scenes checked for each estimator.
     */
    private static final int SCENES = 40;

    /**
     * Number of correspondences of each scene.
     */
    private static final int N_POINTS = 55;

    /**
     * Focal length of the cameras.
     */
    private static final double FOCAL_LENGTH = 1000.0;

    /**
     * Half the side of the cube, centered at the origin, containing the 3D points.
     */
    private static final double HALF_SIDE = 1.5;

    /**
     * Distance from the camera to the center of the cube.
     */
    private static final double DISTANCE = 10.0;

    /**
     * Maximum absolute value of each Euler angle of the camera rotation.
     */
    private static final double MAX_ANGLE = 0.3;

    /**
     * Standard deviation of the noise of 2D points, expressed in pixels.
     */
    private static final double NOISE_2D = 0.5;

    /**
     * Standard deviation of the noise of 3D points.
     */
    private static final double NOISE_3D = 0.15;

    /**
     * Fraction of correspondences that are outliers.
     */
    private static final double OUTLIER_RATIO = 0.2;

    /**
     * Standard deviation of the additional error of outliers, expressed in pixels.
     */
    private static final double OUTLIER_ERROR = 50.0;

    /**
     * Threshold to consider a correspondence an inlier, expressed in pixels.
     */
    private static final double THRESHOLD = 10.0;

    /**
     * Maximum number of iterations of the robust estimators.
     */
    private static final int MAX_ITERATIONS = 1000;

    /**
     * Seed of the robust estimators.
     */
    private static final long ESTIMATOR_SEED = 1L;

    /**
     * Quality score of inliers.
     */
    private static final double INLIER_SCORE = 1.0;

    /**
     * Quality score of outliers.
     */
    private static final double OUTLIER_SCORE = 0.5;

    /**
     * Maximum median error of the camera center when images have their y axis pointing up.
     */
    private static final double MAX_MEDIAN_CENTER_ERROR = 1.5;

    /**
     * Minimum number of scenes where all points must be behind the camera when images have their y axis pointing
     * up. A robust estimator can fail to find the right camera of an occasional scene, and results can differ
     * slightly between platforms, so a margin is left (39 or 40 of 40 were measured).
     */
    private static final int MIN_SCENES_WITH_ALL_POINTS_BEHIND = SCENES - 5;

    /**
     * Results of the estimations already computed, so that they are shared among tests.
     */
    private static final Map<String, List<Outcome>> CACHE = new HashMap<>();

    @ParameterizedTest
    @MethodSource("estimators")
    void estimate_whenNoisyPoints_returnsCameraWithMostPointsInFront(
            final Algorithm algorithm, final RobustEstimatorMethod method) {
        final var outcomes = outcomes(algorithm, method, true, false);

        assertFalse(outcomes.isEmpty());
        assertEquals(0, countWithMostPointsBehind(outcomes));
    }

    @ParameterizedTest
    @MethodSource("estimators")
    void estimate_whenNoisyPoints_returnsInliersInFront(
            final Algorithm algorithm, final RobustEstimatorMethod method) {
        final var outcomes = outcomes(algorithm, method, true, false);

        // MSAC provides no inliers data when no candidate improving the median residual had inliers
        final var withInliers = outcomes.stream().filter(outcome -> outcome.inliersData() != null).toList();
        assertFalse(withInliers.isEmpty());
        for (final var outcome : withInliers) {
            final var inliers = outcome.inliersData().getInliers();
            assertTrue(inliers.cardinality() > 0);
            for (var i = inliers.nextSetBit(0); i >= 0; i = inliers.nextSetBit(i + 1)) {
                assertTrue(isInFront(outcome.camera(), outcome.scene().points3D().get(i)));
            }
        }
    }

    @ParameterizedTest
    @MethodSource("estimatorsReproducingIssue")
    void estimate_whenCheiralityIsNotChecked_mayReturnCameraWithPointsBehind(
            final Algorithm algorithm, final RobustEstimatorMethod method) {
        final var outcomes = outcomes(algorithm, method, false, false);

        assertTrue(countWithMostPointsBehind(outcomes) > 0);
    }

    @ParameterizedTest
    @MethodSource("estimators")
    void estimate_whenYAxisPointsUpAndCheiralityIsNotChecked_returnsCameraWithPointsBehind(
            final Algorithm algorithm, final RobustEstimatorMethod method)
            throws CameraException, NotAvailableException, AlgebraException {
        final var outcomes = outcomes(algorithm, method, false, true);

        assertEquals(SCENES, outcomes.size());
        final var errors = new ArrayList<Double>(outcomes.size());
        var allBehind = 0;
        for (final var outcome : outcomes) {
            if (outcome.scene().points3D().stream().noneMatch(point -> isInFront(outcome.camera(), point))) {
                allBehind++;
            }
            errors.add(centerError(outcome));
        }
        assertTrue(allBehind >= MIN_SCENES_WITH_ALL_POINTS_BEHIND);
        errors.sort(null);
        assertTrue(errors.get(errors.size() / 2) < MAX_MEDIAN_CENTER_ERROR);
    }

    @ParameterizedTest
    @MethodSource("estimators")
    void isCheiralityChecked_whenEstimatorIsCreated_returnsDefaultAndCanBeChanged(
            final Algorithm algorithm, final RobustEstimatorMethod method) throws LockedException {
        final var estimator = create(algorithm, method, createScene(0, false));

        assertEquals(PointCorrespondencePinholeCameraRobustEstimator.DEFAULT_CHEIRALITY_CHECKED,
                estimator.isCheiralityChecked());
        assertTrue(estimator.isCheiralityChecked());

        estimator.setCheiralityChecked(false);
        assertFalse(estimator.isCheiralityChecked());

        estimator.setCheiralityChecked(true);
        assertTrue(estimator.isCheiralityChecked());
    }

    @ParameterizedTest
    @MethodSource("estimators")
    void setCheiralityChecked_whenEstimationIsInProgress_throwsLockedException(
            final Algorithm algorithm, final RobustEstimatorMethod method) throws Exception {
        final var estimator = create(algorithm, method, createScene(0, false));
        final var calls = new int[1];
        estimator.setListener(new PinholeCameraRobustEstimatorListener() {
            @Override
            public void onEstimateStart(final PinholeCameraRobustEstimator e) {
                calls[0]++;
                assertThrows(LockedException.class, () -> estimator.setCheiralityChecked(false));
            }

            @Override
            public void onEstimateEnd(final PinholeCameraRobustEstimator e) {
                // not needed
            }

            @Override
            public void onEstimateNextIteration(final PinholeCameraRobustEstimator e, final int iteration) {
                // not needed
            }

            @Override
            public void onEstimateProgressChange(final PinholeCameraRobustEstimator e, final float progress) {
                // not needed
            }
        });

        estimator.estimate();

        assertEquals(1, calls[0]);
        assertTrue(estimator.isCheiralityChecked());
        assertFalse(estimator.isLocked());
    }

    /**
     * Provides every combination of algorithm and robust method.
     *
     * @return arguments of the parameterized tests.
     */
    private static Stream<Arguments> estimators() {
        return Stream.of(Algorithm.values()).flatMap(algorithm -> Stream.of(RobustEstimatorMethod.values())
                .map(method -> Arguments.of(algorithm, method)));
    }

    /**
     * Provides the combinations for which the seeded scenes produce cameras with most points behind when the
     * cheirality check is disabled. Only MSAC is used, because it produces many of them (16 to 22 of 40 scenes
     * were measured), while other methods produce so few that the result could differ between platforms.
     *
     * @return arguments of the parameterized test.
     */
    private static Stream<Arguments> estimatorsReproducingIssue() {
        return Stream.of(Algorithm.values()).map(algorithm -> Arguments.of(algorithm, RobustEstimatorMethod.MSAC));
    }

    /**
     * Estimates the cameras of all the scenes. Scenes where no solution is found are not included.
     *
     * @param algorithm        algorithm to be used.
     * @param method           robust method to be used.
     * @param cheiralityChecked whether the cheirality check is enabled.
     * @param yUp              whether the y axis of images points up, in which case 3D points are exact.
     * @return the results of the successful estimations.
     */
    private static List<Outcome> outcomes(
            final Algorithm algorithm, final RobustEstimatorMethod method, final boolean cheiralityChecked,
            final boolean yUp) {
        final var key = algorithm + " " + method + " " + cheiralityChecked + " " + yUp;
        return CACHE.computeIfAbsent(key, ignore -> {
            final var result = new ArrayList<Outcome>(SCENES);
            for (var i = 0; i < SCENES; i++) {
                final var scene = createScene(i, yUp);
                final var estimator = create(algorithm, method, scene);
                try {
                    estimator.setCheiralityChecked(cheiralityChecked);
                    final var camera = estimator.estimate();
                    result.add(new Outcome(scene, camera, estimator.getInliersData()));
                } catch (final RobustEstimatorException e) {
                    // no solution was found for this scene
                } catch (final LockedException | NotReadyException e) {
                    throw new IllegalStateException(e);
                }
            }
            return result;
        });
    }

    /**
     * Creates a random scene.
     *
     * @param seed seed making the scene repeatable.
     * @param yUp  whether the y axis of images points up, in which case 3D points are exact.
     * @return the scene.
     */
    private static Scene createScene(final long seed, final boolean yUp) {
        final var random = new Random(seed);
        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, 0.0, 0.0, 0.0);
        final var rotation = new Quaternion(uniform(random, MAX_ANGLE), uniform(random, MAX_ANGLE),
                uniform(random, MAX_ANGLE));
        final var offset = rotation.inverseAndReturnNew().rotate(new InhomogeneousPoint3D(0.0, 0.0, DISTANCE));
        final var center = new InhomogeneousPoint3D(-offset.getInhomX(), -offset.getInhomY(), -offset.getInhomZ());
        final var camera = new PinholeCamera(intrinsic, rotation, center);
        final var noise3D = yUp ? 0.0 : NOISE_3D;
        final var sign = yUp ? -1.0 : 1.0;

        final var points3D = new ArrayList<Point3D>(N_POINTS);
        final var points2D = new ArrayList<Point2D>(N_POINTS);
        final var qualityScores = new double[N_POINTS];
        for (var i = 0; i < N_POINTS; i++) {
            final var x = uniform(random, HALF_SIDE);
            final var y = uniform(random, HALF_SIDE);
            final var z = uniform(random, HALF_SIDE);
            final var projected = camera.project(new InhomogeneousPoint3D(x, y, z));
            final var outlier = random.nextDouble() < OUTLIER_RATIO;
            final var u = projected.getInhomX() + NOISE_2D * random.nextGaussian()
                    + (outlier ? OUTLIER_ERROR * random.nextGaussian() : 0.0);
            final var v = projected.getInhomY() + NOISE_2D * random.nextGaussian()
                    + (outlier ? OUTLIER_ERROR * random.nextGaussian() : 0.0);
            points2D.add(new InhomogeneousPoint2D(u, sign * v));
            points3D.add(new InhomogeneousPoint3D(x + noise3D * random.nextGaussian(),
                    y + noise3D * random.nextGaussian(), z + noise3D * random.nextGaussian()));
            qualityScores[i] = outlier ? OUTLIER_SCORE : INLIER_SCORE;
        }

        return new Scene(intrinsic, center, points3D, points2D, qualityScores);
    }

    /**
     * Creates a random value within a symmetric range.
     *
     * @param random source of random values.
     * @param max    maximum absolute value.
     * @return the value.
     */
    private static double uniform(final Random random, final double max) {
        return 2.0 * max * random.nextDouble() - max;
    }

    /**
     * Creates and configures an estimator for a scene.
     *
     * @param algorithm algorithm to be used.
     * @param method    robust method to be used.
     * @param scene     scene to be estimated.
     * @return the estimator.
     */
    private static PointCorrespondencePinholeCameraRobustEstimator create(
            final Algorithm algorithm, final RobustEstimatorMethod method, final Scene scene) {
        // UPnP factory receives skewness and principal point, which are all zero in these scenes
        final var estimator = switch (algorithm) {
            case EPNP -> PointCorrespondencePinholeCameraRobustEstimator.create(
                    scene.intrinsic(), scene.points3D(), scene.points2D(), scene.qualityScores(), method);
            case UPNP -> PointCorrespondencePinholeCameraRobustEstimator.create(
                    0.0, 0.0, 0.0, scene.points3D(), scene.points2D(), scene.qualityScores(), method);
            case DLT -> PointCorrespondencePinholeCameraRobustEstimator.create(
                    scene.points3D(), scene.points2D(), scene.qualityScores(), method);
        };

        // LMedS based methods call their threshold "stop threshold"
        final var setter = method == RobustEstimatorMethod.LMEDS || method == RobustEstimatorMethod.PROMEDS
                ? "setStopThreshold" : "setThreshold";
        try {
            estimator.getClass().getMethod(setter, double.class).invoke(estimator, THRESHOLD);
            estimator.setSeed(ESTIMATOR_SEED);
            estimator.setMaxIterations(MAX_ITERATIONS);
        } catch (final ReflectiveOperationException | LockedException e) {
            throw new IllegalStateException(e);
        }
        return estimator;
    }

    /**
     * Indicates whether a point is in front of a camera, without modifying the point.
     *
     * @param camera camera.
     * @param point  point.
     * @return true if point is in front of the camera.
     */
    private static boolean isInFront(final PinholeCamera camera, final Point3D point) {
        try {
            return camera.isPointInFrontOfCamera(
                    new InhomogeneousPoint3D(point.getInhomX(), point.getInhomY(), point.getInhomZ()));
        } catch (final CameraException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Counts the cameras having more than half of the 3D points of their scene behind them.
     *
     * @param outcomes results of estimations.
     * @return number of such cameras.
     */
    private static long countWithMostPointsBehind(final List<Outcome> outcomes) {
        return outcomes.stream().filter(outcome -> 2 * outcome.scene().points3D().stream()
                .filter(point -> !isInFront(outcome.camera(), point)).count()
                > outcome.scene().points3D().size()).count();
    }

    /**
     * Computes the distance between the estimated and the true camera center.
     *
     * @param outcome result of an estimation.
     * @return the distance.
     * @throws CameraException       if camera cannot be decomposed.
     * @throws NotAvailableException if camera center is not available.
     * @throws AlgebraException      if there are numerical instabilities.
     */
    private static double centerError(final Outcome outcome)
            throws CameraException, NotAvailableException, AlgebraException {
        final var camera = outcome.camera();
        camera.decompose();
        return camera.getCameraCenter().distanceTo(outcome.scene().center());
    }

    /**
     * Algorithm used by robust estimators to estimate cameras from subsets of samples.
     */
    private enum Algorithm {
        EPNP, UPNP, DLT
    }

    /**
     * A random scene.
     *
     * @param intrinsic     intrinsic parameters of the true camera.
     * @param center        center of the true camera.
     * @param points3D      3D points.
     * @param points2D      matched 2D points.
     * @param qualityScores quality scores of the matches.
     */
    private record Scene(
            PinholeCameraIntrinsicParameters intrinsic, Point3D center, List<Point3D> points3D,
            List<Point2D> points2D, double[] qualityScores) {
    }

    /**
     * Result of an estimation.
     *
     * @param scene       estimated scene.
     * @param camera      estimated camera.
     * @param inliersData inliers of the estimated camera.
     */
    private record Outcome(Scene scene, PinholeCamera camera, InliersData inliersData) {
    }
}
