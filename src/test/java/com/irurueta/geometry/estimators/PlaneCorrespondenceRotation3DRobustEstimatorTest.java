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

import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link PlaneCorrespondenceRotation3DRobustEstimator}:
 * {@code create(...)} factory methods, algebraic residual and refinement
 * fallback.
 * The test class implements the estimator listener so that it can be provided
 * to factory methods (as other tests of this project do, since no mocking
 * library is available); listener methods are never expected to be called.
 */
class PlaneCorrespondenceRotation3DRobustEstimatorTest
        implements Rotation3DRobustEstimatorListener {

    /**
     * Rotation angle, in radians, of the rotation used to check
     * refinement fallback.
     */
    private static final double THETA = 0.3;

    /**
     * Called when estimation starts. Not expected to be called.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateStart(final Rotation3DRobustEstimator estimator) {
        fail("No estimation is expected");
    }

    /**
     * Called when estimation ends. Not expected to be called.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final Rotation3DRobustEstimator estimator) {
        fail("No estimation is expected");
    }

    /**
     * Called when estimation iterates. Not expected to be called.
     *
     * @param estimator estimator raising the event.
     * @param iteration current iteration.
     */
    @Override
    public void onEstimateNextIteration(
            final Rotation3DRobustEstimator estimator, final int iteration) {
        fail("No estimation is expected");
    }

    /**
     * Called when estimation progress changes. Not expected to be called.
     *
     * @param estimator estimator raising the event.
     * @param progress  estimation progress.
     */
    @Override
    public void onEstimateProgressChange(
            final Rotation3DRobustEstimator estimator, final float progress) {
        fail("No estimation is expected");
    }

    /**
     * Checks that minimum size and default robust method have their expected
     * values.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE,
                PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(RobustEstimatorMethod.PROMEDS,
                PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_ROBUST_METHOD);
    }

    /**
     * Checks that factory method with a robust method creates an estimator of
     * the expected type without planes nor listener.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(method);

        assertEstimator(estimator, method, false, false, false);
    }

    /**
     * Checks that factory method with planes and a robust method creates an
     * estimator of the expected type having provided planes.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenPlanesAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();

        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(inputPlanes,
                outputPlanes, method);

        assertEstimator(estimator, method, false, true, false);
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
    }

    /**
     * Checks that factory method with listener and a robust method creates an
     * estimator of the expected type having provided listener.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenListenerAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(this, method);

        assertEstimator(estimator, method, true, false, false);
    }

    /**
     * Checks that factory method with listener, planes and a robust method
     * creates an estimator of the expected type having provided listener and
     * planes.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenListenerPlanesAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();

        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(this, inputPlanes,
                outputPlanes, method);

        assertEstimator(estimator, method, true, true, false);
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
    }

    /**
     * Checks that factory method with quality scores and a robust method
     * creates an estimator of the expected type, keeping quality scores only
     * for methods using them.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenQualityScoresAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var qualityScores = createQualityScores();

        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(qualityScores,
                method);

        assertEstimator(estimator, method, false, false, true);
        assertQualityScores(estimator, method, qualityScores);
    }

    /**
     * Checks that factory method with planes, quality scores and a robust
     * method creates an estimator of the expected type having provided data.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenPlanesQualityScoresAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();
        final var qualityScores = createQualityScores();

        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(inputPlanes,
                outputPlanes, qualityScores, method);

        assertEstimator(estimator, method, false, true, true);
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertQualityScores(estimator, method, qualityScores);
    }

    /**
     * Checks that factory method with listener, quality scores and a robust
     * method creates an estimator of the expected type having provided data.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenListenerQualityScoresAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var qualityScores = createQualityScores();

        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(this, qualityScores,
                method);

        assertEstimator(estimator, method, true, false, true);
        assertQualityScores(estimator, method, qualityScores);
    }

    /**
     * Checks that factory method with listener, planes, quality scores and a
     * robust method creates an estimator of the expected type having provided
     * data.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenListenerPlanesQualityScoresAndMethod_returnsExpectedEstimator(
            final RobustEstimatorMethod method) {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();
        final var qualityScores = createQualityScores();

        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(this, inputPlanes,
                outputPlanes, qualityScores, method);

        assertEstimator(estimator, method, true, true, true);
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertQualityScores(estimator, method, qualityScores);
    }

    /**
     * Checks that factory methods without robust method create an estimator
     * using the default method (PROMedS) and having provided data.
     */
    @Test
    void create_whenNoMethod_returnsDefaultMethodEstimator() {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();
        final var qualityScores = createQualityScores();
        final var defaultMethod = PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_ROBUST_METHOD;

        assertEstimator(PlaneCorrespondenceRotation3DRobustEstimator.create(), defaultMethod,
                false, false, false);
        assertEstimator(PlaneCorrespondenceRotation3DRobustEstimator.create(inputPlanes, outputPlanes),
                defaultMethod, false, true, false);
        assertEstimator(PlaneCorrespondenceRotation3DRobustEstimator.create(this), defaultMethod,
                true, false, false);
        assertEstimator(PlaneCorrespondenceRotation3DRobustEstimator.create(this, inputPlanes,
                outputPlanes), defaultMethod, true, true, false);
        assertEstimator(PlaneCorrespondenceRotation3DRobustEstimator.create(qualityScores),
                defaultMethod, false, false, true);
        assertEstimator(PlaneCorrespondenceRotation3DRobustEstimator.create(inputPlanes, outputPlanes,
                qualityScores), defaultMethod, false, true, true);
        assertEstimator(PlaneCorrespondenceRotation3DRobustEstimator.create(this, qualityScores),
                defaultMethod, true, false, true);
        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(this, inputPlanes,
                outputPlanes, qualityScores);
        assertEstimator(estimator, defaultMethod, true, true, true);
        assertSame(qualityScores, estimator.getQualityScores());
    }

    /**
     * Checks that factory methods with invalid planes throw an
     * IllegalArgumentException.
     */
    @Test
    void create_whenInvalidPlanes_throwsIllegalArgumentException() {
        final var planes = createPlanes();
        final var emptyPlanes = new ArrayList<Plane>();
        final var qualityScores = createQualityScores();

        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceRotation3DRobustEstimator.create(emptyPlanes, emptyPlanes));
        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceRotation3DRobustEstimator.create(planes, emptyPlanes));
        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceRotation3DRobustEstimator.create(this, planes, emptyPlanes));
        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceRotation3DRobustEstimator.create(planes, emptyPlanes,
                        qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceRotation3DRobustEstimator.create(this, planes, emptyPlanes,
                        qualityScores));
    }

    /**
     * Checks that refinement is not attempted when it is disabled, so that
     * provided rotation is returned.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void attemptRefine_whenRefinementDisabled_returnsProvidedRotation() throws LockedException {
        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(createPlanes(),
                createPlanes(), RobustEstimatorMethod.RANSAC);
        estimator.setResultRefined(false);
        final var rotation = createRotation();

        final var result = estimator.attemptRefine(rotation);

        assertSame(rotation, result);
        assertNull(estimator.getCovariance());
    }

    /**
     * Checks that when refinement fails (no inliers data is available because
     * no estimation was made), provided rotation is returned and no
     * exception escapes.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void attemptRefine_whenRefinementFails_returnsProvidedRotation() throws LockedException {
        final var estimator = PlaneCorrespondenceRotation3DRobustEstimator.create(createPlanes(),
                createPlanes(), RobustEstimatorMethod.RANSAC);
        estimator.setResultRefined(true);
        estimator.setCovarianceKept(true);
        final var rotation = createRotation();

        final var result = estimator.attemptRefine(rotation);

        assertSame(rotation, result);
        assertNull(estimator.getCovariance());
    }

    /**
     * Asserts that provided estimator has expected type and state.
     *
     * @param estimator   estimator to be checked.
     * @param method      expected robust method.
     * @param hasListener true if estimator is expected to have this listener.
     * @param hasPlanes    true if estimator is expected to have planes.
     * @param hasScores   true if quality scores were provided to the factory.
     */
    private void assertEstimator(
            final PlaneCorrespondenceRotation3DRobustEstimator estimator,
            final RobustEstimatorMethod method, final boolean hasListener, final boolean hasPlanes,
            final boolean hasScores) {
        final var expectedClass = switch (method) {
            case LMEDS -> LMedSPlaneCorrespondenceRotation3DRobustEstimator.class;
            case MSAC -> MSACPlaneCorrespondenceRotation3DRobustEstimator.class;
            case PROSAC -> PROSACPlaneCorrespondenceRotation3DRobustEstimator.class;
            case PROMEDS -> PROMedSPlaneCorrespondenceRotation3DRobustEstimator.class;
            default -> RANSACPlaneCorrespondenceRotation3DRobustEstimator.class;
        };
        final var expectedMethod = method == RobustEstimatorMethod.LMEDS || method == RobustEstimatorMethod.MSAC
                || method == RobustEstimatorMethod.PROSAC || method == RobustEstimatorMethod.PROMEDS
                ? method : RobustEstimatorMethod.RANSAC;

        assertInstanceOf(expectedClass, estimator);
        assertEquals(expectedMethod, estimator.getMethod());
        if (hasListener) {
            assertSame(this, estimator.getListener());
        } else {
            assertNull(estimator.getListener());
        }
        if (!hasPlanes) {
            assertNull(estimator.getInputPlanes());
            assertNull(estimator.getOutputPlanes());
        }
        final var usesScores = expectedMethod == RobustEstimatorMethod.PROSAC
                || expectedMethod == RobustEstimatorMethod.PROMEDS;
        assertEquals(hasPlanes && (!usesScores || hasScores), estimator.isReady());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE,
                estimator.getMinimumPlanes());
    }

    /**
     * Asserts that provided estimator keeps quality scores only if its method
     * uses them.
     *
     * @param estimator     estimator to be checked.
     * @param method        robust method provided to the factory.
     * @param qualityScores quality scores provided to the factory.
     */
    private static void assertQualityScores(
            final PlaneCorrespondenceRotation3DRobustEstimator estimator,
            final RobustEstimatorMethod method, final double[] qualityScores) {
        if (method == RobustEstimatorMethod.PROSAC || method == RobustEstimatorMethod.PROMEDS) {
            assertSame(qualityScores, estimator.getQualityScores());
        } else {
            assertNull(estimator.getQualityScores());
        }
    }

    /**
     * Creates a list containing the minimum number of (empty) planes.
     *
     * @return list of planes.
     */
    private static List<Plane> createPlanes() {
        final var planes = new ArrayList<Plane>();
        for (var i = 0; i < PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE; i++) {
            planes.add(new Plane());
        }
        return planes;
    }

    /**
     * Creates quality scores for the minimum number of planes.
     *
     * @return quality scores.
     */
    private static double[] createQualityScores() {
        return new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];
    }

    /**
     * Creates a rotation.
     *
     * @return a rotation.
     */
    private static Rotation3D createRotation() {
        return new MatrixRotation3D(0.0, 0.0, 1.0, THETA);
    }
}
