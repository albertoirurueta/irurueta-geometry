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

import com.irurueta.geometry.Plane;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for the {@code create} factory methods and constants of
 * {@link PlaneCorrespondenceMetricTransformation3DRobustEstimator}.
 */
class PlaneCorrespondenceMetricTransformation3DRobustEstimatorTest
        implements PlaneCorrespondenceMetricTransformation3DRobustEstimatorListener {

    /**
     * Minimum number of plane correspondences required for estimation.
     */
    private static final int MINIMUM_SIZE = PlaneCorrespondenceMetricTransformation3DRobustEstimator.MINIMUM_SIZE;

    /**
     * Expected minimum number of plane correspondences.
     */
    private static final int EXPECTED_MINIMUM_SIZE = 4;

    /**
     * Expected default progress delta.
     */
    private static final float EXPECTED_DEFAULT_PROGRESS_DELTA = 0.05f;

    /**
     * Expected default confidence.
     */
    private static final double EXPECTED_DEFAULT_CONFIDENCE = 0.99;

    /**
     * Expected default maximum number of iterations.
     */
    private static final int EXPECTED_DEFAULT_MAX_ITERATIONS = 5000;

    /**
     * Called when estimation starts. Not used in these tests.
     *
     * @param estimator reference to robust estimator.
     */
    @Override
    public void onEstimateStart(final PlaneCorrespondenceMetricTransformation3DRobustEstimator estimator) {
        // not used
    }

    /**
     * Called when estimation ends. Not used in these tests.
     *
     * @param estimator reference to robust estimator.
     */
    @Override
    public void onEstimateEnd(final PlaneCorrespondenceMetricTransformation3DRobustEstimator estimator) {
        // not used
    }

    /**
     * Called when estimation iterates. Not used in these tests.
     *
     * @param estimator reference to robust estimator.
     * @param iteration current iteration.
     */
    @Override
    public void onEstimateNextIteration(final PlaneCorrespondenceMetricTransformation3DRobustEstimator estimator,
                                        final int iteration) {
        // not used
    }

    /**
     * Called when estimation progress changes. Not used in these tests.
     *
     * @param estimator reference to robust estimator.
     * @param progress  estimation progress.
     */
    @Override
    public void onEstimateProgressChange(final PlaneCorrespondenceMetricTransformation3DRobustEstimator estimator,
                                         final float progress) {
        // not used
    }

    /**
     * Checks values of public constants.
     */
    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(EXPECTED_MINIMUM_SIZE, PlaneCorrespondenceMetricTransformation3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(PlaneCorrespondenceMetricTransformation3DEstimator.MINIMUM_SIZE,
                PlaneCorrespondenceMetricTransformation3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(EXPECTED_DEFAULT_PROGRESS_DELTA,
                PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.0f, PlaneCorrespondenceMetricTransformation3DRobustEstimator.MIN_PROGRESS_DELTA, 0.0f);
        assertEquals(1.0f, PlaneCorrespondenceMetricTransformation3DRobustEstimator.MAX_PROGRESS_DELTA, 0.0f);
        assertEquals(EXPECTED_DEFAULT_CONFIDENCE,
                PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(EXPECTED_DEFAULT_MAX_ITERATIONS,
                PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(0.0, PlaneCorrespondenceMetricTransformation3DRobustEstimator.MIN_CONFIDENCE, 0.0);
        assertEquals(1.0, PlaneCorrespondenceMetricTransformation3DRobustEstimator.MAX_CONFIDENCE, 0.0);
        assertEquals(1, PlaneCorrespondenceMetricTransformation3DRobustEstimator.MIN_ITERATIONS);
        assertTrue(PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_KEEP_COVARIANCE);
        assertEquals(RobustEstimatorMethod.PROMEDS,
                PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_ROBUST_METHOD);
    }

    /**
     * Checks that factory methods with a robust method create an estimator of
     * the expected type, keeping provided listener, planes and quality scores
     * (quality scores only for methods supporting them).
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenMethodIsProvided_returnsEstimatorOfExpectedType(final RobustEstimatorMethod method) {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();
        final var qualityScores = new double[MINIMUM_SIZE];

        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(method), method,
                null, null, null, null);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(inputPlanes, outputPlanes,
                method), method, null, inputPlanes, outputPlanes, null);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, method), method,
                this, null, null, null);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, inputPlanes,
                outputPlanes, method), method, this, inputPlanes, outputPlanes, null);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(qualityScores, method),
                method, null, null, null, qualityScores);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(inputPlanes, outputPlanes,
                qualityScores, method), method, null, inputPlanes, outputPlanes, qualityScores);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, qualityScores,
                method), method, this, null, null, qualityScores);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, inputPlanes,
                outputPlanes, qualityScores, method), method, this, inputPlanes, outputPlanes, qualityScores);
    }

    /**
     * Checks that factory methods without a robust method create a PROMedS
     * estimator keeping provided listener, planes and quality scores.
     */
    @Test
    void create_whenMethodIsNotProvided_returnsPROMedSEstimator() {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();
        final var qualityScores = new double[MINIMUM_SIZE];
        final var method = PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_ROBUST_METHOD;

        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(), method,
                null, null, null, null);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(inputPlanes, outputPlanes),
                method, null, inputPlanes, outputPlanes, null);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this), method,
                this, null, null, null);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, inputPlanes,
                outputPlanes), method, this, inputPlanes, outputPlanes, null);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(qualityScores), method,
                null, null, null, qualityScores);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(inputPlanes, outputPlanes,
                qualityScores), method, null, inputPlanes, outputPlanes, qualityScores);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, qualityScores),
                method, this, null, null, qualityScores);
        assertEstimator(PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, inputPlanes,
                outputPlanes, qualityScores), method, this, inputPlanes, outputPlanes, qualityScores);
    }

    /**
     * Checks that factory methods reject lists of planes that are too small or
     * have different sizes.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenPlanesAreInvalid_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var planes = createPlanes();
        final var emptyPlanes = new ArrayList<Plane>();
        final var qualityScores = new double[MINIMUM_SIZE];

        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(emptyPlanes, emptyPlanes,
                        method));
        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, planes, emptyPlanes,
                        method));
        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(planes, emptyPlanes,
                        qualityScores, method));
        assertThrows(IllegalArgumentException.class,
                () -> PlaneCorrespondenceMetricTransformation3DRobustEstimator.create(this, emptyPlanes,
                        emptyPlanes, qualityScores, method));
    }

    /**
     * Asserts that provided estimator has the expected type, method, listener,
     * planes and quality scores, and that its settings have default values.
     *
     * @param estimator     estimator to be checked.
     * @param method        expected robust method.
     * @param listener      expected listener.
     * @param inputPlanes   expected input planes.
     * @param outputPlanes  expected output planes.
     * @param qualityScores quality scores provided to the factory method.
     */
    private static void assertEstimator(
            final PlaneCorrespondenceMetricTransformation3DRobustEstimator estimator,
            final RobustEstimatorMethod method,
            final PlaneCorrespondenceMetricTransformation3DRobustEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes, final double[] qualityScores) {
        assertEquals(method, estimator.getMethod());
        assertSame(expectedClass(method), estimator.getClass());
        assertSame(listener, estimator.getListener());
        assertEquals(listener != null, estimator.isListenerAvailable());
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        final var usesQualityScores = method == RobustEstimatorMethod.PROSAC
                || method == RobustEstimatorMethod.PROMEDS;
        assertSame(usesQualityScores ? qualityScores : null, estimator.getQualityScores());
        assertEquals(PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_CONFIDENCE,
                estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_MAX_ITERATIONS,
                estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceMetricTransformation3DRobustEstimator.DEFAULT_PROGRESS_DELTA,
                estimator.getProgressDelta(), 0.0f);
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertNull(estimator.getCovariance());
    }

    /**
     * Returns expected estimator class for provided robust method.
     *
     * @param method robust estimator method.
     * @return expected estimator class.
     */
    private static Class<?> expectedClass(final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> LMedSPlaneCorrespondenceMetricTransformation3DRobustEstimator.class;
            case MSAC -> MSACPlaneCorrespondenceMetricTransformation3DRobustEstimator.class;
            case PROSAC -> PROSACPlaneCorrespondenceMetricTransformation3DRobustEstimator.class;
            case PROMEDS -> PROMedSPlaneCorrespondenceMetricTransformation3DRobustEstimator.class;
            default -> RANSACPlaneCorrespondenceMetricTransformation3DRobustEstimator.class;
        };
    }

    /**
     * Creates a list containing the minimum number of default planes.
     *
     * @return list of planes.
     */
    private static List<Plane> createPlanes() {
        final var result = new ArrayList<Plane>();
        for (var i = 0; i < MINIMUM_SIZE; i++) {
            result.add(new Plane());
        }
        return result;
    }
}
