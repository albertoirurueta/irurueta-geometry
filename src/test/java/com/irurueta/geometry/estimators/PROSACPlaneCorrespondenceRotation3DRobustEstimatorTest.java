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
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link PROSACPlaneCorrespondenceRotation3DRobustEstimator}.
 * Randomized tests use a fixed seed, so that results are reproducible.
 * Inliers are exact plane correspondences (their residual is at round-off
 * level), whereas outliers are built explicitly far away from the true output
 * planes (their residual is checked to be at least {@link #MIN_OUTLIER_RESIDUAL},
 * i.e. three orders of magnitude above the default threshold), so that inliers
 * and outliers can never be confused and tests are not flaky.
 * The test class implements the estimator listener to count notified events
 * and check that the estimator is locked while estimating (as other tests of
 * this project do, since no mocking library is available).
 */
class PROSACPlaneCorrespondenceRotation3DRobustEstimatorTest implements Rotation3DRobustEstimatorListener {

    /**
     * Seed for the random generator used in randomized tests.
     */
    /**
     * Checks that every setter and the estimation method throw a
     * LockedException while provided estimator is estimating.
     *
     * @param estimator estimator being checked.
     */
    private static final long SEED = 7405L;

    /**
     * Seed provided to estimators to obtain reproducible results.
     */
    private static final long ROBUST_SEED = 1234L;

    // seed of the random generator used to create deterministic data
    private static final long DATA_SEED = 4321L;

    // number of different seeds tried to check that the seed reaches the sampler
    private static final int SEED_VARIATIONS = 5;

    /**
     * Number of times randomized estimations are repeated.
     */
    private static final int TIMES = 10;

    /**
     * Number of plane correspondences used in randomized estimations.
     */
    private static final int NUM_PLANES = 100;

    /**
     * Percentage of outliers in randomized estimations.
     */
    private static final int PERCENTAGE_OUTLIER = 20;

    /**
     * Total percentage.
     */
    private static final int PERCENT = 100;

    /**
     * Minimum absolute offset of random planes, so that their sign can be determined.
     */
    private static final double MIN_OFFSET = 0.5;

    /**
     * Maximum absolute offset of random planes.
     */
    private static final double MAX_OFFSET = 5.0;

    /**
     * Maximum absolute offset of outlier planes.
     */
    private static final double MAX_OUTLIER_OFFSET = 1.0;

    /**
     * Minimum residual that every generated outlier has respect to the true
     * rotation. It is three orders of magnitude larger than the default
     * threshold (1e-6), so outliers are never accepted as inliers.
     */
    private static final double MIN_OUTLIER_RESIDUAL = 1e-3;

    /**
     * Absolute error allowed for the estimated rotation matrix.
     */
    private static final double ERROR = 1e-6;

    /**
     * Valid threshold to be set.
     */
    private static final double VALID_THRESHOLD = 0.5;

    /**
     * Valid progress delta to be set.
     */
    private static final float VALID_PROGRESS_DELTA = 0.5f;

    /**
     * Valid confidence to be set.
     */
    private static final double VALID_CONFIDENCE = 0.5;

    /**
     * Valid maximum number of iterations to be set.
     */
    private static final int VALID_MAX_ITERATIONS = 10;

    /**
     * Number of events notified to the listener when estimation starts.
     */
    private int estimateStart;

    /**
     * Number of events notified to the listener when estimation ends.
     */
    private int estimateEnd;

    /**
     * Number of events notified to the listener when estimation iterates.
     */
    private int estimateNextIteration;

    /**
     * Number of events notified to the listener when estimation progress
     * changes.
     */
    private int estimateProgressChange;

    /**
     * Counts estimation start events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateStart(final Rotation3DRobustEstimator estimator) {
        estimateStart++;
        checkLocked((PROSACPlaneCorrespondenceRotation3DRobustEstimator) estimator);
    }

    /**
     * Counts estimation end events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final Rotation3DRobustEstimator estimator) {
        estimateEnd++;
        checkLocked((PROSACPlaneCorrespondenceRotation3DRobustEstimator) estimator);
    }

    /**
     * Counts estimation iteration events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     * @param iteration current iteration.
     */
    @Override
    public void onEstimateNextIteration(final Rotation3DRobustEstimator estimator, final int iteration) {
        estimateNextIteration++;
        checkLocked((PROSACPlaneCorrespondenceRotation3DRobustEstimator) estimator);
    }

    /**
     * Counts estimation progress events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     * @param progress  estimation progress.
     */
    @Override
    public void onEstimateProgressChange(final Rotation3DRobustEstimator estimator, final float progress) {
        estimateProgressChange++;
        checkLocked((PROSACPlaneCorrespondenceRotation3DRobustEstimator) estimator);
    }

    /**
     * Checks that constants have their expected values.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(2, PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(PlaneCorrespondenceRotation3DEstimator.MINIMUM_SIZE, PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(0.05f, PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.0f, PlaneCorrespondenceRotation3DRobustEstimator.MIN_PROGRESS_DELTA, 0.0f);
        assertEquals(1.0f, PlaneCorrespondenceRotation3DRobustEstimator.MAX_PROGRESS_DELTA, 0.0f);
        assertEquals(0.99, PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(5000, PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(0.0, PlaneCorrespondenceRotation3DRobustEstimator.MIN_CONFIDENCE, 0.0);
        assertEquals(1.0, PlaneCorrespondenceRotation3DRobustEstimator.MAX_CONFIDENCE, 0.0);
        assertEquals(1, PlaneCorrespondenceRotation3DRobustEstimator.MIN_ITERATIONS);
        assertTrue(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_KEEP_COVARIANCE);
        assertEquals(RobustEstimatorMethod.PROMEDS, PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_ROBUST_METHOD);
        assertEquals(1e-6, PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, PROSACPlaneCorrespondenceRotation3DRobustEstimator.MIN_THRESHOLD, 0.0);
        assertFalse(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS);
        assertFalse(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS);
    }

    /**
     * Checks that constructor with no arguments creates an estimator where default values are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenNoArguments_setsExpectedValues() {

        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        assertEquals(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPlanes());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with planes creates an estimator where planes are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenPlanes_setsExpectedValues() {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();

        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);

        assertEquals(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPlanes());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listener creates an estimator where listener is set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListener_setsExpectedValues() {

        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this);

        assertEquals(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPlanes());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerAndPlanes creates an estimator where listener and planes are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerAndPlanes_setsExpectedValues() {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();

        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, inputPlanes, outputPlanes);

        assertEquals(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPlanes());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with qualityScores creates an estimator where quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenQualityScores_setsExpectedValues() {
        final var qualityScores = new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(qualityScores);

        assertEquals(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertSame(qualityScores, estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPlanes());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with planesAndQualityScores creates an estimator where planes and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenPlanesAndQualityScores_setsExpectedValues() {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();
        final var qualityScores = new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes, qualityScores);

        assertEquals(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPlanes());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerAndQualityScores creates an estimator where listener and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerAndQualityScores_setsExpectedValues() {
        final var qualityScores = new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, qualityScores);

        assertEquals(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertSame(qualityScores, estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPlanes());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerPlanesAndQualityScores creates an estimator where listener, planes and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerPlanesAndQualityScores_setsExpectedValues() {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();
        final var qualityScores = new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, inputPlanes, outputPlanes, qualityScores);

        assertEquals(PROSACPlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPlanes());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructors with lists of planes having different sizes or
     * less than the minimum number of planes throw an IllegalArgumentException.
     */
    @Test
    void constructor_whenInvalidPlanes_throwsIllegalArgumentException() {
        final var planes = createPlanes();
        final var emptyPlanes = new ArrayList<Plane>();

        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(emptyPlanes, emptyPlanes));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(planes, emptyPlanes));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, emptyPlanes, emptyPlanes));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, planes, emptyPlanes));
        final var qualityScores = new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];
        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(emptyPlanes, emptyPlanes, qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(planes, emptyPlanes, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, emptyPlanes, emptyPlanes, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, planes, emptyPlanes, qualityScores));
    }

    /**
     * Checks that constructors with quality scores shorter than the minimum
     * size throw an IllegalArgumentException.
     */
    @Test
    void constructor_whenQualityScoresTooShort_throwsIllegalArgumentException() {
        final var planes = createPlanes();
        final var shortScores = new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE - 1];

        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(planes, planes, shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPlaneCorrespondenceRotation3DRobustEstimator(this, planes, planes, shortScores));
    }

    /**
     * Checks that a valid threshold is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setThreshold(VALID_THRESHOLD);

        assertEquals(VALID_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that setting a non-positive threshold throws an
     * IllegalArgumentException.
     */
    @Test
    void setThreshold_whenNotPositive_throwsIllegalArgumentException() {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    /**
     * Checks that listener is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setListener_whenValid_updatesListener() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks that a valid progress delta is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setProgressDelta(VALID_PROGRESS_DELTA);

        assertEquals(VALID_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
    }

    /**
     * Checks that a progress delta out of range throws an
     * IllegalArgumentException.
     */
    @Test
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /**
     * Checks that a valid confidence is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setConfidence(VALID_CONFIDENCE);

        assertEquals(VALID_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that a confidence out of range throws an
     * IllegalArgumentException.
     */
    @Test
    void setConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /**
     * Checks that a valid maximum number of iterations is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setMaxIterations(VALID_MAX_ITERATIONS);

        assertEquals(VALID_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that a maximum number of iterations smaller than the minimum
     * throws an IllegalArgumentException.
     */
    @Test
    void setMaxIterations_whenLessThanMinimum_throwsIllegalArgumentException() {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks that valid lists of planes are stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setPlanes_whenValid_updatesPlanes() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();

        estimator.setPlanes(inputPlanes, outputPlanes);

        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertEquals(false, estimator.isReady());
    }

    /**
     * Checks that lists of planes having different sizes or less than the
     * minimum number of planes throw an IllegalArgumentException.
     */
    @Test
    void setPlanes_whenInvalid_throwsIllegalArgumentException() {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();
        final var planes = createPlanes();
        final var emptyPlanes = new ArrayList<Plane>();

        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(emptyPlanes, emptyPlanes));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(planes, emptyPlanes));
    }

    /**
     * Checks that result refinement flag is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setResultRefined_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setResultRefined(false);

        assertFalse(estimator.isResultRefined());
    }

    /**
     * Checks that covariance keeping flag is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setCovarianceKept_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setCovarianceKept(true);

        assertTrue(estimator.isCovarianceKept());
    }

    /**
     * Checks that the flag to compute and keep inliers is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setComputeAndKeepInliersEnabled_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setComputeAndKeepInliersEnabled(true);

        assertTrue(estimator.isComputeAndKeepInliersEnabled());
    }

    /**
     * Checks that the flag to compute and keep residuals is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setComputeAndKeepResidualsEnabled_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        estimator.setComputeAndKeepResidualsEnabled(true);

        assertTrue(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that valid quality scores are stored and make the estimator
     * ready when planes are available.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setQualityScores_whenValid_updatesValueAndReadiness() throws LockedException {
        final var inputPlanes = createPlanes();
        final var outputPlanes = createPlanes();
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);
        final var qualityScores = new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];
        assertFalse(estimator.isReady());

        estimator.setQualityScores(qualityScores);

        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that quality scores shorter than the minimum size throw an
     * IllegalArgumentException.
     */
    @Test
    void setQualityScores_whenTooShort_throwsIllegalArgumentException() {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();
        final var shortScores = new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE - 1];

        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(shortScores));
    }

    /**
     * Checks that estimator is not ready when the number of quality scores
     * does not match the number of planes.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void isReady_whenQualityScoresSizeDiffersFromPlanes_returnsFalse() throws LockedException {
        final var inputPlanes = createPlanes();
        inputPlanes.add(new Plane());
        final var outputPlanes = createPlanes();
        outputPlanes.add(new Plane());
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator(inputPlanes, outputPlanes);

        estimator.setQualityScores(new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE]);

        assertFalse(estimator.isReady());
    }

    /**
     * Checks that estimating without input data throws a NotReadyException.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks that, without refinement, the estimated rotation matches
     * the true one despite the outliers, and that every outlier is
     * discarded and inliers and residuals are kept.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenOutliersAndNoRefinement_returnsExpectedRotationAndDiscardsOutliers() throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(false);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);

            final var result = estimator.estimate();

            assertRotation(data.rotation(), result);
            assertNull(estimator.getCovariance());
            final var inliersData = estimator.getInliersData();
            assertNotNull(inliersData);
            final var inliers = inliersData.getInliers();
            final var residuals = inliersData.getResiduals();
            for (var i = 0; i < NUM_PLANES; i++) {
                final var isOutlier = data.outliers().contains(i);
                assertEquals(!isOutlier, inliers.get(i));
                if (isOutlier) {
                    assertTrue(residuals[i] >= MIN_OUTLIER_RESIDUAL);
                } else {
                    assertTrue(residuals[i] <= estimator.getThreshold());
                }
            }
            assertEquals(NUM_PLANES - data.outliers().size(), inliersData.getNumInliers());
        }
    }

    /**
     * Checks that, with refinement and covariance kept, the estimated
     * rotation matches the true one and a covariance matrix of the
     * rotation parameters is available.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenRefinedAndCovarianceKept_returnsExpectedRotationAndCovariance() throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            final var result = estimator.estimate();

            assertRotation(data.rotation(), result);
            assertNotNull(estimator.getInliersData());
            final var covariance = estimator.getCovariance();
            assertNotNull(covariance);
            assertTrue(covariance.getRows() > 0);
            assertEquals(covariance.getRows(), covariance.getColumns());
        }
    }

    /**
     * Checks that, with refinement and without keeping covariance, the
     * estimated rotation matches the true one and no covariance is
     * available.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenRefinedAndCovarianceNotKept_returnsExpectedRotationWithoutCovariance()
            throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(false);

            final var result = estimator.estimate();

            assertRotation(data.rotation(), result);
            assertNotNull(estimator.getInliersData());
            assertNull(estimator.getCovariance());
        }
    }

    /**
     * Checks that estimation does not modify provided planes.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenCalled_doesNotModifyProvidedPlanes() throws Exception {
        final var random = new Random(SEED);
        final var data = generateData(random);
        final var inputParams = toParams(data.inputPlanes());
        final var outputParams = toParams(data.outputPlanes());
        final var estimator = createEstimator(data);

        estimator.estimate();

        assertEquals(inputParams, toParams(data.inputPlanes()));
        assertEquals(outputParams, toParams(data.outputPlanes()));
    }

    /**
     * Checks that listener is notified of estimation start and end, and that
     * the estimator is locked while estimating and unlocked afterwards.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenListenerProvided_notifiesEventsAndLocksEstimator() throws Exception {
        final var random = new Random(SEED);
        final var data = generateData(random);
        final var estimator = createEstimator(data);
        estimator.setListener(this);
        reset();

        final var result = estimator.estimate();

        assertRotation(data.rotation(), result);
        assertEquals(1, estimateStart);
        assertEquals(1, estimateEnd);
        assertTrue(estimateNextIteration > 0);
        assertTrue(estimateProgressChange >= 0);
        assertFalse(estimator.isLocked());
    }

    /**
     * Resets counters of listener events.
     */
    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceRotation3DRobustEstimator();

        // check default value
        assertNull(estimator.getSeed());

        // set new value
        estimator.setSeed(ROBUST_SEED);

        assertEquals(ROBUST_SEED, estimator.getSeed());

        // restore unseeded sampling
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    /**
     * Checks that two estimators with the same seed and data, and consecutive estimations of
     * the same estimator, return exactly the same result.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenSeeded_returnsSameResult() throws Exception {
        final var estimator1 = createEstimator(createNoisyData());
        estimator1.setComputeAndKeepInliersEnabled(true);
        estimator1.setSeed(ROBUST_SEED);
        final var estimator2 = createEstimator(createNoisyData());
        estimator2.setComputeAndKeepInliersEnabled(true);
        estimator2.setSeed(ROBUST_SEED);

        assertEquals(ROBUST_SEED, estimator1.getSeed());

        final var result1 = estimator1.estimate();
        final var inliers1 = (BitSet) estimator1.getInliersData().getInliers().clone();
        final var result2 = estimator1.estimate();
        final var inliers2 = (BitSet) estimator1.getInliersData().getInliers().clone();
        final var result3 = estimator2.estimate();
        final var inliers3 = (BitSet) estimator2.getInliersData().getInliers().clone();

        final var buffer1 = result1.asInhomogeneousMatrix().getBuffer();
        assertArrayEquals(buffer1, result2.asInhomogeneousMatrix().getBuffer(), 0.0);
        assertArrayEquals(buffer1, result3.asInhomogeneousMatrix().getBuffer(), 0.0);
        assertEquals(inliers1, inliers2);
        assertEquals(inliers1, inliers3);

        // without refinement the result depends on the sampled subsets, so a seed that is not forwarded to the
        // sampler would be detected
        final var unrefinedEstimator = createEstimator(createNoisyData());
        unrefinedEstimator.setResultRefined(false);
        unrefinedEstimator.setSeed(ROBUST_SEED);
        final var unrefinedBuffer = unrefinedEstimator.estimate().asInhomogeneousMatrix().getBuffer();

        var anyDifferent = false;
        for (var k = 1; k <= SEED_VARIATIONS; k++) {
            final var otherEstimator = createEstimator(createNoisyData());
            otherEstimator.setResultRefined(false);
            otherEstimator.setSeed(ROBUST_SEED + k);
            if (!Arrays.equals(unrefinedBuffer, otherEstimator.estimate().asInhomogeneousMatrix().getBuffer())) {
                anyDifferent = true;
                break;
            }
        }
        assertTrue(anyDifferent);
    }

    /**
     * Generates deterministic data whose inliers carry small noise and whose samples are normalized.
     *
     * @return generated data.
     */
    private static TestData createNoisyData() {
        final var data = generateData(new Random(SEED));
        final var inputs = new ArrayList<>(data.inputPlanes());
        final var outputs = new ArrayList<>(data.outputPlanes());
        perturbAndNormalize(inputs, outputs, ERROR / 10.0, new Random(DATA_SEED));
        return new TestData(data.rotation(), inputs, outputs, data.outliers());
    }

    /**
     * Adds small Gaussian noise to the output planes (so inliers are not exact and different sample subsets give
     * different solutions) and normalizes all planes, because refiners normalize samples in place and otherwise
     * consecutive estimations would see differently scaled samples.
     *
     * @param inputs  input planes.
     * @param outputs output planes.
     * @param std     standard deviation of the noise.
     * @param random  random generator used for the noise.
     */
    private static void perturbAndNormalize(final List<Plane> inputs, final List<Plane> outputs,
                                            final double std, final Random random) {
        final var noise = new GaussianRandomizer(random, 0.0, std);
        for (var i = 0; i < outputs.size(); i++) {
            final var plane = outputs.get(i);
            outputs.set(i, new Plane(plane.getA() + noise.nextDouble(), plane.getB() + noise.nextDouble(),
                    plane.getC() + noise.nextDouble(), plane.getD() + noise.nextDouble()));
        }
        for (final var plane : inputs) {
            plane.normalize();
        }
        for (final var plane : outputs) {
            plane.normalize();
        }
    }

    private void reset() {
        estimateStart = 0;
        estimateEnd = 0;
        estimateNextIteration = 0;
        estimateProgressChange = 0;
    }

    /**
     * Checks that the seed is null by default, can be set and can be restored to null.
     *
     * @throws LockedException if estimator is locked.
     */
    private void checkLocked(final PROSACPlaneCorrespondenceRotation3DRobustEstimator estimator) {
        assertTrue(estimator.isLocked());
        final var planes = createPlanes();
        assertThrows(LockedException.class, () -> estimator.setThreshold(VALID_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(VALID_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setConfidence(VALID_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(VALID_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setPlanes(planes, planes));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(true));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepInliersEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepResidualsEnabled(true));
        assertThrows(LockedException.class,
                () -> estimator.setQualityScores(new double[PlaneCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE]));
        assertThrows(LockedException.class, estimator::estimate);
    }

    /**
     * Creates an estimator for provided data.
     *
     * @param data data to estimate a rotation from.
     * @return estimator ready to start the estimation.
     */
    private static PROSACPlaneCorrespondenceRotation3DRobustEstimator createEstimator(final TestData data) {
        final var qualityScores = new double[NUM_PLANES];
        for (var i = 0; i < NUM_PLANES; i++) {
            // quality scores are unrelated to inliers/outliers, so that
            // estimation must rely on residuals to discard outliers
            qualityScores[i] = 1.0 + (i % PERCENTAGE_OUTLIER);
        }
        return new PROSACPlaneCorrespondenceRotation3DRobustEstimator(data.inputPlanes(), data.outputPlanes(), qualityScores);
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
     * Generates a random rotation and random plane correspondences,
     * {@link #PERCENTAGE_OUTLIER} percent of them being outliers.
     *
     * @param random random generator.
     * @return generated data.
     */
    private static TestData generateData(final Random random) {
        return generateData(random, false);
    }

    /**
     * Generates a random rotation and random plane correspondences,
     * {@link #PERCENTAGE_OUTLIER} percent of them being outliers.
     *
     * @param random        random generator.
     * @param throughOrigin true to generate planes passing through the origin (zero offset), false to
     *                      generate planes having a non-negligible offset.
     * @return generated data.
     */
    private static TestData generateData(final Random random, final boolean throughOrigin) {
        final var axis = randomUnitVector(random);
        final var rotation = new MatrixRotation3D(axis[0], axis[1], axis[2], uniform(random, -Math.PI, Math.PI));

        final var inputPlanes = new ArrayList<Plane>(NUM_PLANES);
        final var outputPlanes = new ArrayList<Plane>(NUM_PLANES);
        final var outliers = new HashSet<Integer>();
        for (var i = 0; i < NUM_PLANES; i++) {
            final var normal = randomUnitVector(random);
            final var offset = throughOrigin ? 0.0
                    : (random.nextBoolean() ? 1.0 : -1.0) * uniform(random, MIN_OFFSET, MAX_OFFSET);
            final var inputPlane = new Plane(normal[0], normal[1], normal[2], offset);
            final var expectedOutputPlane = new Plane();
            // a copy is rotated, since rotation normalizes input plane
            rotation.rotate(new Plane(inputPlane.getA(), inputPlane.getB(), inputPlane.getC(), inputPlane.getD()),
                    expectedOutputPlane);

            inputPlanes.add(inputPlane);
            if (random.nextInt(PERCENT) < PERCENTAGE_OUTLIER) {
                outputPlanes.add(createOutlier(random, expectedOutputPlane));
                outliers.add(i);
            } else {
                outputPlanes.add(expectedOutputPlane);
            }
        }

        return new TestData(rotation, inputPlanes, outputPlanes, outliers);
    }

    /**
     * Creates an outlier plane with a random normal and offset, which is regenerated until its residual
     * respect to provided expected plane is at least {@link #MIN_OUTLIER_RESIDUAL}.
     *
     * @param random        random generator.
     * @param expectedPlane true output plane.
     * @return outlier plane.
     */
    private static Plane createOutlier(final Random random, final Plane expectedPlane) {
        Plane outlier;
        do {
            final var normal = randomUnitVector(random);
            final var offset = uniform(random, -MAX_OUTLIER_OFFSET, MAX_OUTLIER_OFFSET);
            outlier = new Plane(normal[0], normal[1], normal[2], offset);
        } while (residual(expectedPlane, outlier) < MIN_OUTLIER_RESIDUAL);
        return outlier;
    }

    /**
     * Computes the algebraic residual between two planes.
     *
     * @param plane1 first plane.
     * @param plane2 second plane.
     * @return residual {@code 1 - |p1·p2|} of the normalized planes.
     */
    private static double residual(final Plane plane1, final Plane plane2) {
        final var norm1 = Math.sqrt(plane1.getA() * plane1.getA() + plane1.getB() * plane1.getB()
                + plane1.getC() * plane1.getC() + plane1.getD() * plane1.getD());
        final var norm2 = Math.sqrt(plane2.getA() * plane2.getA() + plane2.getB() * plane2.getB()
                + plane2.getC() * plane2.getC() + plane2.getD() * plane2.getD());
        final var dot = plane1.getA() * plane2.getA() + plane1.getB() * plane2.getB()
                + plane1.getC() * plane2.getC() + plane1.getD() * plane2.getD();
        return 1.0 - Math.abs(dot) / (norm1 * norm2);
    }

    /**
     * Asserts that estimated rotation matches expected one.
     *
     * @param expected  expected rotation.
     * @param estimated estimated rotation.
     */
    private static void assertRotation(final Rotation3D expected, final Rotation3D estimated) {
        final var expectedMatrix = expected.asInhomogeneousMatrix();
        final var estimatedMatrix = estimated.asInhomogeneousMatrix();
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                assertEquals(expectedMatrix.getElementAt(i, j), estimatedMatrix.getElementAt(i, j), ERROR);
            }
        }
    }

    /**
     * Copies the parameters of provided planes, so that they can be compared
     * after estimation.
     *
     * @param planes planes to be copied.
     * @return list containing the parameters of each plane.
     */
    private static List<List<Double>> toParams(final List<Plane> planes) {
        final var result = new ArrayList<List<Double>>(planes.size());
        for (final var plane : planes) {
            result.add(List.of(plane.getA(), plane.getB(), plane.getC(), plane.getD()));
        }
        return result;
    }

    /**
     * Generates a random unit vector.
     *
     * @param random random generator.
     * @return random unit vector.
     */
    private static double[] randomUnitVector(final Random random) {
        final var z = uniform(random, -1.0, 1.0);
        final var phi = uniform(random, -Math.PI, Math.PI);
        final var r = Math.sqrt(1.0 - z * z);
        return new double[]{r * Math.cos(phi), r * Math.sin(phi), z};
    }

    /**
     * Generates a uniformly distributed random value.
     *
     * @param random random generator.
     * @param min    minimum value (inclusive).
     * @param max    maximum value (exclusive).
     * @return random value.
     */
    private static double uniform(final Random random, final double min, final double max) {
        return min + (max - min) * random.nextDouble();
    }

    /**
     * Randomly generated data for estimation tests.
     *
     * @param rotation     true rotation.
     * @param inputPlanes     input planes.
     * @param outputPlanes    output planes (true rotated planes for inliers).
     * @param outliers     indices of the correspondences that are outliers.
     */
    private record TestData(Rotation3D rotation, List<Plane> inputPlanes,
                            List<Plane> outputPlanes, Set<Integer> outliers) {

        /**
         * Constructor making defensive copies of collections.
         *
         * @param rotation     true rotation.
         * @param inputPlanes     input planes.
         * @param outputPlanes    output planes.
         * @param outliers     indices of outliers.
         */
        private TestData {
            inputPlanes = List.copyOf(inputPlanes);
            outputPlanes = List.copyOf(outputPlanes);
            outliers = Set.copyOf(outliers);
        }
    }
}
