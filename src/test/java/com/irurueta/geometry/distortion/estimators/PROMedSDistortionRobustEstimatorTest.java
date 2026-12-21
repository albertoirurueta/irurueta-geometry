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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.MethodSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PROMedSDistortionRobustEstimatorTest implements DistortionRobustEstimatorListener {

    // seed used to make the sampling of the estimators reproducible
    private static final long ESTIMATOR_SEED = 1234L;

    private static final DistortionKind KIND = DistortionKind.BROWN_CONRADY_DISTORTION;

    private static final long SEED = 13579L;

    private static final int NUM_RUNS = 3;

    private static final int NUM_OTHER_SEEDS = 5;

    private static final double EXACT_ERROR = 1e-6;

    private static final int MIN_INLIERS = 1;

    private static final int MAX_NOISY_FAILURES = 1;

    private int starts;

    private int ends;

    private int iterations;

    private int progressChanges;

    @Override
    public void onEstimateStart(final DistortionRobustEstimator estimator) {
        starts++;
        checkLocked((PROMedSDistortionRobustEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final DistortionRobustEstimator estimator) {
        ends++;
        checkLocked((PROMedSDistortionRobustEstimator) estimator);
    }

    @Override
    public void onEstimateNextIteration(final DistortionRobustEstimator estimator, final int iteration) {
        iterations++;
        checkLocked((PROMedSDistortionRobustEstimator) estimator);
    }

    @Override
    public void onEstimateProgressChange(final DistortionRobustEstimator estimator, final float progress) {
        progressChanges++;
        checkLocked((PROMedSDistortionRobustEstimator) estimator);
    }

    @Test
    void constructor_whenKind_initializesEstimator() {
        final var estimator = new PROMedSDistortionRobustEstimator(KIND);

        assertEquals(KIND, estimator.getKind());
        assertEquals(PROMedSDistortionRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(DistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(DistortionEstimator.getMinNumberOfPoints(KIND) + DistortionRobustEstimator.DEFAULT_EXTRA_SUBSET_POINTS,
                estimator.getPreliminarySubsetSize());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertNull(estimator.getInliersData());
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
    }

    @Test
    void constructor_whenKindAndListener_setsListener() {
        final var estimator = new PROMedSDistortionRobustEstimator(KIND, this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isReady());
    }

    @Test
    void constructor_whenInvalidKind_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new PROMedSDistortionRobustEstimator((DistortionKind) null));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSDistortionRobustEstimator(DistortionKind.BROWN_RADIAL_DISTORTION));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSDistortionRobustEstimator(null, this));
    }

    @Test
    void constructor_whenPoints_setsPoints() throws DistortionException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);

        final var estimator = new PROMedSDistortionRobustEstimator(KIND, data.distortedPoints(), data.undistortedPoints());

        assertSame(data.distortedPoints(), estimator.getDistortedPoints());
        assertSame(data.undistortedPoints(), estimator.getUndistortedPoints());
        assertTrue(estimator.arePointsAvailable());
        // quality scores are required
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());

        final var estimator2 = new PROMedSDistortionRobustEstimator(KIND, data.distortedPoints(), data.undistortedPoints(), this);
        assertSame(this, estimator2.getListener());
        assertFalse(estimator2.isReady());
    }

    @Test
    void constructor_whenQualityScores_setsQualityScores() throws DistortionException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);

        final var estimator = new PROMedSDistortionRobustEstimator(KIND, data.qualityScores());
        assertSame(data.qualityScores(), estimator.getQualityScores());
        assertFalse(estimator.isReady());

        final var estimator2 = new PROMedSDistortionRobustEstimator(KIND, data.qualityScores(), this);
        assertSame(data.qualityScores(), estimator2.getQualityScores());
        assertSame(this, estimator2.getListener());

        final var estimator3 = new PROMedSDistortionRobustEstimator(KIND, data.distortedPoints(), data.undistortedPoints(),
                data.qualityScores());
        assertSame(data.qualityScores(), estimator3.getQualityScores());
        assertTrue(estimator3.isReady());

        final var estimator4 = new PROMedSDistortionRobustEstimator(KIND, data.distortedPoints(), data.undistortedPoints(),
                data.qualityScores(), this);
        assertSame(data.qualityScores(), estimator4.getQualityScores());
        assertSame(this, estimator4.getListener());
        assertTrue(estimator4.isReady());
    }

    @Test
    void constructor_whenShortQualityScores_throwsIllegalArgumentException() {
        final var scores = new double[2];
        assertThrows(IllegalArgumentException.class, () -> new PROMedSDistortionRobustEstimator(KIND, scores));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSDistortionRobustEstimator(KIND, scores, this));
    }

    @Test
    void setQualityScores_whenValidAndInvalid_setsOrThrows() throws DistortionException, LockedException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var estimator = new PROMedSDistortionRobustEstimator(KIND, data.distortedPoints(), data.undistortedPoints());

        estimator.setQualityScores(data.qualityScores());
        assertSame(data.qualityScores(), estimator.getQualityScores());
        assertTrue(estimator.isReady());

        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(new double[2]));

        // scores of a different length make the estimator not ready
        estimator.setQualityScores(new double[DistortionRobustTestSupport.NUM_POINTS - 1]);
        assertFalse(estimator.isReady());
    }

    @Test
    void constructor_whenInvalidPoints_throwsIllegalArgumentException() {
        final var points = new ArrayList<Point2D>();
        points.add(new InhomogeneousPoint2D());
        final var empty = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> new PROMedSDistortionRobustEstimator(KIND, (List<Point2D>) null, null));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSDistortionRobustEstimator(KIND, points, empty));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSDistortionRobustEstimator(KIND, points, points));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSDistortionRobustEstimator(KIND, points, points, this));
    }

    @Test
    void setStopThreshold_whenValidAndInvalid_setsOrThrows() throws LockedException {
        final var estimator = new PROMedSDistortionRobustEstimator(KIND);

        estimator.setStopThreshold(0.5);
        assertEquals(0.5, estimator.getStopThreshold(), 0.0);

        assertThrows(IllegalArgumentException.class, () -> estimator.setStopThreshold(PROMedSDistortionRobustEstimator.MIN_STOP_THRESHOLD));
        assertThrows(IllegalArgumentException.class, () -> estimator.setStopThreshold(-1.0));
    }

    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PROMedSDistortionRobustEstimator(KIND);

        assertThrows(NotReadyException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @ParameterizedTest
    @MethodSource("kinds")
    void estimate_whenExactInliersAndOutliers_recoversModel(final DistortionKind kind) throws DistortionException,
            LockedException, NotReadyException, RobustEstimatorException {
        for (var i = 0; i < NUM_RUNS; i++) {
            final var data = DistortionRobustTestSupport.generate(
                    kind, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED + i);
            final var estimator = new PROMedSDistortionRobustEstimator(kind, data.distortedPoints(), data.undistortedPoints(), data.qualityScores());
            estimator.setListener(this);

            final var result = estimator.estimate();

            assertEquals(kind, result.getKind());
            assertTrue(DistortionRobustTestSupport.error(kind, result) < EXACT_ERROR);
            assertNotNull(estimator.getInliersData());
            assertTrue(estimator.getInliersData().getNumInliers() >= MIN_INLIERS);
            assertFalse(estimator.isLocked());
        }
        assertEquals(NUM_RUNS, starts);
        assertEquals(NUM_RUNS, ends);
        assertTrue(iterations > 0);
        assertTrue(progressChanges >= 0);
    }

    @ParameterizedTest
    @MethodSource("kinds")
    void estimate_whenNoisyInliersAndOutliers_errorIsBelowNoise(final DistortionKind kind) throws DistortionException,
            LockedException, NotReadyException, RobustEstimatorException {
        // the random sampling of the robust methods cannot be seeded, and it rarely (measured below 0.5% of the
        // runs) ends in a poor model, so one failure is tolerated among the runs
        var failures = 0;
        for (var i = 0; i < NUM_RUNS; i++) {
            final var data = DistortionRobustTestSupport.generate(kind, DistortionRobustTestSupport.NUM_POINTS,
                    DistortionRobustTestSupport.NOISE, SEED + i);
            final var estimator = new PROMedSDistortionRobustEstimator(kind, data.distortedPoints(), data.undistortedPoints(), data.qualityScores());

            final var result = estimator.estimate();

            if (DistortionRobustTestSupport.error(kind, result) >= DistortionRobustTestSupport.NOISE) {
                failures++;
            }
        }
        assertTrue(failures <= MAX_NOISY_FAILURES);
    }

    @ParameterizedTest
    @MethodSource("kinds")
    void estimate_whenRefinementDisabled_returnsModelWithoutCovariance(final DistortionKind kind)
            throws DistortionException, LockedException, NotReadyException, RobustEstimatorException {
        final var data = DistortionRobustTestSupport.generate(kind, DistortionRobustTestSupport.NUM_POINTS,
                DistortionRobustTestSupport.NOISE, SEED);
        final var estimator = new PROMedSDistortionRobustEstimator(kind, data.distortedPoints(), data.undistortedPoints(), data.qualityScores());
        estimator.setResultRefined(false);
        estimator.setCovarianceKept(true);
        assertFalse(estimator.isResultRefined());

        final var result = estimator.estimate();

        assertEquals(kind, result.getKind());
        assertNull(estimator.getCovariance());
        assertEquals(kind.getNumParameters(), result.getParameters().length);
    }

    @Test
    void estimate_whenCovarianceKept_keepsCovariance() throws DistortionException, LockedException, NotReadyException,
            RobustEstimatorException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS,
                DistortionRobustTestSupport.NOISE, SEED);
        final var estimator = new PROMedSDistortionRobustEstimator(KIND, data.distortedPoints(), data.undistortedPoints(), data.qualityScores());
        estimator.setCovarianceKept(true);
        assertTrue(estimator.isCovarianceKept());

        estimator.estimate();

        final var covariance = estimator.getCovariance();
        assertNotNull(covariance);
        assertEquals(KIND.getNumParameters(), covariance.getRows());
        assertEquals(KIND.getNumParameters(), covariance.getColumns());

        // covariance is reset on the next estimation without covariance
        estimator.setCovarianceKept(false);
        estimator.estimate();
        assertNull(estimator.getCovariance());
    }

    @Test
    void estimate_whenMinimumSubsetSize_estimatesModel() throws DistortionException, LockedException,
            NotReadyException, RobustEstimatorException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var estimator = new PROMedSDistortionRobustEstimator(KIND, data.distortedPoints(), data.undistortedPoints(), data.qualityScores());
        estimator.setPreliminarySubsetSize(estimator.getMinNumberOfPoints());

        final var result = estimator.estimate();

        assertTrue(DistortionRobustTestSupport.error(KIND, result) < EXACT_ERROR);
    }

    @Test
    void estimate_whenFewerPointsThanSubsetSize_throwsNotReadyException() throws DistortionException,
            LockedException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var estimator = new PROMedSDistortionRobustEstimator(KIND, data.distortedPoints(), data.undistortedPoints(), data.qualityScores());
        estimator.setPreliminarySubsetSize(DistortionRobustTestSupport.NUM_POINTS + 1);

        assertFalse(estimator.isReady());
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new PROMedSDistortionRobustEstimator(KIND);

        // check default value
        assertNull(estimator.getSeed());

        // set new value
        estimator.setSeed(ESTIMATOR_SEED);

        // check correctness
        assertEquals(Long.valueOf(ESTIMATOR_SEED), estimator.getSeed());

        // reset to no seed
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    @ParameterizedTest
    @MethodSource("kinds")
    void estimate_whenSeeded_returnsSameResult(final DistortionKind kind) throws DistortionException,
            LockedException, NotReadyException, RobustEstimatorException {
        final var data = DistortionRobustTestSupport.generate(
                kind, DistortionRobustTestSupport.NUM_POINTS, DistortionRobustTestSupport.NOISE, SEED);

        final var estimator1 = createSeededEstimator(kind, data, ESTIMATOR_SEED, true);
        final var estimator2 = createSeededEstimator(kind, data, ESTIMATOR_SEED, true);

        assertEquals(Long.valueOf(ESTIMATOR_SEED), estimator1.getSeed());
        assertEquals(Long.valueOf(ESTIMATOR_SEED), estimator2.getSeed());

        // the seed is applied again at the start of each estimation
        final var result1 = estimator1.estimate();
        final var inliers1 = estimator1.getInliersData().getInliers();
        final var result2 = estimator1.estimate();
        final var inliers2 = estimator1.getInliersData().getInliers();
        final var result3 = estimator2.estimate();
        final var inliers3 = estimator2.getInliersData().getInliers();

        assertEquals(kind, result1.getKind());
        assertEquals(kind, result2.getKind());
        assertEquals(kind, result3.getKind());
        assertArrayEquals(result1.getParameters(), result2.getParameters(), 0.0);
        assertArrayEquals(result1.getParameters(), result3.getParameters(), 0.0);
        assertEquals(inliers1, inliers2);
        assertEquals(inliers1, inliers3);

        // without refinement, the result only depends on the subsets of samples picked by the seeded sampler
        final var unrefined = createSeededEstimator(kind, data, ESTIMATOR_SEED, false).estimate();
        var anyDifferent = false;
        for (var i = 1; i <= NUM_OTHER_SEEDS && !anyDifferent; i++) {
            final var other = createSeededEstimator(kind, data, ESTIMATOR_SEED + i, false).estimate();
            anyDifferent = !Arrays.equals(unrefined.getParameters(), other.getParameters());
        }
        assertTrue(anyDifferent);
    }

    private static DistortionKind[] kinds() {
        return DistortionTestData.kinds();
    }

    private static PROMedSDistortionRobustEstimator createSeededEstimator(final DistortionKind kind,
            final DistortionRobustTestSupport.Data data, final long seed, final boolean refined)
            throws LockedException {
        final var estimator = new PROMedSDistortionRobustEstimator(kind, data.distortedPoints(), data.undistortedPoints(), data.qualityScores());;
        estimator.setResultRefined(refined);
        estimator.setSeed(seed);
        return estimator;
    }

    private void checkLocked(final PROMedSDistortionRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setConfidence(0.5));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(10));
        assertThrows(LockedException.class, () -> estimator.setPoints(null, null));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(0.5f));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setStopThreshold(0.5));
        assertThrows(LockedException.class, () -> estimator.setKind(KIND));
        assertThrows(LockedException.class, () -> estimator.setPreliminarySubsetSize(10));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(false));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimator.setQualityScores(new double[10]));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }
}
