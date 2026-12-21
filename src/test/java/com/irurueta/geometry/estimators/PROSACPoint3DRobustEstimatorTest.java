/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.*;
import com.irurueta.geometry.ColinearPointsException;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class PROSACPoint3DRobustEstimatorTest implements Point3DRobustEstimatorListener {

    private static final long SEED = 1234L;

    private static final long DATA_SEED = 5678L;
    private static final int SEEDED_SAMPLES = 300;
    private static final int SEEDED_OUTLIER_PERCENTAGE = 20;
    private static final int SEEDED_DIFFERENT_SEEDS = 10;

    private static final double MIN_RANDOM_VALUE = -100.0;
    private static final double MAX_RANDOM_VALUE = 100.0;

    private static final double ABSOLUTE_ERROR = 5e-6;

    private static final int MIN_LINES = 500;
    private static final int MAX_LINES = 1000;

    private static final double THRESHOLD = 1.0;
    private static final double SEEDED_NOISE_STD = THRESHOLD / 10.0;

    private static final double MIN_SCORE_ERROR = -0.3;
    private static final double MAX_SCORE_ERROR = 0.3;

    private static final double STD_ERROR = 100.0;

    private static final int PERCENTAGE_OUTLIER = 20;

    private static final int TIMES = 10;

    private int estimateStart;
    private int estimateEnd;
    private int estimateNextIteration;
    private int estimateProgressChange;

    @Override
    public void onEstimateStart(final Point3DRobustEstimator estimator) {
        estimateStart++;
        checkLocked((PROSACPoint3DRobustEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final Point3DRobustEstimator estimator) {
        estimateEnd++;
        checkLocked((PROSACPoint3DRobustEstimator) estimator);
    }

    @Override
    public void onEstimateNextIteration(final Point3DRobustEstimator estimator, final int iteration) {
        estimateNextIteration++;
        checkLocked((PROSACPoint3DRobustEstimator) estimator);
    }

    @Override
    public void onEstimateProgressChange(final Point3DRobustEstimator estimator, final float progress) {
        estimateProgressChange++;
        checkLocked((PROSACPoint3DRobustEstimator) estimator);
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(3, Point3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(0.05f, Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.0f, Point3DRobustEstimator.MIN_PROGRESS_DELTA, 0.0f);
        assertEquals(1.0f, Point3DRobustEstimator.MAX_PROGRESS_DELTA, 0.0f);
        assertEquals(0.99, Point3DRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(5000, Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(0.0, Point3DRobustEstimator.MIN_CONFIDENCE, 0.0);
        assertEquals(1.0, Point3DRobustEstimator.MAX_CONFIDENCE, 0.0);
        assertEquals(1, Point3DRobustEstimator.MIN_ITERATIONS);
        assertEquals(RobustEstimatorMethod.PROMEDS, Point3DRobustEstimator.DEFAULT_ROBUST_METHOD);
        assertTrue(Point3DRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(Point3DRobustEstimator.DEFAULT_KEEP_COVARIANCE);
        assertEquals(1.0, PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, PROSACPoint3DRobustEstimator.MIN_THRESHOLD, 0.0);
        assertFalse(PROSACPoint3DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS);
        assertFalse(PROSACPoint3DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS);
    }

    @Test
    void constructor_whenValidAndInvalidArguments_initializesStateOrThrowsIllegalArgumentException() {
        // test constructor without arguments
        var estimator = new PROSACPoint3DRobustEstimator();

        // check correctness
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getPlanes());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertNull(estimator.getInliersData());
        assertEquals(Point3DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // test constructor with planes
        final var planes = new ArrayList<Plane>();
        for (var i = 0; i < Point3DRobustEstimator.MINIMUM_SIZE; i++) {
            planes.add(new Plane());
        }

        estimator = new PROSACPoint3DRobustEstimator(planes);

        // check correctness
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(planes, estimator.getPlanes());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertNull(estimator.getInliersData());
        assertEquals(Point3DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // Force IllegalArgumentException
        final var emptyPlanes = new ArrayList<Plane>();
        assertThrows(IllegalArgumentException.class, () -> new PROSACPoint3DRobustEstimator(emptyPlanes));

        // test constructor with listener
        final var listener = new Point3DRobustEstimatorListener() {

            @Override
            public void onEstimateStart(final Point3DRobustEstimator estimator) {
                // no action needed
            }

            @Override
            public void onEstimateEnd(final Point3DRobustEstimator estimator) {
                // no action needed
            }

            @Override
            public void onEstimateNextIteration(final Point3DRobustEstimator estimator, final int iteration) {
                // no action needed
            }

            @Override
            public void onEstimateProgressChange(final Point3DRobustEstimator estimator, final float progress) {
                // no action needed
            }
        };

        estimator = new PROSACPoint3DRobustEstimator(listener);

        // check correctness
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getPlanes());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertNull(estimator.getInliersData());
        assertEquals(Point3DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // test constructor with listener and lines
        estimator = new PROSACPoint3DRobustEstimator(listener, planes);

        // check correctness
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(planes, estimator.getPlanes());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertNull(estimator.getInliersData());
        assertEquals(Point3DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACPoint3DRobustEstimator(listener, emptyPlanes));

        // test constructor with quality scores
        final var qualityScores = new double[Point3DRobustEstimator.MINIMUM_SIZE];
        estimator = new PROSACPoint3DRobustEstimator(qualityScores);

        // check correctness
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getPlanes());
        assertFalse(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertNull(estimator.getInliersData());
        assertEquals(Point3DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // Force IllegalArgumentException
        final var emptyScores = new double[0];
        assertThrows(IllegalArgumentException.class, () -> new PROSACPoint3DRobustEstimator(emptyScores));

        // test constructor with lines and scores
        estimator = new PROSACPoint3DRobustEstimator(planes, qualityScores);

        // check correctness
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(planes, estimator.getPlanes());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertNull(estimator.getInliersData());
        assertEquals(Point3DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACPoint3DRobustEstimator(emptyPlanes,
                qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPoint3DRobustEstimator(planes, emptyScores));

        // test constructor with listener and quality scores
        estimator = new PROSACPoint3DRobustEstimator(listener, qualityScores);

        // check correctness
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getPlanes());
        assertFalse(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertNull(estimator.getInliersData());
        assertEquals(Point3DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACPoint3DRobustEstimator(listener, emptyScores));

        // test constructor with listener, planes and quality scores
        estimator = new PROSACPoint3DRobustEstimator(listener, planes, qualityScores);

        // check correctness
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(planes, estimator.getPlanes());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertNull(estimator.getInliersData());
        assertEquals(Point3DRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACPoint3DRobustEstimator(listener, emptyPlanes,
                qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPoint3DRobustEstimator(listener, planes,
                emptyScores));
    }

    @Test
    void setThreshold_whenValid_getThresholdReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        // check default value
        assertEquals(PROSACPoint3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);

        // set new value
        estimator.setThreshold(0.5);

        assertEquals(0.5, estimator.getThreshold(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    @Test
    void setListener_whenValid_getListenerReturnsSameListenerAndIsListenerAvailableReturnsTrue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        // check default value
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());

        // set listener
        estimator.setListener(this);

        // check correctness
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    @Test
    void setProgressDelta_whenValid_getProgressDeltaReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        // check default value
        assertEquals(Point3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertNull(estimator.getSeed());

        // set new value
        estimator.setProgressDelta(0.5f);

        // check correctness
        assertEquals(0.5f, estimator.getProgressDelta(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    @Test
    void setConfidence_whenValid_getConfidenceReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        // check default value
        assertEquals(Point3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);

        // set new value
        estimator.setConfidence(0.5f);

        // check correctness
        assertEquals(0.5, estimator.getConfidence(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    @Test
    void setMaxIterations_whenValid_getMaxIterationsReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        // check default value
        assertEquals(Point3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());

        // set new value
        estimator.setMaxIterations(1);

        // check correctness
        assertEquals(1, estimator.getMaxIterations());

        // Fail IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    @Test
    void setPlanes_whenValid_getPlanesReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        // check default value
        assertNull(estimator.getListener());
        assertFalse(estimator.isReady());

        // set new value
        final var planes = new ArrayList<Plane>();
        for (var i = 0; i < Point3DRobustEstimator.MINIMUM_SIZE; i++) {
            planes.add(new Plane());
        }
        estimator.setPlanes(planes);

        // check correctness
        assertSame(planes, estimator.getPlanes());
        assertFalse(estimator.isReady());

        // if we set quality scores, then estimator becomes ready
        final var qualityScores = new double[planes.size()];
        estimator.setQualityScores(qualityScores);

        assertTrue(estimator.isReady());

        // clearing list makes instance not ready
        planes.clear();

        assertFalse(estimator.isReady());

        // Force IllegalArgumentException
        final var emptyPlanes = new ArrayList<Plane>();
        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(emptyPlanes));
    }

    @Test
    void setQualityScores_whenValid_getQualityScoresReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        assertNull(estimator.getQualityScores());

        final var qualityScores = new double[Point3DRobustEstimator.MINIMUM_SIZE];
        estimator.setQualityScores(qualityScores);

        // check correctness
        assertSame(qualityScores, estimator.getQualityScores());

        // Force IllegalArgumentException
        final var qualityScores2 = new double[1];
        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(qualityScores2));
    }

    @Test
    void setResultRefined_whenValid_isResultRefinedReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        assertTrue(estimator.isResultRefined());

        // set new value
        estimator.setResultRefined(false);

        // check correctness
        assertFalse(estimator.isResultRefined());
    }

    @Test
    void setRefinementCoordinatesType_whenValid_getRefinementCoordinatesTypeReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        assertEquals(CoordinatesType.INHOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());

        // set new value
        estimator.setRefinementCoordinatesType(CoordinatesType.HOMOGENEOUS_COORDINATES);

        // check correctness
        assertEquals(CoordinatesType.HOMOGENEOUS_COORDINATES, estimator.getRefinementCoordinatesType());
    }

    @Test
    void setCovarianceKept_whenValid_isCovarianceKeptReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        assertFalse(estimator.isCovarianceKept());

        // set new value
        estimator.setCovarianceKept(true);

        // check correctness
        assertTrue(estimator.isCovarianceKept());
    }

    @Test
    void setComputeAndKeepInliersEnabled_whenValid_isComputeAndKeepInliersEnabledReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        assertFalse(estimator.isComputeAndKeepInliersEnabled());

        // set new value
        estimator.setComputeAndKeepInliersEnabled(true);

        // check correctness
        assertTrue(estimator.isComputeAndKeepInliersEnabled());
    }

    @Test
    void setComputeAndKeepResidualsEnabled_whenValid_isComputeAndKeepResidualsEnabledReturnsSameValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        assertFalse(estimator.isComputeAndKeepResidualsEnabled());

        // set new value
        estimator.setComputeAndKeepResidualsEnabled(true);

        // check correctness
        assertTrue(estimator.isComputeAndKeepResidualsEnabled());
    }

    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator();

        // check default value
        assertNull(estimator.getSeed());

        // set new value
        estimator.setSeed(SEED);

        // check correctness
        assertEquals(SEED, estimator.getSeed());

        // reset to no seed
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    @Test
    void estimate_whenRefinementIsDisabled_returnsAccurateEstimate() throws LockedException, NotReadyException,
            RobustEstimatorException,
            ColinearPointsException {

        final var randomizer = new UniformRandomizer();

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var point = new HomogeneousPoint3D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    1.0);

            // compute random lines passing through the point
            final var nPlanes = randomizer.nextInt(MIN_LINES, MAX_LINES);
            final var qualityScores = new double[nPlanes];
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var planes = new ArrayList<Plane>();
            final var planesWithError = new ArrayList<Plane>();
            for (var i = 0; i < nPlanes; i++) {
                final var scoreError = randomizer.nextDouble(MIN_SCORE_ERROR, MAX_SCORE_ERROR);
                qualityScores[i] = 1.0 + scoreError;

                // get two more points(far enough to compute a plane)
                Point3D point2;
                Point3D point3;
                do {
                    point2 = new HomogeneousPoint3D(
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            1.0);
                } while (point2.distanceTo(point) < STD_ERROR);
                do {
                    point3 = new HomogeneousPoint3D(
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            1.0);
                } while (point3.distanceTo(point) < STD_ERROR || point3.distanceTo(point2) < STD_ERROR);

                final var plane = new Plane(point, point2, point3);

                Plane planeWithError;
                if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                    // line is outlier
                    final var errorA = errorRandomizer.nextDouble();
                    final var errorB = errorRandomizer.nextDouble();
                    final var errorC = errorRandomizer.nextDouble();
                    final var errorD = errorRandomizer.nextDouble();
                    planeWithError = new Plane(plane.getA() + errorA, plane.getB() + errorB,
                            plane.getC() + errorC, plane.getD() + errorD);

                    final var error = Math.sqrt(errorA * errorA + errorB * errorB + errorC * errorC);
                    qualityScores[i] = 1.0 / (1.0 + error) + scoreError;
                } else {
                    // inlier plane
                    planeWithError = plane;
                }

                planes.add(plane);
                planesWithError.add(planeWithError);

                // check that point is locus of plane without error
                assertTrue(plane.isLocus(point, ABSOLUTE_ERROR));
            }

            final var estimator = new PROSACPoint3DRobustEstimator(this, planesWithError, qualityScores);

            estimator.setThreshold(THRESHOLD);
            estimator.setResultRefined(false);
            estimator.setCovarianceKept(false);

            assertEquals(0, estimateStart);
            assertEquals(0, estimateEnd);
            assertEquals(0, estimateNextIteration);
            assertEquals(0, estimateProgressChange);
            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            final var point2 = estimator.estimate();

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertTrue(estimateNextIteration > 0);
            assertTrue(estimateProgressChange >= 0);
            reset();

            // check correctness of estimation by checking that all planes without
            // error have estimated point as locus
            for (final var p : planes) {
                assertTrue(p.isLocus(point2, ABSOLUTE_ERROR));
            }

            // check that both points are equal
            if (point.distanceTo(point2) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, point.distanceTo(point2), ABSOLUTE_ERROR);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenRefinementUsesInhomogeneousCoordinates_returnsAccurateEstimate() throws LockedException,
            NotReadyException, RobustEstimatorException,
            ColinearPointsException {

        final var randomizer = new UniformRandomizer();

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var point = new HomogeneousPoint3D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    1.0);

            // compute random lines passing through the point
            final var nPlanes = randomizer.nextInt(MIN_LINES, MAX_LINES);
            final var qualityScores = new double[nPlanes];
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var planes = new ArrayList<Plane>();
            final var planesWithError = new ArrayList<Plane>();
            for (var i = 0; i < nPlanes; i++) {
                final var scoreError = randomizer.nextDouble(MIN_SCORE_ERROR, MAX_SCORE_ERROR);
                qualityScores[i] = 1.0 + scoreError;

                // get two more points(far enough to compute a plane)
                Point3D point2;
                Point3D point3;
                do {
                    point2 = new HomogeneousPoint3D(
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            1.0);
                } while (point2.distanceTo(point) < STD_ERROR);
                do {
                    point3 = new HomogeneousPoint3D(
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            1.0);
                } while (point3.distanceTo(point) < STD_ERROR || point3.distanceTo(point2) < STD_ERROR);

                final var plane = new Plane(point, point2, point3);

                Plane planeWithError;
                if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                    // line is outlier
                    final var errorA = errorRandomizer.nextDouble();
                    final var errorB = errorRandomizer.nextDouble();
                    final var errorC = errorRandomizer.nextDouble();
                    final var errorD = errorRandomizer.nextDouble();
                    planeWithError = new Plane(plane.getA() + errorA, plane.getB() + errorB,
                            plane.getC() + errorC, plane.getD() + errorD);

                    final var error = Math.sqrt(errorA * errorA + errorB * errorB + errorC * errorC);
                    qualityScores[i] = 1.0 / (1.0 + error) + scoreError;
                } else {
                    // inlier plane
                    planeWithError = plane;
                }

                planes.add(plane);
                planesWithError.add(planeWithError);

                // check that point is locus of plane without error
                assertTrue(plane.isLocus(point, ABSOLUTE_ERROR));
            }

            final var estimator = new PROSACPoint3DRobustEstimator(this, planesWithError, qualityScores);

            estimator.setThreshold(THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);
            estimator.setRefinementCoordinatesType(CoordinatesType.INHOMOGENEOUS_COORDINATES);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);

            assertEquals(0, estimateStart);
            assertEquals(0, estimateEnd);
            assertEquals(0, estimateNextIteration);
            assertEquals(0, estimateProgressChange);
            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            final var point2 = estimator.estimate();

            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNotNull(estimator.getCovariance());
            assertEquals(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH, estimator.getCovariance().getRows());
            assertEquals(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH, estimator.getCovariance().getColumns());

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertTrue(estimateNextIteration > 0);
            assertTrue(estimateProgressChange >= 0);
            reset();

            // check correctness of estimation by checking that all planes without
            // error have estimated point as locus
            for (final var p : planes) {
                assertTrue(p.isLocus(point2, ABSOLUTE_ERROR));
            }

            // check that both points are equal
            if (point.distanceTo(point2) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, point.distanceTo(point2), ABSOLUTE_ERROR);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenRefinementUsesHomogeneousCoordinates_returnsAccurateEstimate() throws LockedException,
            NotReadyException, RobustEstimatorException,
            ColinearPointsException {

        final var randomizer = new UniformRandomizer();

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var point = new HomogeneousPoint3D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    1.0);

            // compute random lines passing through the point
            final var nPlanes = randomizer.nextInt(MIN_LINES, MAX_LINES);
            final var qualityScores = new double[nPlanes];
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var planes = new ArrayList<Plane>();
            final var planesWithError = new ArrayList<Plane>();
            var failed = false;
            for (var i = 0; i < nPlanes; i++) {
                final var scoreError = randomizer.nextDouble(MIN_SCORE_ERROR, MAX_SCORE_ERROR);
                qualityScores[i] = 1.0 + scoreError;

                // get two more points(far enough to compute a plane)
                Point3D point2;
                Point3D point3;
                do {
                    point2 = new HomogeneousPoint3D(
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            1.0);
                } while (point2.distanceTo(point) < STD_ERROR);
                do {
                    point3 = new HomogeneousPoint3D(
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                            1.0);
                } while (point3.distanceTo(point) < STD_ERROR || point3.distanceTo(point2) < STD_ERROR);

                final var plane = new Plane(point, point2, point3);

                Plane planeWithError;
                if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                    // line is outlier
                    final var errorA = errorRandomizer.nextDouble();
                    final var errorB = errorRandomizer.nextDouble();
                    final var errorC = errorRandomizer.nextDouble();
                    final var errorD = errorRandomizer.nextDouble();
                    planeWithError = new Plane(plane.getA() + errorA, plane.getB() + errorB,
                            plane.getC() + errorC, plane.getD() + errorD);

                    final var error = Math.sqrt(errorA * errorA + errorB * errorB + errorC * errorC);
                    qualityScores[i] = 1.0 / (1.0 + error) + scoreError;
                } else {
                    // inlier plane
                    planeWithError = plane;
                }

                planes.add(plane);
                planesWithError.add(planeWithError);

                // check that point is locus of plane without error
                if (!plane.isLocus(point, ABSOLUTE_ERROR)) {
                    failed = true;
                    break;
                }
                assertTrue(plane.isLocus(point, ABSOLUTE_ERROR));
            }

            if (failed) {
                continue;
            }

            final var estimator = new PROSACPoint3DRobustEstimator(this, planesWithError, qualityScores);

            estimator.setThreshold(THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);
            estimator.setRefinementCoordinatesType(CoordinatesType.HOMOGENEOUS_COORDINATES);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);

            assertEquals(0, estimateStart);
            assertEquals(0, estimateEnd);
            assertEquals(0, estimateNextIteration);
            assertEquals(0, estimateProgressChange);
            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            final var point2 = estimator.estimate();

            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNotNull(estimator.getCovariance());
            assertEquals(Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH, estimator.getCovariance().getRows());
            assertEquals(Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH, estimator.getCovariance().getColumns());

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertTrue(estimateNextIteration > 0);
            assertTrue(estimateProgressChange >= 0);
            reset();

            // check correctness of estimation by checking that all planes without
            // error have estimated point as locus
            for (final var p : planes) {
                if (!p.isLocus(point2, ABSOLUTE_ERROR)) {
                    failed = true;
                    break;
                }
                assertTrue(p.isLocus(point2, ABSOLUTE_ERROR));
            }

            if (failed) {
                continue;
            }

            // check that both points are equal
            if (point.distanceTo(point2) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, point.distanceTo(point2), ABSOLUTE_ERROR);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenSeeded_returnsSameResult() throws LockedException, NotReadyException, RobustEstimatorException,
            ColinearPointsException {

        final var random = new Random(DATA_SEED);
        final var uniform = new UniformRandomizer(random);
        final var noise = new GaussianRandomizer(random, 0.0, SEEDED_NOISE_STD);
        final var error = new GaussianRandomizer(random, 0.0, STD_ERROR);
        final var target = new HomogeneousPoint3D(
                uniform.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE), uniform.nextDouble(MIN_RANDOM_VALUE,
                        MAX_RANDOM_VALUE), uniform.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE), 1.0);

        final var samples = new ArrayList<Plane>();
        final var qualityScores = new double[SEEDED_SAMPLES];
        for (var i = 0; i < SEEDED_SAMPLES; i++) {
            final var outlier = uniform.nextInt(0, 100) < SEEDED_OUTLIER_PERCENTAGE;
            final var gaussian = outlier ? error : noise;
            Point3D other1;
            Point3D other2;
            do {
                other1 = new HomogeneousPoint3D(uniform.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        uniform.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE), uniform.nextDouble(MIN_RANDOM_VALUE,
                                MAX_RANDOM_VALUE), 1.0);
            } while (other1.distanceTo(target) < (MAX_RANDOM_VALUE - MIN_RANDOM_VALUE) / 10.0);
            do {
                other2 = new HomogeneousPoint3D(uniform.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        uniform.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE), uniform.nextDouble(MIN_RANDOM_VALUE,
                                MAX_RANDOM_VALUE), 1.0);
            } while (other2.distanceTo(target) < (MAX_RANDOM_VALUE - MIN_RANDOM_VALUE) / 10.0
                    || other2.distanceTo(other1) < (MAX_RANDOM_VALUE - MIN_RANDOM_VALUE) / 10.0);
            final var plane = new Plane(target, other1, other2);
            final var sample = new Plane(plane.getA() + gaussian.nextDouble(), plane.getB() + gaussian.nextDouble(),
                    plane.getC() + gaussian.nextDouble(),
                    plane.getD() + gaussian.nextDouble());
            // samples are normalized beforehand because refiners normalize them in place, which would make the
            // first estimation see differently scaled samples than the following ones
            sample.normalize();
            samples.add(sample);
            qualityScores[i] = outlier ? uniform.nextDouble(0.0, 0.7) : uniform.nextDouble(0.3, 1.0);
        }

        final var estimator1 = createSeededEstimator(samples, qualityScores, SEED, true);
        final var estimator2 = createSeededEstimator(samples, qualityScores, SEED, true);

        assertEquals(SEED, estimator1.getSeed());
        assertEquals(SEED, estimator2.getSeed());

        final var result1 = estimator1.estimate();
        final var inliers1 = (BitSet) estimator1.getInliersData().getInliers().clone();
        final var result2 = estimator1.estimate();
        final var result3 = estimator2.estimate();

        assertArrayEquals(toArray(result1), toArray(result2), 0.0);
        assertArrayEquals(toArray(result1), toArray(result3), 0.0);
        assertEquals(inliers1, estimator1.getInliersData().getInliers());
        assertEquals(inliers1, estimator2.getInliersData().getInliers());

        // the seed must reach the sampler: without refinement different seeds must give different results
        final var reference = toArray(createSeededEstimator(samples, qualityScores, SEED, false).estimate());
        assertArrayEquals(reference, toArray(createSeededEstimator(samples, qualityScores, SEED, false).estimate()),
                0.0);
        var anyDifferent = false;
        for (var k = 1; k <= SEEDED_DIFFERENT_SEEDS && !anyDifferent; k++) {
            final var other = toArray(createSeededEstimator(samples, qualityScores, SEED + k, false).estimate());
            anyDifferent = !Arrays.equals(reference, other);
        }
        assertTrue(anyDifferent);
    }

    private PROSACPoint3DRobustEstimator createSeededEstimator(final List<Plane> samples,
            final double[] qualityScores, final long seed, final boolean refined)
            throws LockedException {
        final var estimator = new PROSACPoint3DRobustEstimator(this, samples, qualityScores);
        estimator.setThreshold(THRESHOLD);
        estimator.setResultRefined(refined);
        estimator.setCovarianceKept(false);
        estimator.setSeed(seed);
        return estimator;
    }

    private static double[] toArray(final Point3D r) {
        return new double[]{r.getHomX(), r.getHomY(), r.getHomZ(), r.getHomW()};
    }

    private void reset() {
        estimateStart = estimateEnd = estimateNextIteration = estimateProgressChange = 0;
    }

    private static void checkLocked(final PROSACPoint3DRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setThreshold(0.5));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(0.5f));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setConfidence(0.5));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(5));
        assertThrows(LockedException.class, () -> estimator.setPlanes(null));
        assertThrows(LockedException.class, estimator::estimate);
        assertThrows(LockedException.class, () -> estimator.setRefinementCoordinatesType(
                CoordinatesType.HOMOGENEOUS_COORDINATES));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepInliersEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepResidualsEnabled(true));
        assertTrue(estimator.isLocked());
    }
}
