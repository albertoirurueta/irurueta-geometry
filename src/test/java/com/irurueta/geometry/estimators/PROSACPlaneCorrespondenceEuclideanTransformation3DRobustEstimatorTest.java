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

import com.irurueta.geometry.EuclideanTransformation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Quaternion;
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

/**
 * Tests for {@link PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator}.
 * Quality scores favour inliers. Random data is generated with fixed seeds, inliers are exact and outliers
 * are generated far away from the data (residual much larger than threshold),
 * so that tests are deterministic.
 */
class PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimatorTest
        implements PlaneCorrespondenceEuclideanTransformation3DRobustEstimatorListener {

    /**
     * Seed used to generate deterministic random data.
     */
    private static final long SEED = 7409L;

    /**
     * Seed used to make the sampling of the robust estimators deterministic.
     */
    private static final long ESTIMATOR_SEED = 1234L;

    // seed of the random generator used to create deterministic data
    private static final long DATA_SEED = 4321L;

    // number of different seeds tried to check that the seed reaches the sampler
    private static final int SEED_VARIATIONS = 5;

    /**
     * Minimum number of plane correspondences required for estimation.
     */
    private static final int MINIMUM_SIZE = PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.MINIMUM_SIZE;

    /**
     * Number of times estimation is repeated with different data.
     */
    private static final int TIMES = 5;

    /**
     * Number of plane correspondences used on each estimation.
     */
    private static final int NUM_PLANES = 100;

    /**
     * Percentage of outliers.
     */
    private static final int PERCENTAGE_OUTLIER = 20;

    /**
     * Maximum value of a percentage.
     */
    private static final int MAX_PERCENTAGE = 100;

    /**
     * Minimum value of random plane parameters and translation coordinates.
     */
    private static final double MIN_RANDOM_VALUE = -1.0;

    /**
     * Maximum value of random plane parameters and translation coordinates.
     */
    private static final double MAX_RANDOM_VALUE = 1.0;

    /**
     * Minimum random euler angle expressed in radians.
     */
    private static final double MIN_ANGLE = -Math.PI;

    /**
     * Maximum random euler angle expressed in radians.
     */
    private static final double MAX_ANGLE = Math.PI;

    /**
     * Threshold used for robust estimation.
     */
    private static final double THRESHOLD = 1e-6;

    /**
     * Minimum algebraic residual of generated outliers. It is several orders
     * of magnitude above {@link #THRESHOLD}, so that outliers can never be
     * mistaken for inliers.
     */
    private static final double MIN_OUTLIER_RESIDUAL = 1e-2;

    /**
     * Number of faces of a box.
     */
    private static final int BOX_FACES = 6;

    /**
     * Confidence used for the box test, high enough to draw a non-degenerate sample with practical certainty.
     */
    private static final double BOX_CONFIDENCE = 0.999999;

    /**
     * Absolute error to compare estimated transformation parameters with the
     * ground truth. Inliers are exact, hence errors only come from rounding
     * amplified by the conditioning of random 3-plane samples, which is well
     * below this value.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Minimum quality score assigned to outliers.
     */
    private static final double MIN_OUTLIER_QUALITY = 0.0;

    /**
     * Maximum quality score assigned to outliers and minimum quality score
     * assigned to inliers.
     */
    private static final double MAX_OUTLIER_QUALITY = 0.5;

    /**
     * Maximum quality score assigned to inliers.
     */
    private static final double MAX_INLIER_QUALITY = 1.0;

    /**
     * Value set on numeric settings during tests.
     */
    private static final double VALUE = 0.5;

    /**
     * Number of iterations set during tests.
     */
    private static final int ITERATIONS = 10;

    /**
     * Number of parameters of a 3D Euclidean transformation refinement
     * (quaternion and translation).
     */
    private static final int NUM_PARAMS = 7;

    /**
     * Number of times estimation start has been notified.
     */
    private int estimateStart;

    /**
     * Number of times estimation end has been notified.
     */
    private int estimateEnd;

    /**
     * Number of times next iteration has been notified.
     */
    private int estimateNextIteration;

    /**
     * Number of times progress change has been notified.
     */
    private int estimateProgressChange;

    /**
     * Called when estimation starts. Checks that estimator is locked.
     *
     * @param estimator reference to robust estimator.
     */
    @Override
    public void onEstimateStart(final PlaneCorrespondenceEuclideanTransformation3DRobustEstimator estimator) {
        estimateStart++;
        checkLocked((PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator) estimator);
    }

    /**
     * Called when estimation ends. Checks that estimator is locked.
     *
     * @param estimator reference to robust estimator.
     */
    @Override
    public void onEstimateEnd(final PlaneCorrespondenceEuclideanTransformation3DRobustEstimator estimator) {
        estimateEnd++;
        checkLocked((PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator) estimator);
    }

    /**
     * Called when estimation iterates. Checks that estimator is locked.
     *
     * @param estimator reference to robust estimator.
     * @param iteration current iteration.
     */
    @Override
    public void onEstimateNextIteration(final PlaneCorrespondenceEuclideanTransformation3DRobustEstimator estimator,
                                        final int iteration) {
        estimateNextIteration++;
        checkLocked((PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator) estimator);
    }

    /**
     * Called when estimation progress changes. Checks that estimator is
     * locked.
     *
     * @param estimator reference to robust estimator.
     * @param progress  estimation progress.
     */
    @Override
    public void onEstimateProgressChange(final PlaneCorrespondenceEuclideanTransformation3DRobustEstimator estimator,
                                         final float progress) {
        estimateProgressChange++;
        checkLocked((PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator) estimator);
    }

    /**
     * Checks values of public constants.
     */
    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(3, PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(1e-6, PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator.MIN_THRESHOLD, 0.0);
        assertFalse(PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS);
        assertFalse(
                PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS);
    }

    /**
     * Checks default values set by the empty constructor.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        assertDefaults(estimator);
        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
    }

    /**
     * Checks values set by the constructor with planes.
     */
    @Test
    void constructor_whenPlanes_setsPlanes() {
        final var inputPlanes = createEmptyPlanes(MINIMUM_SIZE);
        final var outputPlanes = createEmptyPlanes(MINIMUM_SIZE);

        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(inputPlanes,
                outputPlanes);

        assertDefaults(estimator);
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
    }

    /**
     * Checks that the constructor with planes fails when lists are too small
     * or have different sizes.
     */
    @Test
    void constructor_whenInvalidPlanes_throwsIllegalArgumentException() {
        final var planes = createEmptyPlanes(MINIMUM_SIZE);
        final var emptyPlanes = new ArrayList<Plane>();

        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(emptyPlanes, emptyPlanes));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(planes, emptyPlanes));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this, emptyPlanes,
                        emptyPlanes));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this, planes, emptyPlanes));
    }

    /**
     * Checks values set by the constructor with listener.
     */
    @Test
    void constructor_whenListener_setsListener() {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this);

        assertDefaults(estimator);
        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks values set by the constructor with listener and planes.
     */
    @Test
    void constructor_whenListenerAndPlanes_setsListenerAndPlanes() {
        final var inputPlanes = createEmptyPlanes(MINIMUM_SIZE);
        final var outputPlanes = createEmptyPlanes(MINIMUM_SIZE);

        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this, inputPlanes,
                outputPlanes);

        assertDefaults(estimator);
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks values set by the constructor with quality scores.
     */
    @Test
    void constructor_whenQualityScores_setsQualityScores() {
        final var qualityScores = new double[MINIMUM_SIZE];

        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(qualityScores);

        assertDefaults(estimator);
        assertSame(qualityScores, estimator.getQualityScores());
        assertNull(estimator.getInputPlanes());
        assertNull(estimator.getListener());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks values set by the constructor with listener and quality scores.
     */
    @Test
    void constructor_whenListenerAndQualityScores_setsListenerAndQualityScores() {
        final var qualityScores = new double[MINIMUM_SIZE];

        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this, qualityScores);

        assertDefaults(estimator);
        assertSame(qualityScores, estimator.getQualityScores());
        assertNull(estimator.getInputPlanes());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks values set by the constructor with planes and quality scores.
     */
    @Test
    void constructor_whenPlanesAndQualityScores_setsPlanesAndQualityScores() {
        final var inputPlanes = createEmptyPlanes(MINIMUM_SIZE);
        final var outputPlanes = createEmptyPlanes(MINIMUM_SIZE);
        final var qualityScores = new double[MINIMUM_SIZE];

        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                inputPlanes, outputPlanes, qualityScores);

        assertDefaults(estimator);
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertSame(qualityScores, estimator.getQualityScores());
        assertNull(estimator.getListener());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks values set by the constructor with listener, planes and quality
     * scores.
     */
    @Test
    void constructor_whenListenerPlanesAndQualityScores_setsAllValues() {
        final var inputPlanes = createEmptyPlanes(MINIMUM_SIZE);
        final var outputPlanes = createEmptyPlanes(MINIMUM_SIZE);
        final var qualityScores = new double[MINIMUM_SIZE];

        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this, inputPlanes,
                outputPlanes, qualityScores);

        assertDefaults(estimator);
        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertSame(qualityScores, estimator.getQualityScores());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that constructors with quality scores fail when quality scores
     * are too short or planes are invalid.
     */
    @Test
    void constructor_whenInvalidQualityScoresOrPlanes_throwsIllegalArgumentException() {
        final var planes = createEmptyPlanes(MINIMUM_SIZE);
        final var emptyPlanes = new ArrayList<Plane>();
        final var shortScores = new double[1];
        final var scores = new double[MINIMUM_SIZE];

        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(shortScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this, shortScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(planes, planes, shortScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this, planes, planes,
                        shortScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(planes, emptyPlanes, scores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this, emptyPlanes,
                        emptyPlanes, scores));
    }

    /**
     * Checks that threshold can be set and that invalid values are rejected.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setThreshold_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setThreshold(VALUE);

        assertEquals(VALUE, estimator.getThreshold(), 0.0);
        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    /**
     * Checks that confidence can be set and that invalid values are rejected.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setConfidence_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setConfidence(VALUE);

        assertEquals(VALUE, estimator.getConfidence(), 0.0);
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /**
     * Checks that maximum iterations can be set and that invalid values are
     * rejected.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setMaxIterations_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setMaxIterations(ITERATIONS);

        assertEquals(ITERATIONS, estimator.getMaxIterations());
        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks that planes can be set and that invalid lists are rejected.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setPlanes_whenValidOrInvalid_updatesPlanesOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();
        final var inputPlanes = createEmptyPlanes(MINIMUM_SIZE);
        final var outputPlanes = createEmptyPlanes(MINIMUM_SIZE);

        estimator.setPlanes(inputPlanes, outputPlanes);

        assertSame(inputPlanes, estimator.getInputPlanes());
        assertSame(outputPlanes, estimator.getOutputPlanes());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());

        final var emptyPlanes = new ArrayList<Plane>();
        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(emptyPlanes, emptyPlanes));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPlanes(inputPlanes, emptyPlanes));
    }

    /**
     * Checks that listener can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setListener_whenValid_updatesListener() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks that progress delta can be set and that invalid values are
     * rejected.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setProgressDelta_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setProgressDelta((float) VALUE);

        assertEquals((float) VALUE, estimator.getProgressDelta(), 0.0f);
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /**
     * Checks that seed can be set and cleared.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        // check default value
        assertNull(estimator.getSeed());

        // set new value
        estimator.setSeed(1234L);

        assertEquals(1234L, estimator.getSeed());

        // restore unseeded sampling
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    /**
     * Checks that result refinement flag can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setResultRefined_whenFalse_isResultRefinedReturnsFalse() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setResultRefined(false);

        assertFalse(estimator.isResultRefined());
    }

    /**
     * Checks that covariance kept flag can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setCovarianceKept_whenTrue_isCovarianceKeptReturnsTrue() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setCovarianceKept(true);

        assertTrue(estimator.isCovarianceKept());
    }

    /**
     * Checks that compute and keep inliers flag can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setComputeAndKeepInliersEnabled_whenTrue_isComputeAndKeepInliersEnabledReturnsTrue()
            throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setComputeAndKeepInliersEnabled(true);

        assertTrue(estimator.isComputeAndKeepInliersEnabled());
    }

    /**
     * Checks that compute and keep residuals flag can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setComputeAndKeepResidualsEnabled_whenTrue_isComputeAndKeepResidualsEnabledReturnsTrue()
            throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        estimator.setComputeAndKeepResidualsEnabled(true);

        assertTrue(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that quality scores can be set, that the estimator becomes ready
     * once planes and quality scores have the same size, and that too short
     * quality scores are rejected.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setQualityScores_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(
                createEmptyPlanes(MINIMUM_SIZE), createEmptyPlanes(MINIMUM_SIZE));
        assertFalse(estimator.isReady());
        final var qualityScores = new double[MINIMUM_SIZE];

        estimator.setQualityScores(qualityScores);

        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(new double[1]));

        estimator.setQualityScores(new double[MINIMUM_SIZE + 1]);
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that estimation fails when no planes have been provided.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks that estimation fails when every sample of planes is degenerate
     * (all input planes are equal).
     *
     * @throws LockedException never happens.
     */
    @Test
    void estimate_whenPlanesAreDegenerate_throwsRobustEstimatorException() throws LockedException {
        final var planes = new ArrayList<Plane>();
        for (var i = 0; i < NUM_PLANES; i++) {
            planes.add(new Plane(1.0, 0.0, 0.0, 1.0));
        }
        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(planes, planes,
                new double[NUM_PLANES]);
        estimator.setResultRefined(false);

        assertThrows(RobustEstimatorException.class, estimator::estimate);
    }

    /**
     * Checks that estimation without refinement discards outliers and
     * recovers the ground truth transformation without modifying provided
     * planes.
     *
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if estimation fails.
     */
    @Test
    void estimate_whenRefinementIsDisabled_returnsAccurateEstimate() throws LockedException, NotReadyException,
            RobustEstimatorException {
        for (var t = 0; t < TIMES; t++) {
            final var data = createData(SEED + t);
            final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this,
                    data.inputPlanes(), data.outputPlanesWithError(), data.qualityScores());
            estimator.setThreshold(THRESHOLD);
            estimator.setResultRefined(false);

            final var result = estimateAndCheckNotifications(estimator, data);

            assertTransformation(data, result);
            assertNull(estimator.getCovariance());
        }
    }

    /**
     * Checks that estimation with refinement and covariance discards
     * outliers, keeps inliers data and covariance, and recovers the ground
     * truth transformation.
     *
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if estimation fails.
     */
    @Test
    void estimate_whenRefinementAndCovarianceAreEnabled_returnsAccurateEstimateAndCovariance()
            throws LockedException, NotReadyException, RobustEstimatorException {
        for (var t = 0; t < TIMES; t++) {
            final var data = createData(SEED + t);
            final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this,
                    data.inputPlanes(), data.outputPlanesWithError(), data.qualityScores());
            estimator.setThreshold(THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);

            final var result = estimateAndCheckNotifications(estimator, data);

            assertTransformation(data, result);
            assertInliersData(estimator, data);
            final var covariance = estimator.getCovariance();
            assertNotNull(covariance);
            assertEquals(NUM_PARAMS, covariance.getRows());
            assertEquals(NUM_PARAMS, covariance.getColumns());
        }
    }

    /**
     * Checks that estimation with refinement but without covariance recovers
     * the ground truth transformation and does not keep covariance.
     *
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if estimation fails.
     */
    @Test
    void estimate_whenRefinementIsEnabledWithoutCovariance_returnsAccurateEstimate() throws LockedException,
            NotReadyException, RobustEstimatorException {
        for (var t = 0; t < TIMES; t++) {
            final var data = createData(SEED + t);
            final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this,
                    data.inputPlanes(), data.outputPlanesWithError(), data.qualityScores());
            estimator.setThreshold(THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(false);

            final var result = estimateAndCheckNotifications(estimator, data);

            assertTransformation(data, result);
            assertNotNull(estimator.getInliersData());
            assertNull(estimator.getCovariance());
        }
    }

    /**
     * Checks that estimators using the same seed and data return exactly the same result, and that repeated
     * estimations with the same estimator also do.
     *
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if estimation fails.
     */
    @Test
    void estimate_whenSeeded_returnsSameResult() throws LockedException, NotReadyException,
            RobustEstimatorException {
        final var data = createData(SEED);

        // inliers carry small noise so that different sample subsets give measurably different solutions, and
        // samples are normalized because refiners normalize them in place
        perturbAndNormalize(data.inputPlanes(), data.outputPlanesWithError(), THRESHOLD / 10.0,
            new Random(DATA_SEED + 1));

        final var estimator1 = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this,
                data.inputPlanes(), data.outputPlanesWithError(), data.qualityScores());
        estimator1.setThreshold(THRESHOLD);
        estimator1.setSeed(ESTIMATOR_SEED);
        estimator1.setComputeAndKeepInliersEnabled(true);

        final var estimator2 = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this,
                data.inputPlanes(), data.outputPlanesWithError(), data.qualityScores());
        estimator2.setThreshold(THRESHOLD);
        estimator2.setSeed(ESTIMATOR_SEED);
        estimator2.setComputeAndKeepInliersEnabled(true);

        assertEquals(ESTIMATOR_SEED, estimator1.getSeed());

        final var result1 = estimator1.estimate();
        final var inliers1 = (BitSet) estimator1.getInliersData().getInliers().clone();
        final var result2 = estimator1.estimate();
        final var inliers2 = (BitSet) estimator1.getInliersData().getInliers().clone();
        final var result3 = estimator2.estimate();
        final var inliers3 = (BitSet) estimator2.getInliersData().getInliers().clone();

        final var buffer1 = result1.asMatrix().getBuffer();
        assertArrayEquals(buffer1, result2.asMatrix().getBuffer(), 0.0);
        assertArrayEquals(buffer1, result3.asMatrix().getBuffer(), 0.0);
        assertEquals(inliers1, inliers2);
        assertEquals(inliers1, inliers3);

        // without refinement the result depends on the sampled subsets, so a seed that is not forwarded to the
        // sampler would be detected
        final var unrefinedEstimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this,
                data.inputPlanes(), data.outputPlanesWithError(), data.qualityScores());
        unrefinedEstimator.setThreshold(THRESHOLD);
        unrefinedEstimator.setResultRefined(false);
        unrefinedEstimator.setSeed(ESTIMATOR_SEED);
        final var unrefinedBuffer = unrefinedEstimator.estimate().asMatrix().getBuffer();

        var anyDifferent = false;
        for (var k = 1; k <= SEED_VARIATIONS; k++) {
            final var otherEstimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this,
                    data.inputPlanes(), data.outputPlanesWithError(), data.qualityScores());
            otherEstimator.setThreshold(THRESHOLD);
            otherEstimator.setResultRefined(false);
            otherEstimator.setSeed(ESTIMATOR_SEED + k);
            if (!Arrays.equals(unrefinedBuffer, otherEstimator.estimate().asMatrix().getBuffer())) {
                anyDifferent = true;
                break;
            }
        }
        assertTrue(anyDifferent);
    }

    /**
     * Checks that estimation of the 6 faces of a box (a symmetric configuration, since any sample of three mutually
     * orthogonal faces admits 4 transformations consistent with it, and each wrong one also fits the opposite face
     * of its unflipped axis) returns the transformation consistent with every face, discarding outliers.
     * The data set is chosen so that the test is deterministic in practice although samples are random:
     * <ul>
     *     <li>2 outliers keep wrong hypotheses (fitting 4 of 8 planes) below half the data, so that median based
     *     methods can tell them apart from the true one (fitting 6 of 8 planes).</li>
     *     <li>Only samples with one face of each axis are non-degenerate (8 of 56). Since adaptive iteration counts
     *     assume that every all-inlier sample yields the true model, a high confidence is used to draw enough
     *     samples.</li>
     * </ul>
     *
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if estimation fails.
     */
    @Test
    void estimate_whenPlanesAreBoxFaces_returnsTransformationConsistentWithAllFaces() throws LockedException,
            NotReadyException, RobustEstimatorException {
        final var transformation = new EuclideanTransformation3D(
                new Quaternion(new double[]{0.0, 0.0, 1.0}, Math.PI / 2.0), new double[]{1.0, -2.0, 0.5});
        final var inputPlanes = createBoxPlanes();
        final var outputPlanes = new ArrayList<Plane>();
        for (final var inputPlane : inputPlanes) {
            final var outputPlane = new Plane();
            transformation.transform(new Plane(inputPlane.asArray()), outputPlane);
            outputPlanes.add(outputPlane);
        }

        // outliers: correspondences not related by the transformation
        inputPlanes.add(new Plane(1.0, 2.0, 3.0, 4.0));
        outputPlanes.add(new Plane(0.3, -1.0, 2.0, 5.0));
        inputPlanes.add(new Plane(-2.0, 1.0, 0.5, -1.0));
        outputPlanes.add(new Plane(1.0, 1.0, -1.0, 2.0));

        final var estimator = new PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator(this,
                inputPlanes, outputPlanes, createBoxQualityScores());
        estimator.setThreshold(THRESHOLD);
        estimator.setConfidence(BOX_CONFIDENCE);
        estimator.setResultRefined(false);

        final var result = estimator.estimate();

        for (var i = 0; i < inputPlanes.size(); i++) {
            final var transformed = new Plane();
            result.transform(new Plane(inputPlanes.get(i).asArray()), transformed);
            final var residual = residual(outputPlanes.get(i), transformed);
            if (i < BOX_FACES) {
                assertTrue(residual < THRESHOLD);
            } else {
                assertTrue(residual > MIN_OUTLIER_RESIDUAL);
            }
        }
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

    /**
     * Creates the 6 faces of a unit box with one corner at the origin. Its symmetric configuration makes every
     * sample of three mutually orthogonal faces admit several valid transformations.
     *
     * @return modifiable list of planes of the box faces.
     */
    private static List<Plane> createBoxPlanes() {
        final var result = new ArrayList<Plane>();
        result.add(new Plane(1.0, 0.0, 0.0, 0.0));
        result.add(new Plane(1.0, 0.0, 0.0, -1.0));
        result.add(new Plane(0.0, 1.0, 0.0, 0.0));
        result.add(new Plane(0.0, 1.0, 0.0, -1.0));
        result.add(new Plane(0.0, 0.0, 1.0, 0.0));
        result.add(new Plane(0.0, 0.0, 1.0, -1.0));
        return result;
    }

    /**
     * Creates equal quality scores for the planes of a box and its outliers, so that sampling is not biased.
     *
     * @return quality scores.
     */
    private static double[] createBoxQualityScores() {
        final var result = new double[BOX_FACES + 2];
        Arrays.fill(result, 1.0);
        return result;
    }

    /**
     * Asserts default values of provided estimator.
     *
     * @param estimator estimator to be checked.
     */
    private static void assertDefaults(
            final PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator estimator) {
        assertEquals(PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator.DEFAULT_THRESHOLD,
                estimator.getThreshold(), 0.0);
        assertEquals(PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.DEFAULT_CONFIDENCE,
                estimator.getConfidence(), 0.0);
        assertEquals(PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.DEFAULT_MAX_ITERATIONS,
                estimator.getMaxIterations());
        assertEquals(PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.DEFAULT_PROGRESS_DELTA,
                estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Estimates a transformation, checks that listener was notified and that
     * provided planes were not modified.
     *
     * @param estimator estimator to be used.
     * @param data      test data.
     * @return estimated transformation.
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if estimation fails.
     */
    private EuclideanTransformation3D estimateAndCheckNotifications(
            final PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator estimator, final TestData data)
            throws LockedException, NotReadyException, RobustEstimatorException {
        reset();
        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        final var inputCopies = copyPlanes(data.inputPlanes());
        final var outputCopies = copyPlanes(data.outputPlanesWithError());

        final var result = estimator.estimate();

        assertEquals(1, estimateStart);
        assertEquals(1, estimateEnd);
        assertTrue(estimateNextIteration > 0);
        assertTrue(estimateProgressChange >= 0);
        assertFalse(estimator.isLocked());
        assertPlanesEqual(inputCopies, data.inputPlanes());
        assertPlanesEqual(outputCopies, data.outputPlanesWithError());
        return result;
    }

    /**
     * Asserts that estimated transformation matches the ground truth and maps
     * every inlier input plane onto its output plane.
     *
     * @param data   test data.
     * @param result estimated transformation.
     */
    private static void assertTransformation(final TestData data, final EuclideanTransformation3D result) {
        final var expected = data.transformation();
        assertArrayEquals(expected.getTranslation(), result.getTranslation(), ABSOLUTE_ERROR);
        assertTrue(expected.getRotation().asInhomogeneousMatrix().equals(
                result.getRotation().asInhomogeneousMatrix(), ABSOLUTE_ERROR));

        for (var i = 0; i < NUM_PLANES; i++) {
            if (!data.outliers().get(i)) {
                final var transformed = new Plane();
                result.transform(new Plane(data.inputPlanes().get(i).asArray()), transformed);
                assertTrue(residual(data.outputPlanesWithError().get(i), transformed) < THRESHOLD);
            }
        }
    }

    /**
     * Asserts that inliers and residuals found by the estimator match the
     * generated outliers.
     *
     * @param estimator estimator that has already estimated a transformation.
     * @param data      test data.
     */
    private static void assertInliersData(
            final PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator estimator, final TestData data) {
        final var inliersData = estimator.getInliersData();
        assertNotNull(inliersData);
        final var inliers = inliersData.getInliers();
        final var residuals = inliersData.getResiduals();
        assertNotNull(inliers);
        assertNotNull(residuals);
        assertEquals(NUM_PLANES, residuals.length);
        assertEquals(NUM_PLANES - data.outliers().cardinality(), inliersData.getNumInliers());
        for (var i = 0; i < NUM_PLANES; i++) {
            final var outlier = data.outliers().get(i);
            assertEquals(!outlier, inliers.get(i));
            assertEquals(!outlier, residuals[i] < THRESHOLD);
        }
    }

    /**
     * Creates a list of default planes.
     *
     * @param size number of planes.
     * @return list of planes.
     */
    private static List<Plane> createEmptyPlanes(final int size) {
        final var result = new ArrayList<Plane>();
        for (var i = 0; i < size; i++) {
            result.add(new Plane());
        }
        return result;
    }

    /**
     * Creates random test data containing exact inliers and outliers far away
     * from the data.
     *
     * @param seed seed for the random generator.
     * @return test data.
     */
    private static TestData createData(final long seed) {
        final var randomizer = new UniformRandomizer(new Random(seed));
        final var rotation = new Quaternion(randomizer.nextDouble(MIN_ANGLE, MAX_ANGLE),
                randomizer.nextDouble(MIN_ANGLE, MAX_ANGLE), randomizer.nextDouble(MIN_ANGLE, MAX_ANGLE));
        final var translation = new double[EuclideanTransformation3D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var transformation = new EuclideanTransformation3D(rotation, translation);

        final var inputPlanes = new ArrayList<Plane>();
        final var outputPlanesWithError = new ArrayList<Plane>();
        final var outliers = new BitSet(NUM_PLANES);
        final var qualityScores = new double[NUM_PLANES];
        for (var i = 0; i < NUM_PLANES; i++) {
            final var inputPlane = createRandomPlane(randomizer);
            final var outputPlane = new Plane();
            transformation.transform(new Plane(inputPlane.asArray()), outputPlane);

            final Plane outputPlaneWithError;
            if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIER) {
                // outlier far away from the data
                Plane outlier;
                do {
                    outlier = createRandomPlane(randomizer);
                } while (residual(outputPlane, outlier) < MIN_OUTLIER_RESIDUAL);
                outputPlaneWithError = outlier;
                outliers.set(i);
                qualityScores[i] = randomizer.nextDouble(MIN_OUTLIER_QUALITY, MAX_OUTLIER_QUALITY);
            } else {
                // exact inlier, with random homogeneous sign
                final var sign = randomizer.nextBoolean() ? -1.0 : 1.0;
                outputPlaneWithError = new Plane(sign * outputPlane.getA(), sign * outputPlane.getB(),
                        sign * outputPlane.getC(), sign * outputPlane.getD());
                qualityScores[i] = randomizer.nextDouble(MAX_OUTLIER_QUALITY, MAX_INLIER_QUALITY);
            }

            inputPlanes.add(inputPlane);
            outputPlanesWithError.add(outputPlaneWithError);
        }

        return new TestData(transformation, inputPlanes, outputPlanesWithError, outliers, qualityScores);
    }

    /**
     * Creates a random plane.
     *
     * @param randomizer randomizer to be used.
     * @return a random plane.
     */
    private static Plane createRandomPlane(final UniformRandomizer randomizer) {
        return new Plane(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
    }

    /**
     * Computes algebraic residual {@code 1 - |p1 · p2|} on normalized copies
     * of provided planes.
     *
     * @param plane1 first plane.
     * @param plane2 second plane.
     * @return residual.
     */
    private static double residual(final Plane plane1, final Plane plane2) {
        return 1.0 - Math.abs(new Plane(plane1.asArray()).dotProduct(new Plane(plane2.asArray())));
    }

    /**
     * Creates copies of provided planes.
     *
     * @param planes planes to be copied.
     * @return copies.
     */
    private static List<Plane> copyPlanes(final List<Plane> planes) {
        final var result = new ArrayList<Plane>();
        for (final var plane : planes) {
            result.add(new Plane(plane.asArray()));
        }
        return result;
    }

    /**
     * Asserts that provided lists contain planes with exactly the same
     * parameters.
     *
     * @param expected expected planes.
     * @param actual   actual planes.
     */
    private static void assertPlanesEqual(final List<Plane> expected, final List<Plane> actual) {
        assertEquals(expected.size(), actual.size());
        for (var i = 0; i < expected.size(); i++) {
            assertArrayEquals(expected.get(i).asArray(), actual.get(i).asArray(), 0.0);
        }
    }

    /**
     * Resets listener counters.
     */
    private void reset() {
        estimateStart = 0;
        estimateEnd = 0;
        estimateNextIteration = 0;
        estimateProgressChange = 0;
    }

    /**
     * Checks that estimator is locked and that no setting can be modified.
     *
     * @param estimator estimator to be checked.
     */
    private static void checkLocked(final PROSACPlaneCorrespondenceEuclideanTransformation3DRobustEstimator estimator) {
        final var planes = new ArrayList<Plane>();
        assertTrue(estimator.isLocked());
        assertThrows(LockedException.class, () -> estimator.setPlanes(planes, planes));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta((float) VALUE));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setThreshold(VALUE));
        assertThrows(LockedException.class, () -> estimator.setConfidence(VALUE));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(true));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepInliersEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepResidualsEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setQualityScores(null));
        assertThrows(LockedException.class, estimator::estimate);
    }

    /**
     * Test data.
     *
     * @param transformation        ground truth transformation.
     * @param inputPlanes           input planes.
     * @param outputPlanesWithError output planes, containing exact inliers and
     *                              outliers far away from the data.
     * @param outliers              set indicating which correspondences are
     *                              outliers.
     * @param qualityScores         quality scores of each correspondence
     *                              (inliers have larger scores than outliers).
     */
    private record TestData(EuclideanTransformation3D transformation, List<Plane> inputPlanes,
                            List<Plane> outputPlanesWithError, BitSet outliers, double[] qualityScores) {
    }
}
