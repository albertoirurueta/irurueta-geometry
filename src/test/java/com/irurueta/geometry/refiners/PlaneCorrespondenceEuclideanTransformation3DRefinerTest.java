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
package com.irurueta.geometry.refiners;

import com.irurueta.geometry.EuclideanTransformation3D;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.RANSACPlaneCorrespondenceAffineTransformation3DRobustEstimator;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link PlaneCorrespondenceEuclideanTransformation3DRefiner}.
 * Random data is generated with fixed seeds so that tests are deterministic.
 */
class PlaneCorrespondenceEuclideanTransformation3DRefinerTest
        implements RefinerListener<EuclideanTransformation3D> {

    /**
     * Seed used to generate deterministic random data.
     */
    private static final long SEED = 80L;

    /**
     * Number of plane correspondences used on each test.
     */
    private static final int NUM_PLANES = 30;

    /**
     * Minimum value of random plane parameters and translation coordinates.
     */
    private static final double MIN_RANDOM_VALUE = -1.0;

    /**
     * Maximum value of random plane parameters and translation coordinates.
     */
    private static final double MAX_RANDOM_VALUE = 1.0;

    /**
     * Minimum value of random refinement standard deviation.
     */
    private static final double MIN_SCALE = 0.5;

    /**
     * Maximum value of random refinement standard deviation.
     */
    private static final double MAX_SCALE = 2.0;

    /**
     * Minimum random euler angle expressed in radians.
     */
    private static final double MIN_ANGLE = -Math.PI;

    /**
     * Maximum random euler angle expressed in radians.
     */
    private static final double MAX_ANGLE = Math.PI;

    /**
     * Amount of perturbation added to the ground truth transformation to
     * obtain the initial estimation.
     */
    private static final double PERTURBATION = 1e-2;

    /**
     * Standard deviation used for refinement.
     */
    private static final double REFINEMENT_STANDARD_DEVIATION = 1e-6;

    /**
     * Number of parameters of a 3D Euclidean transformation refinement
     * (quaternion and translation).
     */
    private static final int NUM_PARAMS = 7;

    /**
     * Absolute error used to compare transformations.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Number of times refinement start has been notified.
     */
    private int refineStart;

    /**
     * Number of times refinement end has been notified.
     */
    private int refineEnd;

    /**
     * Value of last notified error decreased flag.
     */
    private boolean lastErrorDecreased;

    /**
     * Called when refinement starts. Checks that refiner is locked.
     *
     * @param refiner           refiner raising the event.
     * @param initialEstimation initial estimation.
     */
    @Override
    public void onRefineStart(final Refiner<EuclideanTransformation3D> refiner,
                              final EuclideanTransformation3D initialEstimation) {
        refineStart++;
        checkLocked((PlaneCorrespondenceEuclideanTransformation3DRefiner) refiner);
    }

    /**
     * Called when refinement ends. Checks that refiner is locked.
     *
     * @param refiner           refiner raising the event.
     * @param initialEstimation initial estimation.
     * @param result            refined estimation.
     * @param errorDecreased    true if error decreased.
     */
    @Override
    public void onRefineEnd(final Refiner<EuclideanTransformation3D> refiner,
                            final EuclideanTransformation3D initialEstimation,
                            final EuclideanTransformation3D result, final boolean errorDecreased) {
        refineEnd++;
        lastErrorDecreased = errorDecreased;
        checkLocked((PlaneCorrespondenceEuclideanTransformation3DRefiner) refiner);
    }

    /**
     * Checks the default refinement standard deviation constant.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(1e-6, PlaneCorrespondenceEuclideanTransformation3DRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION,
                0.0);
    }

    /**
     * Checks that the empty constructor sets default values.
     */
    @Test
    void constructor_whenEmpty_setsDefaultValues() {
        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner();

        assertEquals(PlaneCorrespondenceEuclideanTransformation3DRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION,
                refiner.getRefinementStandardDeviation(), 0.0);
        assertNull(refiner.getSamples1());
        assertNull(refiner.getSamples2());
        assertFalse(refiner.isReady());
        assertNull(refiner.getInliers());
        assertNull(refiner.getResiduals());
        assertEquals(0, refiner.getNumInliers());
        assertEquals(0, refiner.getTotalSamples());
        assertNull(refiner.getInitialEstimation());
        assertFalse(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());
    }

    /**
     * Checks that the constructor taking inliers, residuals and number of
     * inliers sets provided values.
     */
    @Test
    void constructor_whenInliersAndResidualsProvided_setsExpectedValues() {
        final var data = createData(new Random(SEED), false);
        final var inliers = createAllInliers();
        final var residuals = new double[NUM_PLANES];

        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner(data.initialEstimation(), true,
                inliers, residuals, NUM_PLANES, data.inputPlanes(), data.outputPlanes(),
                REFINEMENT_STANDARD_DEVIATION);

        assertEquals(REFINEMENT_STANDARD_DEVIATION, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(data.inputPlanes(), refiner.getSamples1());
        assertSame(data.outputPlanes(), refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(NUM_PLANES, refiner.getNumInliers());
        assertEquals(NUM_PLANES, refiner.getTotalSamples());
        assertSame(data.initialEstimation(), refiner.getInitialEstimation());
        assertTrue(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());
    }

    /**
     * Checks that the constructor taking inliers data sets provided values.
     *
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if robust estimation fails.
     */
    @Test
    void constructor_whenInliersDataProvided_setsExpectedValues()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var data = createData(new Random(SEED), false);
        final var inliersData = createInliersData(data);

        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner(data.initialEstimation(), true,
                inliersData, data.inputPlanes(), data.outputPlanes(), REFINEMENT_STANDARD_DEVIATION);

        assertEquals(REFINEMENT_STANDARD_DEVIATION, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(data.inputPlanes(), refiner.getSamples1());
        assertSame(data.outputPlanes(), refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliersData.getInliers(), refiner.getInliers());
        assertSame(inliersData.getResiduals(), refiner.getResiduals());
        assertEquals(inliersData.getNumInliers(), refiner.getNumInliers());
        assertEquals(NUM_PLANES, refiner.getTotalSamples());
        assertSame(data.initialEstimation(), refiner.getInitialEstimation());
        assertTrue(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());
    }

    /**
     * Checks that a listener can be set.
     */
    @Test
    void setListener_whenValid_getListenerReturnsSameValue() {
        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner();

        refiner.setListener(this);

        assertSame(this, refiner.getListener());
    }

    /**
     * Checks that refinement standard deviation can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setRefinementStandardDeviation_whenNotLocked_getRefinementStandardDeviationReturnsSameValue()
            throws LockedException {
        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner();
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var refinementStandardDeviation = randomizer.nextDouble(MIN_SCALE, MAX_SCALE);

        refiner.setRefinementStandardDeviation(refinementStandardDeviation);

        assertEquals(refinementStandardDeviation, refiner.getRefinementStandardDeviation(), 0.0);
    }

    /**
     * Checks that input planes can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setSamples1_whenNotLocked_getSamples1ReturnsSameValue() throws LockedException {
        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner();
        final var samples1 = new ArrayList<Plane>();

        refiner.setSamples1(samples1);

        assertSame(samples1, refiner.getSamples1());
    }

    /**
     * Checks that output planes can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setSamples2_whenNotLocked_getSamples2ReturnsSameValue() throws LockedException {
        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner();
        final var samples2 = new ArrayList<Plane>();

        refiner.setSamples2(samples2);

        assertSame(samples2, refiner.getSamples2());
    }

    /**
     * Checks that initial estimation can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setInitialEstimation_whenNotLocked_getInitialEstimationReturnsSameValue() throws LockedException {
        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner();
        final var transformation = new EuclideanTransformation3D();

        refiner.setInitialEstimation(transformation);

        assertSame(transformation, refiner.getInitialEstimation());
    }

    /**
     * Checks that the covariance kept flag can be set.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setCovarianceKept_whenTrue_isCovarianceKeptReturnsTrue() throws LockedException {
        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner();

        refiner.setCovarianceKept(true);

        assertTrue(refiner.isCovarianceKept());
    }

    /**
     * Checks that refinement fails when refiner is not ready.
     */
    @Test
    void refine_whenNotReady_throwsNotReadyException() {
        final var refiner = new PlaneCorrespondenceEuclideanTransformation3DRefiner();
        final var result = new EuclideanTransformation3D();

        assertFalse(refiner.isReady());
        assertThrows(NotReadyException.class, () -> refiner.refine(result));
        assertThrows(NotReadyException.class, refiner::refine);
    }

    /**
     * Checks that refining a perturbed estimation lowers the total residual,
     * notifies the listener and does not keep covariance when not requested.
     *
     * @throws LockedException   never happens.
     * @throws NotReadyException never happens.
     * @throws RefinerException  never happens.
     */
    @Test
    void refine_whenPerturbedEstimation_lowersTotalResidual()
            throws LockedException, NotReadyException, RefinerException {
        final var data = createData(new Random(SEED), false);
        final var refiner = createRefiner(data, false);
        refiner.setListener(this);
        final var result = new EuclideanTransformation3D();
        final var initialTotalResidual = totalResidual(data.initialEstimation(), data);
        reset();

        final var improved = refiner.refine(result);

        assertTrue(improved);
        assertTrue(totalResidual(result, data) < initialTotalResidual);
        assertEquals(1, refineStart);
        assertEquals(1, refineEnd);
        assertTrue(lastErrorDecreased);
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
    }

    /**
     * Checks that refinement also lowers the total residual when output planes
     * have random homogeneous sign flips.
     *
     * @throws LockedException   never happens.
     * @throws NotReadyException never happens.
     * @throws RefinerException  never happens.
     */
    @Test
    void refine_whenOutputPlanesHaveFlippedSigns_lowersTotalResidual()
            throws LockedException, NotReadyException, RefinerException {
        final var data = createData(new Random(SEED + 1), true);
        final var refiner = createRefiner(data, false);
        final var result = new EuclideanTransformation3D();
        final var initialTotalResidual = totalResidual(data.initialEstimation(), data);

        final var improved = refiner.refine(result);

        assertTrue(improved);
        assertTrue(totalResidual(result, data) < initialTotalResidual);
    }

    /**
     * Checks that covariance is kept after refinement when requested.
     *
     * @throws LockedException   never happens.
     * @throws NotReadyException never happens.
     * @throws RefinerException  never happens.
     */
    @Test
    void refine_whenCovarianceKept_storesCovariance() throws LockedException, NotReadyException, RefinerException {
        final var data = createData(new Random(SEED), false);
        final var refiner = createRefiner(data, true);

        final var result = new EuclideanTransformation3D();
        final var improved = refiner.refine(result);

        assertTrue(improved);
        final var covariance = refiner.getCovariance();
        assertNotNull(covariance);
        assertEquals(NUM_PARAMS, covariance.getRows());
        assertEquals(NUM_PARAMS, covariance.getColumns());

        // covariance has been propagated through quaternion normalization, so
        // it has no variance along the (unobservable) quaternion norm
        final var q = result.getRotation().toQuaternion();
        q.normalize();
        final var unitQuaternion = new double[]{q.getA(), q.getB(), q.getC(), q.getD()};
        var normVariance = 0.0;
        var maxVariance = 0.0;
        for (var i = 0; i < unitQuaternion.length; i++) {
            maxVariance = Math.max(maxVariance, Math.abs(covariance.getElementAt(i, i)));
            for (var j = 0; j < unitQuaternion.length; j++) {
                normVariance += unitQuaternion[i] * covariance.getElementAt(i, j) * unitQuaternion[j];
            }
        }
        assertEquals(0.0, normVariance, ABSOLUTE_ERROR * Math.max(1.0, maxVariance));
    }

    /**
     * Checks that both refine overloads return the same result.
     *
     * @throws LockedException   never happens.
     * @throws NotReadyException never happens.
     * @throws RefinerException  never happens.
     */
    @Test
    void refine_whenNoResultProvided_returnsSameResultAsOverload()
            throws LockedException, NotReadyException, RefinerException {
        final var data = createData(new Random(SEED), false);
        final var refiner = createRefiner(data, false);
        refiner.setListener(this);
        final var result1 = new EuclideanTransformation3D();
        reset();

        refiner.refine(result1);
        final var result2 = refiner.refine();

        assertEquals(2, refineStart);
        assertEquals(2, refineEnd);
        assertTrue(result1.asMatrix().equals(result2.asMatrix(), ABSOLUTE_ERROR));
    }

    /**
     * Checks that refinement does not modify provided planes.
     *
     * @throws LockedException   never happens.
     * @throws NotReadyException never happens.
     * @throws RefinerException  never happens.
     */
    @Test
    void refine_whenPlanesNotNormalized_doesNotModifyPlanes()
            throws LockedException, NotReadyException, RefinerException {
        final var data = createData(new Random(SEED), false);
        final var inputCopies = copyPlanes(data.inputPlanes());
        final var outputCopies = copyPlanes(data.outputPlanes());
        final var refiner = createRefiner(data, false);

        refiner.refine(new EuclideanTransformation3D());

        for (var i = 0; i < NUM_PLANES; i++) {
            assertArrayEquals(inputCopies.get(i).asArray(), data.inputPlanes().get(i).asArray(), 0.0);
            assertArrayEquals(outputCopies.get(i).asArray(), data.outputPlanes().get(i).asArray(), 0.0);
        }
    }

    /**
     * Checks that refinement does not modify the quaternion of the initial
     * estimation, even when it is not normalized.
     *
     * @throws LockedException   never happens.
     * @throws NotReadyException never happens.
     * @throws RefinerException  never happens.
     */
    @Test
    void refine_whenInitialQuaternionNotNormalized_doesNotModifyInitialQuaternion()
            throws LockedException, NotReadyException, RefinerException {
        final var data = createData(new Random(SEED), false);
        final var quaternion = new Quaternion(2.0, 0.5, -0.25, 1.0);
        data.initialEstimation().setRotation(quaternion);
        final var refiner = createRefiner(data, false);

        refiner.refine(new EuclideanTransformation3D());

        assertEquals(2.0, quaternion.getA(), 0.0);
        assertEquals(0.5, quaternion.getB(), 0.0);
        assertEquals(-0.25, quaternion.getC(), 0.0);
        assertEquals(1.0, quaternion.getD(), 0.0);
    }

    /**
     * Checks that when refinement fails because of an unchecked exception
     * (a null inlier plane), a RefinerException is thrown (as done by the
     * other refiners), the refine end event is not notified and the refiner
     * is unlocked.
     */
    @Test
    void refine_whenRuntimeExceptionOccurs_throwsRefinerException() {
        final var data = createData(new Random(SEED), false);
        data.outputPlanes().set(0, null);
        final var refiner = createRefiner(data, true);
        refiner.setListener(this);
        final var result = new EuclideanTransformation3D();
        reset();

        assertThrows(RefinerException.class, () -> refiner.refine(result));

        assertEquals(1, refineStart);
        assertEquals(0, refineEnd);
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
    }

    /**
     * Creates random test data: a random Euclidean transformation, random input
     * planes, the transformed output planes and a perturbed initial
     * estimation.
     *
     * @param random    random generator.
     * @param flipSigns true to randomly flip the homogeneous sign of output
     *                  planes.
     * @return test data.
     */
    private static TestData createData(final Random random, final boolean flipSigns) {
        final var randomizer = new UniformRandomizer(random);

        final var roll = randomizer.nextDouble(MIN_ANGLE, MAX_ANGLE);
        final var pitch = randomizer.nextDouble(MIN_ANGLE, MAX_ANGLE) / 2.0;
        final var yaw = randomizer.nextDouble(MIN_ANGLE, MAX_ANGLE);
        final var rotation = new Quaternion(roll, pitch, yaw);
        final var translation = new double[EuclideanTransformation3D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var transformation = new EuclideanTransformation3D(rotation, translation);

        final List<Plane> inputPlanes = new ArrayList<>();
        final List<Plane> outputPlanes = new ArrayList<>();
        for (var i = 0; i < NUM_PLANES; i++) {
            final var inputPlane = new Plane(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var outputPlane = new Plane();
            transformation.transform(new Plane(inputPlane.asArray()), outputPlane);
            final var sign = flipSigns && randomizer.nextBoolean() ? -1.0 : 1.0;
            outputPlanes.add(new Plane(sign * outputPlane.getA(), sign * outputPlane.getB(),
                    sign * outputPlane.getC(), sign * outputPlane.getD()));
            inputPlanes.add(inputPlane);
        }

        final var perturbedRotation = new Quaternion(roll + PERTURBATION, pitch - PERTURBATION,
                yaw + PERTURBATION);
        final var perturbedTranslation = new double[EuclideanTransformation3D.NUM_TRANSLATION_COORDS];
        for (var i = 0; i < perturbedTranslation.length; i++) {
            perturbedTranslation[i] = translation[i] + PERTURBATION;
        }
        final var initialEstimation = new EuclideanTransformation3D(perturbedRotation, perturbedTranslation);

        return new TestData(inputPlanes, outputPlanes, initialEstimation);
    }

    /**
     * Creates a refiner using all provided planes as inliers.
     *
     * @param data           test data.
     * @param keepCovariance true to keep covariance.
     * @return a refiner.
     */
    private static PlaneCorrespondenceEuclideanTransformation3DRefiner createRefiner(
            final TestData data, final boolean keepCovariance) {
        return new PlaneCorrespondenceEuclideanTransformation3DRefiner(data.initialEstimation(), keepCovariance,
                createAllInliers(), new double[NUM_PLANES], NUM_PLANES, data.inputPlanes(), data.outputPlanes(),
                REFINEMENT_STANDARD_DEVIATION);
    }

    /**
     * Creates a set marking all planes as inliers.
     *
     * @return set of inliers.
     */
    private static BitSet createAllInliers() {
        final var inliers = new BitSet(NUM_PLANES);
        inliers.set(0, NUM_PLANES);
        return inliers;
    }

    /**
     * Obtains inliers data from a robust estimator run on provided
     * (outlier-free) data.
     *
     * @param data test data.
     * @return inliers data.
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if robust estimation fails.
     */
    private static InliersData createInliersData(final TestData data)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = new RANSACPlaneCorrespondenceAffineTransformation3DRobustEstimator(
                copyPlanes(data.inputPlanes()), copyPlanes(data.outputPlanes()));
        estimator.setComputeAndKeepInliersEnabled(true);
        estimator.setComputeAndKeepResidualsEnabled(true);
        estimator.setResultRefined(false);
        assertNotNull(estimator.estimate());
        return estimator.getInliersData();
    }

    /**
     * Creates copies of provided planes.
     *
     * @param planes planes to be copied.
     * @return copies.
     */
    private static List<Plane> copyPlanes(final List<Plane> planes) {
        final List<Plane> result = new ArrayList<>();
        for (final var plane : planes) {
            result.add(new Plane(plane.asArray()));
        }
        return result;
    }

    /**
     * Computes total algebraic residual {@code 1 - |out · T(in)|} of provided
     * transformation on normalized copies of provided planes.
     *
     * @param transformation transformation to be evaluated.
     * @param data           test data.
     * @return total residual.
     */
    private static double totalResidual(final EuclideanTransformation3D transformation, final TestData data) {
        var result = 0.0;
        for (var i = 0; i < NUM_PLANES; i++) {
            final var transformed = new Plane();
            transformation.transform(new Plane(data.inputPlanes().get(i).asArray()), transformed);
            final var output = new Plane(data.outputPlanes().get(i).asArray());
            result += 1.0 - Math.abs(output.dotProduct(transformed));
        }
        return result;
    }

    /**
     * Resets listener counters.
     */
    private void reset() {
        refineStart = 0;
        refineEnd = 0;
        lastErrorDecreased = false;
    }

    /**
     * Checks that refiner is locked and that no setting can be modified.
     *
     * @param refiner refiner to be checked.
     */
    private static void checkLocked(final PlaneCorrespondenceEuclideanTransformation3DRefiner refiner) {
        assertTrue(refiner.isLocked());
        assertThrows(LockedException.class, () -> refiner.setInitialEstimation(null));
        assertThrows(LockedException.class, () -> refiner.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> refiner.refine(null));
        assertThrows(LockedException.class, refiner::refine);
        assertThrows(LockedException.class, () -> refiner.setInliers(null));
        assertThrows(LockedException.class, () -> refiner.setResiduals(null));
        assertThrows(LockedException.class, () -> refiner.setNumInliers(0));
        assertThrows(LockedException.class, () -> refiner.setInliersData(null));
        assertThrows(LockedException.class, () -> refiner.setSamples1(null));
        assertThrows(LockedException.class, () -> refiner.setSamples2(null));
        assertThrows(LockedException.class, () -> refiner.setRefinementStandardDeviation(0.0));
    }

    /**
     * Test data.
     *
     * @param inputPlanes       input planes.
     * @param outputPlanes      output planes (input planes transformed by the
     *                          ground truth transformation).
     * @param initialEstimation perturbed initial estimation of the
     *                          transformation.
     */
    private record TestData(List<Plane> inputPlanes, List<Plane> outputPlanes,
                            EuclideanTransformation3D initialEstimation) {
    }
}
