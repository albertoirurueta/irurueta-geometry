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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.InliersData;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class DistortionRefinerTest implements RefinerListener<NormalizedDistortion> {

    /**
     * Number of points to generate.
     */
    private static final int NUM_POINTS = 200;

    /**
     * Minimum radius of generated points.
     */
    private static final double MIN_RADIUS = 0.05;

    /**
     * Maximum radius of generated points.
     */
    private static final double MAX_RADIUS = 0.8;

    /**
     * Number of random points used to compare distortions.
     */
    private static final int NUM_CHECK_POINTS = 300;

    /**
     * Number of times that refinement start has been notified.
     */
    private int refineStart;

    /**
     * Number of times that refinement end has been notified.
     */
    private int refineEnd;

    /**
     * Indicates whether the refiner was locked on every notification.
     */
    private boolean lockedOnNotifications = true;

    @Override
    public void onRefineStart(final Refiner<NormalizedDistortion> refiner,
                              final NormalizedDistortion initialEstimation) {
        refineStart++;
        lockedOnNotifications &= refiner.isLocked();
    }

    @Override
    public void onRefineEnd(final Refiner<NormalizedDistortion> refiner,
                            final NormalizedDistortion initialEstimation, final NormalizedDistortion result,
                            final boolean errorDecreased) {
        refineEnd++;
        lockedOnNotifications &= refiner.isLocked();
    }

    /**
     * Checks that every constructor sets the expected values.
     *
     * @throws DistortionException never happens.
     */
    @Test
    void constructor_whenEachOverloadIsUsed_setsExpectedValues() throws DistortionException {
        final var data = generate(DistortionKind.BROWN_CONRADY_DISTORTION, 0.0, 1L);
        final var initial = distortion(DistortionKind.BROWN_CONRADY_DISTORTION, parameters(
                DistortionKind.BROWN_CONRADY_DISTORTION));
        final var inliers = allInliers(NUM_POINTS);
        final var residuals = new double[NUM_POINTS];

        var refiner = new DistortionRefiner();
        assertEquals(DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION,
                refiner.getRefinementStandardDeviation(), 0.0);
        assertNull(refiner.getSamples1());
        assertNull(refiner.getSamples2());
        assertNull(refiner.getInitialEstimation());
        assertNull(refiner.getInliers());
        assertEquals(0, refiner.getNumInliers());
        assertFalse(refiner.isReady());
        assertFalse(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());

        refiner = new DistortionRefiner(initial, true, inliers, residuals, NUM_POINTS, data.undistorted,
                data.distorted, 2.0);
        assertEquals(2.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(data.undistorted, refiner.getSamples1());
        assertSame(data.distorted, refiner.getSamples2());
        assertSame(initial, refiner.getInitialEstimation());
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(NUM_POINTS, refiner.getNumInliers());
        assertTrue(refiner.isCovarianceKept());
        assertTrue(refiner.isReady());

        final var inliersData = createInliersData(inliers, residuals, NUM_POINTS);
        refiner = new DistortionRefiner(initial, true, inliersData, data.undistorted, data.distorted, 3.0);
        assertEquals(3.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(NUM_POINTS, refiner.getNumInliers());
        assertSame(initial, refiner.getInitialEstimation());
        assertTrue(refiner.isReady());
    }

    /**
     * Checks that accessors set the provided values.
     *
     * @throws LockedException never happens.
     */
    @Test
    void setRefinementStandardDeviation_whenNotLocked_setsValue() throws LockedException {
        final var refiner = new DistortionRefiner();

        refiner.setRefinementStandardDeviation(5.0);
        refiner.setCovarianceKept(true);
        refiner.setListener(this);

        assertEquals(5.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertTrue(refiner.isCovarianceKept());
        assertSame(this, refiner.getListener());
    }

    /**
     * Checks that a refiner without data is not ready.
     */
    @Test
    void refine_whenNotReady_throwsNotReadyException() {
        final var refiner = new DistortionRefiner();

        assertFalse(refiner.isReady());
        assertThrows(NotReadyException.class, () -> refiner.refine(distortion(
                DistortionKind.DIVISION_DISTORTION, new double[]{0.0})));
        assertThrows(NotReadyException.class, refiner::refine);
    }

    /**
     * Checks that the refiner is locked while the listener is notified, and that settings cannot be changed then.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenListenerIsSet_isLockedDuringNotifications() throws Exception {
        final var refiner = createRefiner(DistortionKind.DIVISION_DISTORTION, 0.0, true);
        refineStart = 0;
        refineEnd = 0;
        lockedOnNotifications = true;

        refiner.setListener(new RefinerListener<>() {
            @Override
            public void onRefineStart(final Refiner<NormalizedDistortion> r, final NormalizedDistortion initial) {
                refineStart++;
                lockedOnNotifications &= r.isLocked();
                assertThrows(LockedException.class, () -> r.setCovarianceKept(false));
                assertThrows(LockedException.class, () -> r.setInitialEstimation(initial));
                assertThrows(LockedException.class, () -> r.refine(initial));
                assertThrows(LockedException.class, () -> ((DistortionRefiner) r)
                        .setRefinementStandardDeviation(1.0));
            }

            @Override
            public void onRefineEnd(final Refiner<NormalizedDistortion> r, final NormalizedDistortion initial,
                                    final NormalizedDistortion result, final boolean errorDecreased) {
                refineEnd++;
                lockedOnNotifications &= r.isLocked();
            }
        });

        assertFalse(refiner.isLocked());
        refiner.refine();

        assertEquals(1, refineStart);
        assertEquals(1, refineEnd);
        assertTrue(lockedOnNotifications);
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that exact points allow recovering the mapping of every kind from a perturbed initial estimation.
     *
     * @param kind kind of distortion.
     * @throws Exception if anything fails.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void refine_whenPointsAreExact_recoversMapping(final DistortionKind kind) throws Exception {
        final var refiner = createRefiner(kind, 0.0, false);
        final var result = (NormalizedDistortion) Distortion.create(kind, parameters(kind));

        assertTrue(refiner.refine(result));

        assertEquals(kind, result.getKind());
        assertEquals(0.0, rmsError(kind, result.getParameters(), parameters(kind)), 1e-6);
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that refine without arguments returns a distortion of the kind of the initial estimation.
     *
     * @throws Exception if anything fails.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void refine_whenNoResultIsProvided_returnsDistortionOfSameKind(final DistortionKind kind) throws Exception {
        final var refiner = createRefiner(kind, 0.0, false);

        final var result = refiner.refine();

        assertEquals(kind, result.getKind());
        assertEquals(0.0, rmsError(kind, result.getParameters(), parameters(kind)), 1e-6);
    }

    /**
     * Checks that the initial estimation can be used as the result.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenResultIsInitialEstimation_updatesIt() throws Exception {
        final var kind = DistortionKind.BROWN_CONRADY_DISTORTION;
        final var refiner = createRefiner(kind, 0.0, false);
        final var initial = refiner.getInitialEstimation();

        assertTrue(refiner.refine(initial));

        assertEquals(0.0, rmsError(kind, initial.getParameters(), parameters(kind)), 1e-6);
    }

    /**
     * Checks that outliers marked as such are ignored.
     *
     * @param kind kind of distortion.
     * @throws Exception if anything fails.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void refine_whenOutliersAreMarked_ignoresOutliers(final DistortionKind kind) throws Exception {
        final var data = generate(kind, 0.0, 7L);
        final var inliers = allInliers(NUM_POINTS);
        for (var i = 0; i < NUM_POINTS; i += 5) {
            inliers.clear(i);
            data.distorted.set(i, new InhomogeneousPoint2D(5.0 + i, -3.0));
        }
        final var refiner = new DistortionRefiner(perturbed(kind), false, inliers, new double[NUM_POINTS],
                inliers.cardinality(), data.undistorted, data.distorted,
                DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION);

        final var result = refiner.refine();

        assertEquals(0.0, rmsError(kind, result.getParameters(), parameters(kind)), 1e-6);
    }

    /**
     * Checks that the total squared residual decreases with noisy points, and that points are not modified.
     *
     * @param kind kind of distortion.
     * @throws Exception if anything fails.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void refine_whenPointsAreNoisy_reducesTotalSquaredResidual(final DistortionKind kind) throws Exception {
        final var noise = 1e-3;
        final var data = generate(kind, noise, 11L);
        final var undistortedCopy = copy(data.undistorted);
        final var distortedCopy = copy(data.distorted);
        final var initial = perturbed(kind);
        final var inliers = allInliers(NUM_POINTS);
        final var refiner = new DistortionRefiner(initial, false, inliers, new double[NUM_POINTS], NUM_POINTS,
                data.undistorted, data.distorted, DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION);
        final var result = (NormalizedDistortion) Distortion.create(kind, initial.getParameters());

        assertTrue(refiner.refine(result));

        assertTrue(totalResidual(result, data) < totalResidual(initial, data));
        assertTrue(rmsError(kind, result.getParameters(), parameters(kind)) < noise);
        for (var i = 0; i < NUM_POINTS; i++) {
            assertEquals(undistortedCopy.get(i).getInhomX(), data.undistorted.get(i).getInhomX(), 0.0);
            assertEquals(undistortedCopy.get(i).getInhomY(), data.undistorted.get(i).getInhomY(), 0.0);
            assertEquals(distortedCopy.get(i).getInhomX(), data.distorted.get(i).getInhomX(), 0.0);
            assertEquals(distortedCopy.get(i).getInhomY(), data.distorted.get(i).getInhomY(), 0.0);
        }
    }

    /**
     * Checks that an initial estimation that cannot distort the points counts as an infinite error.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenInitialEstimationCannotDistortPoints_returnsTrue() throws Exception {
        final var kind = DistortionKind.RATIONAL_DISTORTION;
        final var data = generate(kind, 0.0, 3L);
        // the denominator of the model is not positive for most of the points
        final var initial = distortion(kind, new double[]{0.0, 0.0, 0.0, 0.0, 0.0, -50.0, 0.0, 0.0});
        assertThrows(DistortionException.class, () -> initial.distort(data.undistorted.get(0),
                new InhomogeneousPoint2D()));
        final var inliers = allInliers(NUM_POINTS);
        final var refiner = new DistortionRefiner(initial, false, inliers, new double[NUM_POINTS], NUM_POINTS,
                data.undistorted, data.distorted, DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION);

        assertTrue(refiner.refine((NormalizedDistortion) Distortion.create(kind, parameters(kind))));
    }

    /**
     * Checks that the initial estimation is not improved when it is already the best one.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenInitialEstimationCannotBeImproved_returnsFalse() throws Exception {
        final var kind = DistortionKind.DIVISION_DISTORTION;
        final var data = generate(kind, 0.0, 5L);
        final var inliers = allInliers(NUM_POINTS);
        // initial residual is zero, so the result cannot decrease it
        final var refiner = new DistortionRefiner(distortion(kind, parameters(kind)), false, inliers,
                new double[NUM_POINTS], NUM_POINTS, data.undistorted, data.distorted,
                DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION);

        assertFalse(refiner.refine(distortion(kind, new double[]{0.0})));
    }

    /**
     * Checks that the covariance of a model that is linear in its parameters equals the direct formula.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenCovarianceIsKept_matchesDirectFormula() throws Exception {
        final var kind = DistortionKind.BROWN_CONRADY_DISTORTION;
        final var sigma = 1e-3;
        final var data = generate(kind, 1e-3, 13L);
        final var inliers = allInliers(NUM_POINTS);
        final var refiner = new DistortionRefiner(perturbed(kind), true, inliers, new double[NUM_POINTS],
                NUM_POINTS, data.undistorted, data.distorted, sigma);

        final var result = refiner.refine();

        final var covariance = refiner.getCovariance();
        assertNotNull(covariance);
        final var jacobian = new Matrix(2 * NUM_POINTS, 5);
        for (var i = 0; i < NUM_POINTS; i++) {
            final var x = data.undistorted.get(i).getInhomX();
            final var y = data.undistorted.get(i).getInhomY();
            final var r2 = x * x + y * y;
            final var row = 2 * i;
            jacobian.setElementAt(row, 0, x * r2);
            jacobian.setElementAt(row, 1, x * r2 * r2);
            jacobian.setElementAt(row, 2, 2.0 * x * y);
            jacobian.setElementAt(row, 3, r2 + 2.0 * x * x);
            jacobian.setElementAt(row, 4, x * r2 * r2 * r2);
            jacobian.setElementAt(row + 1, 0, y * r2);
            jacobian.setElementAt(row + 1, 1, y * r2 * r2);
            jacobian.setElementAt(row + 1, 2, r2 + 2.0 * y * y);
            jacobian.setElementAt(row + 1, 3, 2.0 * x * y);
            jacobian.setElementAt(row + 1, 4, y * r2 * r2 * r2);
        }
        final var expected = Utils.inverse(jacobian.transposeAndReturnNew().multiplyAndReturnNew(jacobian));
        expected.multiplyByScalar(sigma * sigma);

        assertEquals(5, covariance.getRows());
        assertEquals(5, covariance.getColumns());
        final var scale = Utils.normF(expected);
        for (var i = 0; i < 5; i++) {
            for (var j = 0; j < 5; j++) {
                assertEquals(expected.getElementAt(i, j), covariance.getElementAt(i, j), 1e-4 * scale);
            }
        }
        assertEquals(5, result.getParameters().length);
    }

    /**
     * Checks that the covariance is computed for every kind, and not kept when not requested.
     *
     * @param kind kind of distortion.
     * @throws Exception if anything fails.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void refine_whenCovarianceIsKept_returnsSquareMatrixOfNumberOfParameters(final DistortionKind kind)
            throws Exception {
        final var withCovariance = createRefiner(kind, 1e-4, true);
        withCovariance.refine();
        final var covariance = withCovariance.getCovariance();
        assertNotNull(covariance);
        assertEquals(kind.getNumParameters(), covariance.getRows());
        assertEquals(kind.getNumParameters(), covariance.getColumns());
        for (var i = 0; i < covariance.getRows(); i++) {
            assertTrue(covariance.getElementAt(i, i) >= 0.0);
        }

        final var withoutCovariance = createRefiner(kind, 1e-4, false);
        withoutCovariance.refine();
        assertNull(withoutCovariance.getCovariance());
    }

    /**
     * Checks that the result is kept, and the covariance is null, when it cannot be computed.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenCovarianceCannotBeComputed_keepsResultAndCovarianceIsNull() throws Exception {
        final var kind = DistortionKind.FIELD_OF_VIEW_DISTORTION;
        final var data = generate(kind, new double[]{0.0}, 0.0, 17L);
        final var inliers = allInliers(NUM_POINTS);
        final var refiner = new DistortionRefiner(distortion(kind, new double[]{0.5}), true, inliers,
                new double[NUM_POINTS], NUM_POINTS, data.undistorted, data.distorted,
                DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION);

        final var result = refiner.refine();

        assertEquals(0.0, result.getParameters()[0], 1e-6);
        assertNull(refiner.getCovariance());
    }

    /**
     * Checks that a result of a different kind than the initial estimation is rejected.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenResultIsOfDifferentKind_throwsRefinerException() throws Exception {
        final var refiner = createRefiner(DistortionKind.BROWN_CONRADY_DISTORTION, 0.0, false);
        final var result = distortion(DistortionKind.DIVISION_DISTORTION, new double[]{0.0});

        assertThrows(RefinerException.class, () -> refiner.refine(result));
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that fewer inliers than the minimum number of points of the kind are rejected.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenThereAreTooFewInliers_throwsRefinerException() throws Exception {
        final var kind = DistortionKind.KANNALA_BRANDT_DISTORTION;
        final var data = generate(kind, 0.0, 19L);
        final var inliers = new BitSet(NUM_POINTS);
        // 4 points are needed
        inliers.set(0, 3);
        final var refiner = new DistortionRefiner(perturbed(kind), false, inliers, new double[NUM_POINTS], 3,
                data.undistorted, data.distorted, DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION);

        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that degenerate points are rejected.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenAllInliersAreAtOrigin_throwsRefinerException() throws Exception {
        final var kind = DistortionKind.DIVISION_DISTORTION;
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 5; i++) {
            points.add(new InhomogeneousPoint2D(0.0, 0.0));
        }
        final var inliers = allInliers(5);
        final var refiner = new DistortionRefiner(perturbed(kind), false, inliers, new double[5], 5, points, points,
                DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION);

        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    private static DistortionRefiner createRefiner(
            final DistortionKind kind, final double noise, final boolean keepCovariance) throws DistortionException {
        final var data = generate(kind, noise, 23L);
        final var inliers = allInliers(NUM_POINTS);
        return new DistortionRefiner(perturbed(kind), keepCovariance, inliers, new double[NUM_POINTS], NUM_POINTS,
                data.undistorted, data.distorted, DistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION);
    }

    private static NormalizedDistortion perturbed(final DistortionKind kind) {
        final var parameters = parameters(kind);
        for (var i = 0; i < parameters.length; i++) {
            parameters[i] *= 0.5;
        }
        return distortion(kind, parameters);
    }

    private static NormalizedDistortion distortion(final DistortionKind kind, final double[] parameters) {
        return (NormalizedDistortion) Distortion.create(kind, parameters);
    }

    private static double[] parameters(final DistortionKind kind) {
        return switch (kind) {
            case BROWN_CONRADY_DISTORTION -> new double[]{-0.2, 0.05, 0.001, -0.002, 0.01};
            case RATIONAL_DISTORTION -> new double[]{-0.2, 0.05, 0.001, -0.002, 0.01, 0.05, 0.02, 0.01};
            case KANNALA_BRANDT_DISTORTION -> new double[]{0.05, -0.01, 0.002, -0.0005};
            case THIN_PRISM_FISHEYE_DISTORTION -> new double[]{0.05, -0.01, 0.001, -0.002, 0.003, -0.001, 0.002,
                    -0.003};
            case DIVISION_DISTORTION -> new double[]{-0.2};
            case FIELD_OF_VIEW_DISTORTION -> new double[]{1.2};
            default -> throw new IllegalArgumentException();
        };
    }

    private static Data generate(final DistortionKind kind, final double noise, final long seed)
            throws DistortionException {
        return generate(kind, parameters(kind), noise, seed);
    }

    private static Data generate(final DistortionKind kind, final double[] parameters, final double noise,
                                 final long seed) throws DistortionException {
        final var random = new Random(seed);
        final var distortion = distortion(kind, parameters);
        final var undistorted = new ArrayList<Point2D>();
        final var distorted = new ArrayList<Point2D>();
        for (var i = 0; i < NUM_POINTS; i++) {
            final var radius = MIN_RADIUS + (MAX_RADIUS - MIN_RADIUS) * random.nextDouble();
            final var angle = 2.0 * Math.PI * random.nextDouble();
            final var point = new InhomogeneousPoint2D(radius * Math.cos(angle), radius * Math.sin(angle));
            final var result = new InhomogeneousPoint2D();
            try {
                distortion.distort(point, result);
            } catch (final com.irurueta.geometry.NotSupportedException e) {
                throw new IllegalStateException(e);
            }
            result.setInhomogeneousCoordinates(result.getInhomX() + noise * random.nextGaussian(),
                    result.getInhomY() + noise * random.nextGaussian());
            undistorted.add(point);
            distorted.add(result);
        }
        return new Data(undistorted, distorted);
    }

    /**
     * Root mean square distance between the points distorted by the estimated parameters and by the real ones.
     */
    private static double rmsError(final DistortionKind kind, final double[] result, final double[] expected)
            throws DistortionException {
        final var random = new Random(4321L);
        final var estimated = distortion(kind, result);
        final var real = distortion(kind, expected);
        final var p1 = new InhomogeneousPoint2D();
        final var p2 = new InhomogeneousPoint2D();
        var sum = 0.0;
        try {
            for (var i = 0; i < NUM_CHECK_POINTS; i++) {
                final var radius = MIN_RADIUS + (MAX_RADIUS - MIN_RADIUS) * random.nextDouble();
                final var angle = 2.0 * Math.PI * random.nextDouble();
                final var point = new InhomogeneousPoint2D(radius * Math.cos(angle), radius * Math.sin(angle));
                estimated.distort(point, p1);
                real.distort(point, p2);
                final var dx = p1.getInhomX() - p2.getInhomX();
                final var dy = p1.getInhomY() - p2.getInhomY();
                sum += dx * dx + dy * dy;
            }
        } catch (final com.irurueta.geometry.NotSupportedException e) {
            throw new IllegalStateException(e);
        }
        return Math.sqrt(sum / NUM_CHECK_POINTS);
    }

    private static double totalResidual(final NormalizedDistortion distortion, final Data data)
            throws DistortionException {
        final var predicted = new InhomogeneousPoint2D();
        var sum = 0.0;
        try {
            for (var i = 0; i < data.undistorted.size(); i++) {
                distortion.distort(data.undistorted.get(i), predicted);
                final var dx = predicted.getInhomX() - data.distorted.get(i).getInhomX();
                final var dy = predicted.getInhomY() - data.distorted.get(i).getInhomY();
                sum += dx * dx + dy * dy;
            }
        } catch (final com.irurueta.geometry.NotSupportedException e) {
            throw new IllegalStateException(e);
        }
        return sum;
    }

    private static List<Point2D> copy(final List<Point2D> points) {
        final var result = new ArrayList<Point2D>();
        for (final var point : points) {
            result.add(new InhomogeneousPoint2D(point.getInhomX(), point.getInhomY()));
        }
        return result;
    }

    private static BitSet allInliers(final int n) {
        final var result = new BitSet(n);
        result.set(0, n);
        return result;
    }

    private static InliersData createInliersData(
            final BitSet inliers, final double[] residuals, final int numInliers) {
        final var holder = new Object[]{residuals, numInliers};
        return new InliersData() {
            {
                this.residuals = (double[]) holder[0];
                this.numInliers = (Integer) holder[1];
            }

            @Override
            public BitSet getInliers() {
                return inliers;
            }
        };
    }

    private record Data(List<Point2D> undistorted, List<Point2D> distorted) {
    }
}
