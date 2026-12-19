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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.InliersData;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link RadialDistortionRefiner}.
 */
class RadialDistortionRefinerTest implements RefinerListener<RadialDistortion> {

    /**
     * Number of points to generate.
     */
    private static final int NUM_POINTS = 200;

    /**
     * Absolute error tolerated when recovering exact coefficients.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Horizontal focal length used on tests with intrinsic parameters.
     */
    private static final double FOCAL_X = 800.0;

    /**
     * Vertical focal length used on tests with intrinsic parameters.
     */
    private static final double FOCAL_Y = 820.0;

    /**
     * Skew used on tests with intrinsic parameters.
     */
    private static final double SKEW = 0.5;

    /**
     * Center used on tests with intrinsic parameters.
     */
    private static final double CENTER_X = 320.0;

    /**
     * Center used on tests with intrinsic parameters.
     */
    private static final double CENTER_Y = 240.0;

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
    public void onRefineStart(final Refiner<RadialDistortion> refiner, final RadialDistortion initialEstimation) {
        refineStart++;
        lockedOnNotifications &= refiner.isLocked();
    }

    @Override
    public void onRefineEnd(final Refiner<RadialDistortion> refiner, final RadialDistortion initialEstimation,
                            final RadialDistortion result, final boolean errorDecreased) {
        refineEnd++;
        lockedOnNotifications &= refiner.isLocked();
    }

    /**
     * Checks that every constructor sets the expected values.
     *
     * @throws RadialDistortionException never happens.
     */
    @Test
    void constructor_whenEachOverloadIsUsed_setsExpectedValues() throws RadialDistortionException, DistortionException {
        final var data = generate(new double[]{0.1, -0.05}, false, 0.0, new Random(1));
        final var initial = new RadialDistortion(0.0, 0.0);
        final var inliers = allInliers(data.undistorted.size());
        final var residuals = new double[data.undistorted.size()];
        final var numInliers = residuals.length;

        var refiner = new RadialDistortionRefiner();
        assertEquals(RadialDistortionRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION,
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

        refiner = new RadialDistortionRefiner(initial, true, inliers, residuals, numInliers, data.undistorted,
                data.distorted, 2.0);
        assertEquals(2.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(data.undistorted, refiner.getSamples1());
        assertSame(data.distorted, refiner.getSamples2());
        assertSame(initial, refiner.getInitialEstimation());
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(numInliers, refiner.getNumInliers());
        assertTrue(refiner.isCovarianceKept());
        assertTrue(refiner.isReady());

        final var inliersData = createInliersData(inliers, residuals, numInliers);
        refiner = new RadialDistortionRefiner(initial, true, inliersData, data.undistorted, data.distorted, 3.0);
        assertEquals(3.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(numInliers, refiner.getNumInliers());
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
        final var refiner = new RadialDistortionRefiner();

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
        final var refiner = new RadialDistortionRefiner();

        assertFalse(refiner.isReady());
        assertThrows(NotReadyException.class, () -> refiner.refine(new RadialDistortion(0.0, 0.0)));
        assertThrows(NotReadyException.class, refiner::refine);
    }

    /**
     * Checks that the refiner is locked while the listener is notified, and that settings cannot be changed then.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenListenerIsSet_isLockedDuringNotifications() throws Exception {
        final var refiner = createRefiner(new double[]{0.1, -0.05}, 0.0, Config.NORMALIZED, true);
        refineStart = 0;
        refineEnd = 0;
        lockedOnNotifications = true;

        final var listener = new RefinerListener<RadialDistortion>() {
            @Override
            public void onRefineStart(final Refiner<RadialDistortion> r, final RadialDistortion initial) {
                refineStart++;
                lockedOnNotifications &= r.isLocked();
                assertThrows(LockedException.class, () -> r.setCovarianceKept(false));
                assertThrows(LockedException.class, () -> r.setInitialEstimation(initial));
                assertThrows(LockedException.class, () -> r.refine(initial));
                assertThrows(LockedException.class, () -> ((RadialDistortionRefiner) r)
                        .setRefinementStandardDeviation(1.0));
            }

            @Override
            public void onRefineEnd(final Refiner<RadialDistortion> r, final RadialDistortion initial,
                                    final RadialDistortion result, final boolean errorDecreased) {
                refineEnd++;
                lockedOnNotifications &= r.isLocked();
            }
        };
        refiner.setListener(listener);

        assertFalse(refiner.isLocked());
        refiner.refine();

        assertEquals(1, refineStart);
        assertEquals(1, refineEnd);
        assertTrue(lockedOnNotifications);
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that exact points allow recovering the coefficients from a perturbed initial estimation.
     *
     * @param numParams  number of coefficients.
     * @param config     configuration of intrinsic parameters and center.
     * @throws Exception if anything fails.
     */
    @ParameterizedTest
    @CsvSource({
            "1, NORMALIZED", "2, NORMALIZED", "3, NORMALIZED",
            "1, PIXELS_NO_CENTER", "2, PIXELS_NO_CENTER", "3, PIXELS_NO_CENTER",
            "1, PIXELS_CENTER", "2, PIXELS_CENTER", "3, PIXELS_CENTER"
    })
    void refine_whenPointsAreExact_recoversCoefficients(final int numParams, final Config config)
            throws Exception {
        final var expected = new double[]{0.1, -0.05, 0.02};
        final var kParams = new double[numParams];
        System.arraycopy(expected, 0, kParams, 0, numParams);

        final var refiner = createRefiner(kParams, 0.0, config, false);
        final var initial = refiner.getInitialEstimation();
        final var center = initial.getCenter();
        final var result = new RadialDistortion();

        assertTrue(refiner.refine(result));

        assertArrayEquals(kParams, result.getKParams(), ABSOLUTE_ERROR);
        assertEquals(initial.getHorizontalFocalLength(), result.getHorizontalFocalLength(), 0.0);
        assertEquals(initial.getVerticalFocalLength(), result.getVerticalFocalLength(), 0.0);
        assertEquals(initial.getSkew(), result.getSkew(), 0.0);
        if (center != null) {
            assertEquals(center.getInhomX(), result.getCenter().getInhomX(), 0.0);
            assertEquals(center.getInhomY(), result.getCenter().getInhomY(), 0.0);
        } else {
            assertNull(result.getCenter());
        }
        assertNull(refiner.getCovariance());
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that homogeneous points of the caller are not modified.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenPointsAreHomogeneous_doesNotModifyPoints() throws Exception {
        final var refiner = createRefiner(new double[]{0.1, -0.05}, 0.0, Config.NORMALIZED, false);
        final var samples1 = new ArrayList<Point2D>();
        final var samples2 = new ArrayList<Point2D>();
        for (var i = 0; i < refiner.getSamples1().size(); i++) {
            final var u = refiner.getSamples1().get(i);
            final var d = refiner.getSamples2().get(i);
            samples1.add(new HomogeneousPoint2D(2.0 * u.getInhomX(), 2.0 * u.getInhomY(), 2.0));
            samples2.add(new HomogeneousPoint2D(3.0 * d.getInhomX(), 3.0 * d.getInhomY(), 3.0));
        }
        refiner.setSamples1(samples1);
        refiner.setSamples2(samples2);

        final var result = refiner.refine();

        assertArrayEquals(new double[]{0.1, -0.05}, result.getKParams(), ABSOLUTE_ERROR);
        for (final var p : samples1) {
            assertEquals(2.0, p.getHomW(), 0.0);
        }
        for (final var p : samples2) {
            assertEquals(3.0, p.getHomW(), 0.0);
        }
    }

    /**
     * Checks that noisy points reduce the total squared residual.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenPointsAreNoisy_reducesTotalSquaredResidual() throws Exception {
        final var kParams = new double[]{0.1, -0.05};
        final var refiner = createRefiner(kParams, 1.0, Config.PIXELS_CENTER, false);
        final var initial = refiner.getInitialEstimation();
        final var initialResidual = totalResidual(initial, refiner.getSamples1(), refiner.getSamples2(),
                refiner.getInliers());

        final var result = new RadialDistortion();
        assertTrue(refiner.refine(result));

        final var finalResidual = totalResidual(result, refiner.getSamples1(), refiner.getSamples2(),
                refiner.getInliers());
        assertTrue(finalResidual < initialResidual);
        assertEquals(kParams[0], result.getKParams()[0], 0.05);
    }

    /**
     * Checks that refining with the exact solution as initial estimation does not decrease the residual.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenInitialEstimationIsAlreadyOptimal_returnsFalse() throws Exception {
        final var kParams = new double[]{0.1, -0.05};
        final var data = generate(kParams, false, 0.0, new Random(3));
        final var initial = new RadialDistortion(kParams.clone());
        final var refiner = new RadialDistortionRefiner(initial, false, allInliers(data.undistorted.size()),
                new double[data.undistorted.size()], data.undistorted.size(), data.undistorted, data.distorted, 1.0);

        final var result = new RadialDistortion();
        final var decreased = refiner.refine(result);

        assertFalse(decreased);
        assertArrayEquals(kParams, result.getKParams(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that outliers marked as such are ignored.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenOutliersAreMarked_ignoresOutliers() throws Exception {
        final var kParams = new double[]{0.1, -0.05};
        final var refiner = createRefiner(kParams, 0.0, Config.PIXELS_CENTER, false);
        final var inliers = refiner.getInliers();
        final var random = new Random(5);
        final var n = refiner.getSamples2().size();
        for (var i = 0; i < n; i += 5) {
            inliers.clear(i);
            refiner.getSamples2().get(i).setInhomogeneousCoordinates(1000.0 * random.nextDouble(),
                    1000.0 * random.nextDouble());
        }
        refiner.setNumInliers(inliers.cardinality());

        final var result = refiner.refine();

        assertArrayEquals(kParams, result.getKParams(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the covariance is kept and matches the direct formula {@code sigma^2 (A^T A)^-1}.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenCovarianceIsKept_matchesDirectFormula() throws Exception {
        final var kParams = new double[]{0.1, -0.05};
        final var sigma = 0.5;
        final var refiner = createRefiner(kParams, 0.0, Config.PIXELS_CENTER, true);
        refiner.setRefinementStandardDeviation(sigma);

        refiner.refine();

        final var covariance = refiner.getCovariance();
        assertNotNull(covariance);
        assertEquals(2, covariance.getRows());
        assertEquals(2, covariance.getColumns());

        // direct formula, in the scale of the coefficients
        final var initial = refiner.getInitialEstimation();
        final var kInv = Utils.inverse(intrinsicMatrix(initial));
        final var samples1 = refiner.getSamples1();
        final var a = new Matrix(2 * samples1.size(), 2);
        for (var i = 0; i < samples1.size(); i++) {
            final var p = samples1.get(i);
            final var x = p.getInhomX();
            final var y = p.getInhomY();
            final var nx = kInv.getElementAt(0, 0) * x + kInv.getElementAt(0, 1) * y + kInv.getElementAt(0, 2);
            final var ny = kInv.getElementAt(1, 1) * y + kInv.getElementAt(1, 2);
            final var r2 = nx * nx + ny * ny;
            final var dx = x - CENTER_X;
            final var dy = y - CENTER_Y;
            a.setElementAt(2 * i, 0, dx * r2);
            a.setElementAt(2 * i, 1, dx * r2 * r2);
            a.setElementAt(2 * i + 1, 0, dy * r2);
            a.setElementAt(2 * i + 1, 1, dy * r2 * r2);
        }
        final var expected = Utils.inverse(a.transposeAndReturnNew().multiplyAndReturnNew(a));
        expected.multiplyByScalar(sigma * sigma);

        for (var i = 0; i < 2; i++) {
            for (var j = 0; j < 2; j++) {
                final var e = expected.getElementAt(i, j);
                assertEquals(e, covariance.getElementAt(i, j), Math.abs(e) * 1e-4);
            }
        }
    }

    /**
     * Checks that the covariance has a scale consistent with the one obtained by simulation.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenCovarianceIsKept_isConsistentWithSimulation() throws Exception {
        final var kParams = new double[]{0.1};
        final var sigma = 0.5;
        final var times = 300;
        final var random = new Random(7);
        var sum = 0.0;
        var sumSq = 0.0;
        var covarianceValue = 0.0;
        for (var t = 0; t < times; t++) {
            final var data = generate(kParams, false, sigma, random);
            final var initial = new RadialDistortion(new double[]{0.0});
            final var refiner = new RadialDistortionRefiner(initial, true, allInliers(data.undistorted.size()),
                    new double[data.undistorted.size()], data.undistorted.size(), data.undistorted,
                    data.distorted, sigma);
            final var result = refiner.refine();
            final var k1 = result.getKParams()[0];
            sum += k1;
            sumSq += k1 * k1;
            covarianceValue = refiner.getCovariance().getElementAt(0, 0);
        }
        final var mean = sum / times;
        final var variance = sumSq / times - mean * mean;

        assertEquals(kParams[0], mean, 1e-3);
        assertEquals(1.0, variance / covarianceValue, 0.3);
    }

    /**
     * Checks that refinement fails when the initial estimation has no coefficients.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenNoCoefficients_throwsRefinerException() throws Exception {
        final var refiner = createRefiner(new double[]{0.1}, 0.0, Config.NORMALIZED, false);

        refiner.setInitialEstimation(new RadialDistortion());
        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());

        refiner.setInitialEstimation(new RadialDistortion(new double[0]));
        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that refinement fails when there are fewer inliers than coefficients.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenFewerInliersThanCoefficients_throwsRefinerException() throws Exception {
        final var refiner = createRefiner(new double[]{0.1, -0.05, 0.02}, 0.0, Config.NORMALIZED, false);
        final var inliers = new BitSet(refiner.getSamples1().size());
        inliers.set(0);
        inliers.set(1);
        refiner.setInliers(inliers);
        refiner.setNumInliers(2);

        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that refinement fails when all inliers are at the distortion center.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenAllInliersAreAtCenter_throwsRefinerException() throws Exception {
        final var refiner = createRefiner(new double[]{0.1, -0.05}, 0.0, Config.PIXELS_CENTER, false);
        final var samples1 = new ArrayList<Point2D>();
        for (var i = 0; i < refiner.getSamples1().size(); i++) {
            samples1.add(new InhomogeneousPoint2D(CENTER_X, CENTER_Y));
        }
        refiner.setSamples1(samples1);

        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks that refinement fails when a coefficient is not finite.
     *
     * @throws Exception if anything fails.
     */
    @Test
    void refine_whenCoefficientIsNotFinite_throwsRefinerException() throws Exception {
        final var refiner = createRefiner(new double[]{0.1, -0.05}, 0.0, Config.NORMALIZED, false);
        refiner.setRefinementStandardDeviation(0.0);

        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());

        refiner.setRefinementStandardDeviation(1.0);
        refiner.getSamples2().get(0).setInhomogeneousCoordinates(Double.NaN, 0.0);
        assertThrows(RefinerException.class, refiner::refine);
        assertFalse(refiner.isLocked());
    }

    /**
     * Configuration of the intrinsic parameters used to generate data.
     */
    enum Config {
        /**
         * Normalized coordinates, no intrinsic parameters and no center.
         */
        NORMALIZED,

        /**
         * Pixel coordinates with intrinsic parameters and no center.
         */
        PIXELS_NO_CENTER,

        /**
         * Pixel coordinates with intrinsic parameters and center.
         */
        PIXELS_CENTER
    }

    /**
     * Creates a refiner with generated data, a perturbed initial estimation and all points as inliers.
     *
     * @param kParams        true coefficients.
     * @param noise          standard deviation of noise added to distorted points.
     * @param config         configuration of intrinsic parameters.
     * @param keepCovariance true to keep covariance.
     * @return a refiner.
     * @throws RadialDistortionException never happens.
     */
    private static RadialDistortionRefiner createRefiner(
            final double[] kParams, final double noise, final Config config, final boolean keepCovariance)
            throws RadialDistortionException, DistortionException {
        final var data = generate(kParams, config, noise, new Random(11));
        final var perturbed = new double[kParams.length];
        for (var i = 0; i < kParams.length; i++) {
            perturbed[i] = 0.5 * kParams[i] + 0.01;
        }
        final var initial = new RadialDistortion(perturbed, data.distortion.getCenter(),
                data.distortion.getHorizontalFocalLength(), data.distortion.getVerticalFocalLength(),
                data.distortion.getSkew());
        final var n = data.undistorted.size();
        return new RadialDistortionRefiner(initial, keepCovariance, allInliers(n), new double[n], n,
                data.undistorted, data.distorted, 1.0);
    }

    /**
     * Generates data using normalized coordinates or pixels with center.
     *
     * @param kParams coefficients.
     * @param pixels  true to use pixels with intrinsics and center.
     * @param noise   standard deviation of noise.
     * @param random  random generator.
     * @return generated data.
     * @throws RadialDistortionException never happens.
     */
    private static Data generate(
            final double[] kParams, final boolean pixels, final double noise, final Random random)
            throws RadialDistortionException, DistortionException {
        return generate(kParams, pixels ? Config.PIXELS_CENTER : Config.NORMALIZED, noise, random);
    }

    /**
     * Generates data.
     *
     * @param kParams coefficients.
     * @param config  configuration.
     * @param noise   standard deviation of noise.
     * @param random  random generator.
     * @return generated data.
     * @throws RadialDistortionException never happens.
     */
    private static Data generate(
            final double[] kParams, final Config config, final double noise, final Random random)
            throws RadialDistortionException, DistortionException {
        final RadialDistortion distortion;
        switch (config) {
            case PIXELS_NO_CENTER:
                distortion = new RadialDistortion(kParams.clone(), null, FOCAL_X, FOCAL_Y, SKEW);
                break;
            case PIXELS_CENTER:
                distortion = new RadialDistortion(kParams.clone(), new InhomogeneousPoint2D(CENTER_X, CENTER_Y),
                        FOCAL_X, FOCAL_Y, SKEW);
                break;
            default:
                distortion = new RadialDistortion(kParams.clone());
                break;
        }

        final var undistorted = new ArrayList<Point2D>();
        final var distorted = new ArrayList<Point2D>();
        for (var i = 0; i < NUM_POINTS; i++) {
            final Point2D u;
            if (config == Config.NORMALIZED) {
                u = new InhomogeneousPoint2D(1.4 * random.nextDouble() - 0.7, 1.4 * random.nextDouble() - 0.7);
            } else {
                u = new InhomogeneousPoint2D(640.0 * random.nextDouble(), 480.0 * random.nextDouble());
            }
            final var d = new InhomogeneousPoint2D();
            distortion.distort(u, d);
            if (noise > 0.0) {
                d.setInhomogeneousCoordinates(d.getInhomX() + noise * random.nextGaussian(),
                        d.getInhomY() + noise * random.nextGaussian());
            }
            undistorted.add(u);
            distorted.add(d);
        }
        return new Data(distortion, undistorted, distorted);
    }

    /**
     * Creates a set where all the points are inliers.
     *
     * @param n number of points.
     * @return a set with all bits set.
     */
    private static BitSet allInliers(final int n) {
        final var result = new BitSet(n);
        result.set(0, n);
        return result;
    }

    /**
     * Creates an inliers data holding provided values.
     * Mockito is not a dependency of this project, and {@link InliersData} has no public concrete implementation.
     *
     * @param inliers    inliers.
     * @param residuals  residuals.
     * @param numInliers number of inliers.
     * @return inliers data.
     */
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

    /**
     * Builds the matrix of intrinsic parameters of a distortion with center.
     *
     * @param distortion distortion.
     * @return intrinsic matrix.
     * @throws AlgebraException never happens.
     */
    private static Matrix intrinsicMatrix(final RadialDistortion distortion) throws AlgebraException {
        final var result = new Matrix(3, 3);
        result.setElementAt(0, 0, distortion.getHorizontalFocalLength());
        result.setElementAt(0, 1, distortion.getSkew());
        result.setElementAt(0, 2, distortion.getCenter().getInhomX());
        result.setElementAt(1, 1, distortion.getVerticalFocalLength());
        result.setElementAt(1, 2, distortion.getCenter().getInhomY());
        result.setElementAt(2, 2, 1.0);
        return result;
    }

    /**
     * Computes the total squared residual between measured and predicted distorted points of inliers.
     *
     * @param distortion distortion.
     * @param samples1   undistorted points.
     * @param samples2   distorted points.
     * @param inliers    inliers.
     * @return total squared residual.
     */
    private static double totalResidual(
            final RadialDistortion distortion, final List<Point2D> samples1, final List<Point2D> samples2,
            final BitSet inliers) throws DistortionException {
        var result = 0.0;
        final var predicted = new InhomogeneousPoint2D();
        for (var i = inliers.nextSetBit(0); i >= 0; i = inliers.nextSetBit(i + 1)) {
            distortion.distort(samples1.get(i), predicted);
            final var d = predicted.distanceTo(samples2.get(i));
            result += d * d;
        }
        return result;
    }

    /**
     * Generated data.
     *
     * @param distortion  distortion used to generate data.
     * @param undistorted undistorted points.
     * @param distorted   distorted points.
     */
    private record Data(RadialDistortion distortion, List<Point2D> undistorted, List<Point2D> distorted) {
    }
}
