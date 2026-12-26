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
package com.irurueta.geometry.distortion;

import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.SerializationHelper;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link ThinPrismFisheyeDistortion}.
 */
class ThinPrismFisheyeDistortionTest {

    /**
     * Absolute error for comparisons against reference values.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Thin prism fisheye parameters of the reference values (COLMAP 3.13.0), in the order
     * {@code k1, k2, p1, p2, k3, k4, sx1, sy1}.
     */
    private static final double[] PARAMETERS = {-0.035, 0.012, 0.0012, -0.0008, -0.006, 0.001, 0.0005, -0.0007};

    /**
     * Kannala-Brandt parameters of the reference values (OpenCV 4.14.0 and COLMAP 3.13.0), in the order
     * {@code k1, k2, k3, k4}.
     */
    private static final double[] KANNALA_BRANDT_PARAMETERS = {-0.035, 0.012, -0.006, 0.001};

    /**
     * Undistorted points of the reference values.
     */
    private static final double[][] UNDISTORTED = {
            {0.1, -0.2}, {0.3, 0.25}, {-0.45, 0.35}, {0.5, -0.5}, {-0.6, -0.4}, {1.2, 0.9}
    };

    /**
     * Distorted points of the reference values for {@link #PARAMETERS} (COLMAP 3.13.0).
     */
    private static final double[][] THIN_PRISM_DISTORTED = {
            {0.09814120906378053, -0.19628725759858093},
            {0.28467451568786784, 0.23733271900002406},
            {-0.4061166160762761, 0.31594006946310504},
            {0.42918480512957646, -0.4291090420752195},
            {-0.5136192592303966, -0.34213961730935527},
            {0.7647249203346278, 0.5742439557902503}
    };

    /**
     * Distorted points of the reference values for {@link #KANNALA_BRANDT_PARAMETERS} (OpenCV 4.14.0 and
     * COLMAP 3.13.0).
     */
    private static final double[][] KANNALA_BRANDT_DISTORTED = {
            {0.09821767270589422, -0.19643534541178845},
            {0.28468337750457867, 0.23723614792048225},
            {-0.40545619562641305, 0.3153548188205435},
            {0.430056080254682, -0.430056080254682},
            {-0.5135021640114354, -0.3423347760076237},
            {0.7648910522970499, 0.5736682892227875}
    };

    /**
     * Parameters set from a range of an array are the ones of a distortion built with them, including any cached
     * value, and they can be copied back into a range of another array.
     *
     * @throws Exception never expected.
     */
    @Test
    void setParameters_whenTakenFromARange_matchesFreshInstance() throws Exception {
        final var values = new double[]{0.1, -0.02, 0.001, 0.002, 0.003, -0.001, 0.0005, -0.0004};
        final var source = new double[values.length + 3];
        System.arraycopy(values, 0, source, 2, values.length);
        final var distortion = new ThinPrismFisheyeDistortion();

        distortion.setParameters(source, 2);
        source[2] = 0.0;

        final var expected = new ThinPrismFisheyeDistortion(values);
        assertEquals(values.length, distortion.getNumberOfParameters());
        assertArrayEquals(values, distortion.getParameters());
        assertEquals(expected.getK1(), distortion.getK1());
        assertEquals(expected.getSx1(), distortion.getSx1());
        assertEquals(expected.getSy1(), distortion.getSy1());
        final var point = new InhomogeneousPoint2D(0.2, -0.15);
        final var distorted = distortion.distort(point);
        final var expectedDistorted = expected.distort(point);
        assertEquals(expectedDistorted.getInhomX(), distorted.getInhomX());
        assertEquals(expectedDistorted.getInhomY(), distorted.getInhomY());
        final var undistorted = distortion.undistort(distorted);
        final var expectedUndistorted = expected.undistort(expectedDistorted);
        assertEquals(expectedUndistorted.getInhomX(), undistorted.getInhomX());
        assertEquals(expectedUndistorted.getInhomY(), undistorted.getInhomY());

        final var result = new double[values.length + 2];
        distortion.parameters(result, 1);
        assertEquals(0.0, result[0]);
        assertArrayEquals(values, Arrays.copyOfRange(result, 1, values.length + 1));
        assertEquals(0.0, result[values.length + 1]);
    }

    /**
     * Checks that the no-argument constructor sets all parameters to zero.
     */
    @Test
    void constructor_whenNoArguments_setsZeroParameters() {
        final var distortion = new ThinPrismFisheyeDistortion();

        assertArrayEquals(new double[8], distortion.getParameters(), 0.0);
        assertEquals(DistortionKind.THIN_PRISM_FISHEYE_DISTORTION, distortion.getKind());
    }

    /**
     * Checks that the constructor with named parameters stores them in the documented order.
     */
    @Test
    void constructor_whenNamedParameters_storesThemInOrder() {
        final var distortion = new ThinPrismFisheyeDistortion(-0.035, 0.012, 0.0012, -0.0008, -0.006, 0.001, 0.0005,
                -0.0007);

        assertArrayEquals(PARAMETERS, distortion.getParameters(), 0.0);
        assertEquals(-0.035, distortion.getK1(), 0.0);
        assertEquals(0.012, distortion.getK2(), 0.0);
        assertEquals(0.0012, distortion.getP1(), 0.0);
        assertEquals(-0.0008, distortion.getP2(), 0.0);
        assertEquals(-0.006, distortion.getK3(), 0.0);
        assertEquals(0.001, distortion.getK4(), 0.0);
        assertEquals(0.0005, distortion.getSx1(), 0.0);
        assertEquals(-0.0007, distortion.getSy1(), 0.0);
    }

    /**
     * Checks that the constructor with an array copies it.
     */
    @Test
    void constructor_whenArray_storesCopy() {
        final var parameters = PARAMETERS.clone();
        final var distortion = new ThinPrismFisheyeDistortion(parameters);
        parameters[0] = 5.0;

        assertArrayEquals(PARAMETERS, distortion.getParameters(), 0.0);
    }

    /**
     * Checks that invalid arrays and non-finite values are rejected.
     */
    @Test
    void constructor_whenInvalidParameters_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new ThinPrismFisheyeDistortion((double[]) null));
        assertThrows(IllegalArgumentException.class, () -> new ThinPrismFisheyeDistortion(new double[7]));
        assertThrows(IllegalArgumentException.class, () -> new ThinPrismFisheyeDistortion(new double[9]));
        assertThrows(IllegalArgumentException.class,
                () -> new ThinPrismFisheyeDistortion(Double.NaN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
    }

    /**
     * Checks that setters change only their own parameter, and reject non-finite values.
     */
    @Test
    void setters_whenCalled_changeOnlyTheirParameter() {
        final var distortion = new ThinPrismFisheyeDistortion();

        distortion.setK1(1.0);
        distortion.setK2(2.0);
        distortion.setP1(3.0);
        distortion.setP2(4.0);
        distortion.setK3(5.0);
        distortion.setK4(6.0);
        distortion.setSx1(7.0);
        distortion.setSy1(8.0);

        assertArrayEquals(new double[]{1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0}, distortion.getParameters(), 0.0);
        assertThrows(IllegalArgumentException.class, () -> distortion.setK1(Double.POSITIVE_INFINITY));
        assertEquals(1.0, distortion.getK1(), 0.0);
    }

    /**
     * Checks that setParameters rejects arrays of a wrong length.
     */
    @Test
    void setParameters_whenWrongLength_throwsIllegalArgumentException() {
        final var distortion = new ThinPrismFisheyeDistortion();

        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(new double[4]));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null));
    }

    /**
     * Checks closed-form flags and capabilities.
     */
    @Test
    void closedFormFlags_whenCreated_distortIsClosedFormAndUndistortIsIterative() {
        final var distortion = new ThinPrismFisheyeDistortion();

        assertTrue(distortion.isDistortClosedForm());
        assertFalse(distortion.isUndistortClosedForm());
        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
    }

    /**
     * Checks distortion of the reference values.
     */
    @Test
    void distort_whenReferenceValues_matchesColmap() throws Exception {
        final var distortion = new ThinPrismFisheyeDistortion(PARAMETERS);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var result = distortion.distort(new InhomogeneousPoint2D(UNDISTORTED[i][0], UNDISTORTED[i][1]));

            assertEquals(THIN_PRISM_DISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(THIN_PRISM_DISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks un-distortion of the reference values.
     */
    @Test
    void undistort_whenReferenceValues_matchesColmap() throws Exception {
        final var distortion = new ThinPrismFisheyeDistortion(PARAMETERS);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var result = distortion.undistort(
                    new InhomogeneousPoint2D(THIN_PRISM_DISTORTED[i][0], THIN_PRISM_DISTORTED[i][1]));

            assertEquals(UNDISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(UNDISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that without tangential and thin prism terms the model equals Kannala-Brandt.
     */
    @Test
    void distort_whenTangentialAndPrismAreZero_matchesKannalaBrandtValues() throws Exception {
        final var distortion = new ThinPrismFisheyeDistortion(-0.035, 0.012, 0.0, 0.0, -0.006, 0.001, 0.0, 0.0);
        assertArrayEquals(KANNALA_BRANDT_PARAMETERS,
                new double[]{distortion.getK1(), distortion.getK2(), distortion.getK3(), distortion.getK4()}, 0.0);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var distorted = distortion.distort(new InhomogeneousPoint2D(UNDISTORTED[i][0], UNDISTORTED[i][1]));
            assertEquals(KANNALA_BRANDT_DISTORTED[i][0], distorted.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(KANNALA_BRANDT_DISTORTED[i][1], distorted.getInhomY(), ABSOLUTE_ERROR);

            final var undistorted = distortion.undistort(
                    new InhomogeneousPoint2D(KANNALA_BRANDT_DISTORTED[i][0], KANNALA_BRANDT_DISTORTED[i][1]));
            assertEquals(UNDISTORTED[i][0], undistorted.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(UNDISTORTED[i][1], undistorted.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that un-distorting a distorted point on a grid recovers it.
     */
    @Test
    void undistort_whenGridOfDistortedPoints_recoversOriginalPoints() throws Exception {
        final var distortion = new ThinPrismFisheyeDistortion(PARAMETERS);

        for (var i = -6; i <= 6; i++) {
            for (var j = -6; j <= 6; j++) {
                final var original = new InhomogeneousPoint2D(i * 0.2, j * 0.2);

                final var distorted = distortion.distort(original);
                final var result = distortion.undistort(distorted);

                assertEquals(original.getInhomX(), result.getInhomX(), ABSOLUTE_ERROR);
                assertEquals(original.getInhomY(), result.getInhomY(), ABSOLUTE_ERROR);
            }
        }
    }

    /**
     * Checks that zero parameters only map the point to the fisheye plane.
     */
    @Test
    void distort_whenZeroParameters_returnsFisheyePlanePoint() throws Exception {
        final var distortion = new ThinPrismFisheyeDistortion();

        final var distorted = distortion.distort(new InhomogeneousPoint2D(0.6, -0.8));
        final var theta = Math.atan(1.0);

        assertEquals(theta * 0.6, distorted.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-theta * 0.8, distorted.getInhomY(), ABSOLUTE_ERROR);

        final var result = distortion.undistort(distorted);
        assertEquals(0.6, result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.8, result.getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the origin is a fixed point in both directions.
     */
    @Test
    void distortAndUndistort_whenOrigin_returnOrigin() throws Exception {
        final var distortion = new ThinPrismFisheyeDistortion(PARAMETERS);
        final var origin = new InhomogeneousPoint2D(0.0, 0.0);

        final var distorted = distortion.distort(origin);
        final var undistorted = distortion.undistort(origin);

        assertEquals(0.0, distorted.getInhomX(), 0.0);
        assertEquals(0.0, distorted.getInhomY(), 0.0);
        assertEquals(0.0, undistorted.getInhomX(), 0.0);
        assertEquals(0.0, undistorted.getInhomY(), 0.0);
    }

    /**
     * Checks that input and output may be the same instance.
     */
    @Test
    void undistort_whenSameInstance_overwritesPoint() throws Exception {
        final var distortion = new ThinPrismFisheyeDistortion(PARAMETERS);
        final var point = new InhomogeneousPoint2D(UNDISTORTED[1][0], UNDISTORTED[1][1]);

        distortion.distort(point, point);
        distortion.undistort(point, point, 100, 1e-14);

        assertEquals(UNDISTORTED[1][0], point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(UNDISTORTED[1][1], point.getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a point whose angle is not below pi/2 cannot be un-distorted.
     */
    @Test
    void undistort_whenAngleIsNotBelowHalfPi_throwsDistortionException() {
        final var distortion = new ThinPrismFisheyeDistortion();

        assertThrows(DistortionException.class, () -> distortion.undistort(new InhomogeneousPoint2D(2.0, 0.0)));
    }

    /**
     * Checks that a point beyond the fold of the model cannot be un-distorted.
     */
    @Test
    void undistort_whenBeyondFold_throwsDistortionException() {
        final var distortion = new ThinPrismFisheyeDistortion(-2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        assertThrows(DistortionException.class, () -> distortion.undistort(new InhomogeneousPoint2D(0.9, 0.0)));
    }

    /**
     * Checks that the image of a point of the outer branch (beyond the fold of the fisheye plane) is un-distorted
     * to a point of the branch of the origin, never to the original point of the outer branch.
     */
    @Test
    void undistort_whenPointIsOnOuterBranch_doesNotReturnOuterBranchPoint() throws Exception {
        // t_d = t (1 - 0.3 t^2) has its fold at t = 1.054; t = 1.5 (outer branch) and t = 0.55 share the image
        final var distortion = new ThinPrismFisheyeDistortion(-0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        final var outer = new InhomogeneousPoint2D(Math.tan(1.5), 0.0);

        final var distorted = distortion.distort(outer);
        final var undistorted = distortion.undistort(distorted);

        assertTrue(undistorted.getInhomX() < Math.tan(1.054));
        final var redistorted = distortion.distort(undistorted);
        assertEquals(distorted.getInhomX(), redistorted.getInhomX(), 1e-9);
    }

    /**
     * Checks that a too small number of iterations or a non-positive tolerance are rejected.
     */
    @Test
    void undistort_whenInvalidIterationsOrTolerance_throwsIllegalArgumentException() {
        final var distortion = new ThinPrismFisheyeDistortion(PARAMETERS);
        final var point = new InhomogeneousPoint2D(0.1, 0.1);

        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 0, 1e-12));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 10, 0.0));
    }

    /**
     * Checks that the distortion survives serialization.
     */
    @Test
    void serialization_whenSerializedAndDeserialized_keepsParameters() throws IOException, ClassNotFoundException {
        final var distortion1 = new ThinPrismFisheyeDistortion(PARAMETERS);

        final var bytes = SerializationHelper.serialize(distortion1);
        final var distortion2 = SerializationHelper.<ThinPrismFisheyeDistortion>deserialize(bytes);

        assertArrayEquals(distortion1.getParameters(), distortion2.getParameters(), 0.0);
        assertEquals(distortion1.getKind(), distortion2.getKind());
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new ThinPrismFisheyeDistortion(PARAMETERS),
                new ThinPrismFisheyeDistortion(new double[8])
        };
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var distortion : distortions) {
            for (final var value : values) {
                for (final var point : new Point2D[]{
                        new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                    final var output = new InhomogeneousPoint2D(1.0, 2.0);

                    assertThrows(DistortionException.class, () -> distortion.distort(point, output));

                    assertEquals(1.0, output.getInhomX(), 0.0);
                    assertEquals(2.0, output.getInhomY(), 0.0);
                }
            }
        }
    }

    @Test
    void undistort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new ThinPrismFisheyeDistortion(PARAMETERS),
                new ThinPrismFisheyeDistortion(new double[8])
        };
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var distortion : distortions) {
            for (final var value : values) {
                for (final var point : new Point2D[]{
                        new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                    final var output = new InhomogeneousPoint2D(1.0, 2.0);

                    assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

                    assertEquals(1.0, output.getInhomX(), 0.0);
                    assertEquals(2.0, output.getInhomY(), 0.0);
                }
            }
        }
    }

    @Test
    void distortAndUndistort_whenPointIsAtInfinity_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new ThinPrismFisheyeDistortion(PARAMETERS),
                new ThinPrismFisheyeDistortion(new double[8])
        };
        final var point = new HomogeneousPoint2D(1.0, 0.0, 0.0);
        for (final var distortion : distortions) {
            final var output = new InhomogeneousPoint2D(1.0, 2.0);

            assertThrows(DistortionException.class, () -> distortion.distort(point, output));
            assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

            assertEquals(1.0, output.getInhomX(), 0.0);
            assertEquals(2.0, output.getInhomY(), 0.0);
        }
    }

    @Test
    void distort_whenResultOverflows_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new ThinPrismFisheyeDistortion(PARAMETERS),
                new ThinPrismFisheyeDistortion(new double[8])
        };
        for (final var distortion : distortions) {
            final var point = new InhomogeneousPoint2D(1e200, 0.0);
            final var output = new InhomogeneousPoint2D(1.0, 2.0);

            final var e = assertThrows(DistortionException.class, () -> distortion.distort(point, output));

            assertEquals("Non finite result", e.getMessage());
            assertEquals(1.0, output.getInhomX(), 0.0);
            assertEquals(2.0, output.getInhomY(), 0.0);
        }
    }

    @Test
    void copy_whenCalled_returnsEqualIndependentInstance() throws NotSupportedException, DistortionException {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});
        final Distortion reference = source;

        final var copy = reference.copy();

        assertNotSame(source, copy);
        assertEquals(ThinPrismFisheyeDistortion.class, copy.getClass());
        assertEquals(source.getKind(), copy.getKind());
        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);

        // independence in both directions
        final var sourceParameters = source.getParameters();
        final var copyParameters = copy.getParameters();
        copy.setParameters(new double[]{0.02, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        assertArrayEquals(sourceParameters, source.getParameters(), 0.0);
        source.setParameters(new double[]{0.02, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        copy.setParameters(copyParameters);
        assertArrayEquals(copyParameters, copy.getParameters(), 0.0);
    }

    @Test
    void constructor_whenCopyingInstance_copiesState() throws NotSupportedException, DistortionException {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});

        final var copy = new ThinPrismFisheyeDistortion(source);

        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);
    }

    @Test
    void constructor_whenCopyingNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new ThinPrismFisheyeDistortion((ThinPrismFisheyeDistortion) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesStateAndCachedValues() throws NotSupportedException, DistortionException {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});
        final var other = new ThinPrismFisheyeDistortion(new double[]{0.02, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

        source.copyFrom(other);

        assertArrayEquals(other.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(source, other);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState()
            throws NotSupportedException, DistortionException {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});
        final var expected = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});
        final Distortion different = new BrownConradyDistortion();

        assertThrows(IllegalArgumentException.class, () -> source.copyFrom(different));

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});

        assertThrows(NullPointerException.class, () -> source.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() throws NotSupportedException, DistortionException {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});
        final var expected = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});

        source.copyFrom(source);

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() throws NotSupportedException, DistortionException {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});
        final var result = new ThinPrismFisheyeDistortion(new double[]{0.02, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

        source.copyTo(result);

        assertArrayEquals(source.getParameters(), result.getParameters(), 0.0);
        assertSameMapping(source, result);
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsResult() {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});
        final Distortion result = new BrownConradyDistortion();
        final var expected = result.getParameters();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertArrayEquals(expected, result.getParameters(), 0.0);
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new ThinPrismFisheyeDistortion(new double[]{0.01, -0.002, 0.001, 0.0005, 0.0003, -0.0001, 0.0002, -0.0002});

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    private static void assertSameMapping(final Distortion expected, final Distortion actual)
            throws NotSupportedException, DistortionException {
        final var point = new InhomogeneousPoint2D(0.3, -0.2);
        final var expectedDistorted = expected.distort(point);
        final var actualDistorted = actual.distort(point);
        assertEquals(expectedDistorted.getInhomX(), actualDistorted.getInhomX(), 0.0);
        assertEquals(expectedDistorted.getInhomY(), actualDistorted.getInhomY(), 0.0);

        final var expectedUndistorted = expected.undistort(expectedDistorted);
        final var actualUndistorted = actual.undistort(actualDistorted);
        assertEquals(expectedUndistorted.getInhomX(), actualUndistorted.getInhomX(), 0.0);
        assertEquals(expectedUndistorted.getInhomY(), actualUndistorted.getInhomY(), 0.0);
    }
}
