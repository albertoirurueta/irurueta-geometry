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
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class DivisionDistortionTest {

    private static final double LAMBDA = -0.2;

    private static final double ABSOLUTE_ERROR = 1e-9;

    // Values computed with mpmath (40 digits) from the published formula, as neither OpenCV nor COLMAP has this
    // model. Each row is: undistorted x, y, distorted x, y.
    private static final double[][] REFERENCE = {
            {0.1, -0.2, 0.09901951359278482, -0.19803902718556965},
            {0.3, 0.25, 0.2913689220453877, 0.2428074350378231},
            {-0.45, 0.35, -0.42402882472678527, 0.3298001970097219},
            {0.5, -0.5, 0.458039891549808, -0.458039891549808},
            {-0.6, -0.4, -0.5479557186100423, -0.3653038124066949}
    };

    /**
     * Parameters set from a range of an array are the ones of a distortion built with them, including any cached
     * value, and they can be copied back into a range of another array.
     *
     * @throws Exception never expected.
     */
    @Test
    void setParameters_whenTakenFromARange_matchesFreshInstance() throws Exception {
        final var values = new double[]{-0.15};
        final var source = new double[values.length + 3];
        System.arraycopy(values, 0, source, 2, values.length);
        final var distortion = new DivisionDistortion();

        distortion.setParameters(source, 2);
        source[2] = 0.0;

        final var expected = new DivisionDistortion(values);
        assertEquals(values.length, distortion.getNumberOfParameters());
        assertArrayEquals(values, distortion.getParameters());
        assertEquals(expected.getLambda(), distortion.getLambda());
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

    @Test
    void constructor_whenNoArguments_hasZeroParameters() {
        final var distortion = new DivisionDistortion();

        assertArrayEquals(new double[]{0.0}, distortion.getParameters(), 0.0);
        assertEquals(0.0, distortion.getLambda(), 0.0);
        assertEquals(DistortionKind.DIVISION_DISTORTION, distortion.getKind());
    }

    @Test
    void constructor_whenLambda_storesLambda() {
        final var distortion = new DivisionDistortion(LAMBDA);

        assertEquals(LAMBDA, distortion.getLambda(), 0.0);
        assertThrows(IllegalArgumentException.class, () -> new DivisionDistortion(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new DivisionDistortion(Double.POSITIVE_INFINITY));
    }

    @Test
    void constructor_whenArray_storesLambda() {
        final var distortion = new DivisionDistortion(new double[]{LAMBDA});

        assertEquals(LAMBDA, distortion.getLambda(), 0.0);
    }

    @Test
    void constructor_whenWrongLengthOrNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new DivisionDistortion((double[]) null));
        assertThrows(IllegalArgumentException.class, () -> new DivisionDistortion(new double[0]));
        assertThrows(IllegalArgumentException.class, () -> new DivisionDistortion(new double[2]));
    }

    @Test
    void setLambda_whenFinite_updatesParameters() {
        final var distortion = new DivisionDistortion();

        distortion.setLambda(0.3);

        assertEquals(0.3, distortion.getLambda(), 0.0);
        assertArrayEquals(new double[]{0.3}, distortion.getParameters(), 0.0);
    }

    @Test
    void setLambda_whenNotFinite_throwsIllegalArgumentException() {
        final var distortion = new DivisionDistortion(LAMBDA);

        assertThrows(IllegalArgumentException.class, () -> distortion.setLambda(Double.NaN));
        assertEquals(LAMBDA, distortion.getLambda(), 0.0);
    }

    @Test
    void setParameters_whenWrongLength_throwsIllegalArgumentException() {
        final var distortion = new DivisionDistortion();

        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(new double[2]));
    }

    @Test
    void flags_whenQueried_areClosedFormBothWays() {
        final var distortion = new DivisionDistortion(LAMBDA);

        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
        assertTrue(distortion.isDistortClosedForm());
        assertTrue(distortion.isUndistortClosedForm());
    }

    @Test
    void distort_whenReferencePoints_matchesReferenceValues() throws Exception {
        final var distortion = new DivisionDistortion(LAMBDA);

        for (final var row : REFERENCE) {
            final var result = distortion.distort(new InhomogeneousPoint2D(row[0], row[1]));

            assertEquals(row[2], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(row[3], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void undistort_whenReferencePoints_matchesReferenceValues() throws Exception {
        final var distortion = new DivisionDistortion(LAMBDA);

        for (final var row : REFERENCE) {
            final var result = distortion.undistort(new InhomogeneousPoint2D(row[2], row[3]));

            assertEquals(row[0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(row[1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void undistort_whenCustomIterationsAndTolerance_ignoresThem() throws Exception {
        final var distortion = new DivisionDistortion(LAMBDA);
        final var distorted = new InhomogeneousPoint2D(REFERENCE[0][2], REFERENCE[0][3]);
        final var result = new InhomogeneousPoint2D();

        distortion.undistort(distorted, result, 1, 1e-3);

        assertEquals(REFERENCE[0][0], result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(REFERENCE[0][1], result.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void undistort_whenInvalidIterationsOrTolerance_throwsIllegalArgumentException() {
        final var distortion = new DivisionDistortion(LAMBDA);
        final var point = new InhomogeneousPoint2D(0.1, 0.1);

        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 0, 1e-9));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 10, 0.0));
    }

    @Test
    void distortUndistort_whenGrid_roundTripRecoversPoint() throws Exception {
        for (final var lambda : new double[]{-0.2, 0.0, 0.1}) {
            final var distortion = new DivisionDistortion(lambda);
            for (var i = -7; i <= 7; i++) {
                for (var j = -7; j <= 7; j++) {
                    final var point = new InhomogeneousPoint2D(i * 0.1, j * 0.1);

                    final var distorted = distortion.distort(point);
                    final var undistorted = distortion.undistort(distorted);

                    assertEquals(point.getInhomX(), undistorted.getInhomX(), ABSOLUTE_ERROR);
                    assertEquals(point.getInhomY(), undistorted.getInhomY(), ABSOLUTE_ERROR);
                }
            }
        }
    }

    @Test
    void distortUndistort_whenZeroLambda_isIdentity() throws Exception {
        final var distortion = new DivisionDistortion();
        final var point = new InhomogeneousPoint2D(0.4, -0.3);

        final var distorted = distortion.distort(point);
        final var undistorted = distortion.undistort(point);

        assertEquals(0.4, distorted.getInhomX(), 0.0);
        assertEquals(-0.3, distorted.getInhomY(), 0.0);
        assertEquals(0.4, undistorted.getInhomX(), 0.0);
        assertEquals(-0.3, undistorted.getInhomY(), 0.0);
    }

    @Test
    void distortUndistort_whenOrigin_mapsToOrigin() throws Exception {
        final var distortion = new DivisionDistortion(LAMBDA);
        final var origin = new InhomogeneousPoint2D(0.0, 0.0);

        final var distorted = distortion.distort(origin);
        final var undistorted = distortion.undistort(origin);

        assertEquals(0.0, distorted.getInhomX(), 0.0);
        assertEquals(0.0, distorted.getInhomY(), 0.0);
        assertEquals(0.0, undistorted.getInhomX(), 0.0);
        assertEquals(0.0, undistorted.getInhomY(), 0.0);
    }

    @Test
    void distort_whenSameInstanceAsInputAndOutput_overwritesPoint() throws Exception {
        final var distortion = new DivisionDistortion(LAMBDA);
        final var point = new InhomogeneousPoint2D(REFERENCE[1][0], REFERENCE[1][1]);

        distortion.distort(point, point);

        assertEquals(REFERENCE[1][2], point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(REFERENCE[1][3], point.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void distort_whenNegativeRootArgument_throwsDistortionException() {
        final var distortion = new DivisionDistortion(1.0);
        final var point = new InhomogeneousPoint2D(0.6, 0.0);

        assertThrows(DistortionException.class, () -> distortion.distort(point));
    }

    @Test
    void distort_whenRootArgumentIsZero_returnsFinitePoint() throws Exception {
        final var distortion = new DivisionDistortion(1.0);

        final var result = distortion.distort(new InhomogeneousPoint2D(0.5, 0.0));

        assertEquals(1.0, result.getInhomX(), ABSOLUTE_ERROR);
    }

    @Test
    void undistort_whenDenominatorNotPositive_throwsDistortionException() {
        final var distortion = new DivisionDistortion(-1.0);

        assertThrows(DistortionException.class, () -> distortion.undistort(new InhomogeneousPoint2D(1.0, 0.0)));
        assertThrows(DistortionException.class, () -> distortion.undistort(new InhomogeneousPoint2D(2.0, 0.0)));
    }

    @Test
    void undistort_whenPointIsBeyondFold_throwsDistortionException() {
        final var distortion = new DivisionDistortion(1.0);

        final var exception = assertThrows(DistortionException.class,
                () -> distortion.undistort(new InhomogeneousPoint2D(2.0, 0.0)));
        assertEquals("Point is beyond the fold of the distortion model", exception.getMessage());
        assertThrows(DistortionException.class, () -> distortion.undistort(new InhomogeneousPoint2D(1.0, 1.0)));
    }

    @Test
    void undistort_whenPointIsTheFold_returnsPointOnInnerBranch() throws Exception {
        final var lambdas = new double[]{0.1, 0.5, 1.0, 3.0, 7.7};
        final var angles = new double[]{0.0, 0.3, 1.0, 2.5, -1.2};
        for (final var lambda : lambdas) {
            final var distortion = new DivisionDistortion(lambda);
            // the fold is at r_d = 1 / sqrt(lambda), where lambda r_d^2 is 1 up to rounding, and it is the image of
            // r_u = r_d / 2
            final var radius = 1.0 / Math.sqrt(lambda);
            for (final var angle : angles) {
                final var distorted = new InhomogeneousPoint2D(radius * Math.cos(angle), radius * Math.sin(angle));

                final var undistorted = distortion.undistort(distorted);

                assertEquals(0.5 * distorted.getInhomX(), undistorted.getInhomX(), ABSOLUTE_ERROR);
                assertEquals(0.5 * distorted.getInhomY(), undistorted.getInhomY(), ABSOLUTE_ERROR);
            }
        }
    }

    @Test
    void undistort_whenNegativeLambdaAndLargeRadius_isNotRestrictedByFold() throws Exception {
        final var distortion = new DivisionDistortion(-0.2);

        final var undistorted = distortion.undistort(new InhomogeneousPoint2D(2.0, 0.0));

        assertEquals(2.0 / (1.0 - 0.2 * 4.0), undistorted.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, undistorted.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void serialize_whenRoundTrip_preservesState() throws IOException, ClassNotFoundException {
        final var distortion1 = new DivisionDistortion(LAMBDA);

        final var bytes = SerializationHelper.serialize(distortion1);
        final var distortion2 = SerializationHelper.<DivisionDistortion>deserialize(bytes);

        assertArrayEquals(distortion1.getParameters(), distortion2.getParameters(), 0.0);
        assertEquals(distortion1.getKind(), distortion2.getKind());
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new DivisionDistortion(-0.2),
                new DivisionDistortion(0.0),
                new DivisionDistortion(0.2)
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
                new DivisionDistortion(-0.2),
                new DivisionDistortion(0.0),
                new DivisionDistortion(0.2)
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
                new DivisionDistortion(-0.2),
                new DivisionDistortion(0.0),
                new DivisionDistortion(0.2)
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
                new DivisionDistortion(-0.2),
                new DivisionDistortion(0.2)
        };
        for (final var distortion : distortions) {
            final var point = new InhomogeneousPoint2D(1e200, 0.0);
            final var output = new InhomogeneousPoint2D(1.0, 2.0);

            assertThrows(DistortionException.class, () -> distortion.distort(point, output));

            assertEquals(1.0, output.getInhomX(), 0.0);
            assertEquals(2.0, output.getInhomY(), 0.0);
        }
    }

    @Test
    void distort_whenLambdaIsZeroAndSquaredRadiusOverflows_throwsDistortionException() {
        final var distortion = new DivisionDistortion(0.0);
        final var point = new InhomogeneousPoint2D(1e200, 0.0);
        final var result = new InhomogeneousPoint2D(1.0, 2.0);

        final var e = assertThrows(DistortionException.class, () -> distortion.distort(point, result));

        assertEquals("Non finite result", e.getMessage());
        assertEquals(1.0, result.getInhomX(), 0.0);
        assertEquals(2.0, result.getInhomY(), 0.0);
    }

    @Test
    void copy_whenCalled_returnsEqualIndependentInstance() throws NotSupportedException, DistortionException {
        final var source = new DivisionDistortion(new double[]{-0.2});
        final Distortion reference = source;

        final var copy = reference.copy();

        assertNotSame(source, copy);
        assertEquals(DivisionDistortion.class, copy.getClass());
        assertEquals(source.getKind(), copy.getKind());
        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);

        // independence in both directions
        final var sourceParameters = source.getParameters();
        final var copyParameters = copy.getParameters();
        copy.setParameters(new double[]{0.1});
        assertArrayEquals(sourceParameters, source.getParameters(), 0.0);
        source.setParameters(new double[]{0.1});
        copy.setParameters(copyParameters);
        assertArrayEquals(copyParameters, copy.getParameters(), 0.0);
    }

    @Test
    void constructor_whenCopyingInstance_copiesState() throws NotSupportedException, DistortionException {
        final var source = new DivisionDistortion(new double[]{-0.2});

        final var copy = new DivisionDistortion(source);

        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);
    }

    @Test
    void constructor_whenCopyingNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new DivisionDistortion((DivisionDistortion) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesStateAndCachedValues() throws NotSupportedException, DistortionException {
        final var source = new DivisionDistortion(new double[]{-0.2});
        final var other = new DivisionDistortion(new double[]{0.1});

        source.copyFrom(other);

        assertArrayEquals(other.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(source, other);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState()
            throws NotSupportedException, DistortionException {
        final var source = new DivisionDistortion(new double[]{-0.2});
        final var expected = new DivisionDistortion(new double[]{-0.2});
        final Distortion different = new BrownConradyDistortion();

        assertThrows(IllegalArgumentException.class, () -> source.copyFrom(different));

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var source = new DivisionDistortion(new double[]{-0.2});

        assertThrows(NullPointerException.class, () -> source.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() throws NotSupportedException, DistortionException {
        final var source = new DivisionDistortion(new double[]{-0.2});
        final var expected = new DivisionDistortion(new double[]{-0.2});

        source.copyFrom(source);

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() throws NotSupportedException, DistortionException {
        final var source = new DivisionDistortion(new double[]{-0.2});
        final var result = new DivisionDistortion(new double[]{0.1});

        source.copyTo(result);

        assertArrayEquals(source.getParameters(), result.getParameters(), 0.0);
        assertSameMapping(source, result);
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsResult() {
        final var source = new DivisionDistortion(new double[]{-0.2});
        final Distortion result = new BrownConradyDistortion();
        final var expected = result.getParameters();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertArrayEquals(expected, result.getParameters(), 0.0);
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new DivisionDistortion(new double[]{-0.2});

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
