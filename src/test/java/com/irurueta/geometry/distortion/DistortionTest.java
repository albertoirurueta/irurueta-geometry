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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;
import java.io.ObjectStreamClass;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class DistortionTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * A distortion not defined in this library inherits the offset methods, which use its getter and setter.
     */
    @Test
    void parameters_whenNotOverridden_usesGetterAndSetter() {
        final var distortion = new ExternalDistortion();
        final var result = new double[3];

        distortion.setParameters(new double[]{0.0, 3.0, 4.0}, 1);
        distortion.parameters(result, 1);

        assertEquals(2, distortion.getNumberOfParameters());
        assertArrayEquals(new double[]{0.0, 3.0, 4.0}, result);
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(result, 2));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null, 0));
        assertThrows(IllegalArgumentException.class, () -> distortion.parameters(result, 2));
        assertThrows(IllegalArgumentException.class, () -> distortion.parameters(null, 0));
        assertArrayEquals(new double[]{3.0, 4.0}, distortion.getParameters());
    }

    /**
     * Serialization versions are the ones that the classes had before declaring them, so that instances serialized
     * by previous releases can still be read.
     */
    @Test
    void constants_whenSerializationVersions_keepPreviousValues() {
        assertEquals(6564731538586836869L,
                ObjectStreamClass.lookup(Distortion.class).getSerialVersionUID());
        assertEquals(3906481192689087797L,
                ObjectStreamClass.lookup(RadialDistortion.class).getSerialVersionUID());
        assertEquals(-2090752702515849555L,
                ObjectStreamClass.lookup(InverseDistortion.class).getSerialVersionUID());
    }

    @Test
    void distort_whenSinglePoint_returnsDistortedPoint() throws NotSupportedException, DistortionException {
        final var distortion = new RadialDistortion(-0.25, 0.08);

        final var result = distortion.distort(new InhomogeneousPoint2D(0.1, -0.2));

        assertEquals(0.09877, result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.19754, result.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void distort_whenList_returnsDistortedPoints() throws NotSupportedException, DistortionException {
        final var distortion = new RadialDistortion(-0.25, 0.08);
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.1, -0.2),
                new InhomogeneousPoint2D(0.5, -0.5));

        final var result = distortion.distort(points);

        assertEquals(2, result.size());
        assertEquals(0.09877, result.get(0).getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.4475, result.get(1).getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void distort_whenListsOfDifferentSize_throwsIllegalArgumentException() {
        final var distortion = new RadialDistortion(-0.25, 0.08);
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.1, -0.2));
        final var output = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> distortion.distort(points, output));
    }

    @Test
    void undistort_whenSinglePoint_returnsUndistortedPoint() throws NotSupportedException, DistortionException {
        final var distortion = new RadialDistortion(-0.25, 0.08);
        final var distorted = distortion.distort(new InhomogeneousPoint2D(0.1, -0.2));

        final var result = distortion.undistort(distorted);

        assertEquals(0.1, result.getInhomX(), 1e-4);
        assertEquals(-0.2, result.getInhomY(), 1e-4);
    }

    @Test
    void undistort_whenList_returnsUndistortedPoints() throws NotSupportedException, DistortionException {
        final var distortion = new RadialDistortion(-0.25, 0.08);
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.1, -0.2),
                new InhomogeneousPoint2D(0.3, 0.25));
        final var distorted = distortion.distort(points);

        final var result = distortion.undistort(distorted);

        assertEquals(2, result.size());
        for (var i = 0; i < 2; i++) {
            assertTrue(Math.abs(points.get(i).getInhomX() - result.get(i).getInhomX()) < 1e-4);
            assertTrue(Math.abs(points.get(i).getInhomY() - result.get(i).getInhomY()) < 1e-4);
        }
    }

    @Test
    void undistort_whenListsOfDifferentSize_throwsIllegalArgumentException() {
        final var distortion = new RadialDistortion(-0.25, 0.08);
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.1, -0.2));
        final var output = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(points, output));
    }

    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void create_whenEveryKind_returnsExpectedClassKindAndParameters(final DistortionKind kind) {
        final var parameters = parametersOf(kind);

        final var distortion = Distortion.create(kind, parameters);

        assertEquals(expectedClassOf(kind), distortion.getClass());
        assertEquals(kind, distortion.getKind());
        assertArrayEquals(parameters, distortion.getParameters(), 0.0);
    }

    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void create_whenInputArrayModified_doesNotAffectDistortion(final DistortionKind kind) {
        final var parameters = parametersOf(kind);
        final var expected = parameters.clone();

        final var distortion = Distortion.create(kind, parameters);
        parameters[0] += 1.0;

        assertArrayEquals(expected, distortion.getParameters(), 0.0);
        assertNotSame(parameters, distortion.getParameters());
    }

    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void create_whenNullArguments_throwsIllegalArgumentException(final DistortionKind kind) {
        final var parameters = parametersOf(kind);

        assertThrows(IllegalArgumentException.class, () -> Distortion.create(kind, null));
        assertThrows(IllegalArgumentException.class, () -> Distortion.create(null, parameters));
    }

    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void create_whenWrongLength_throwsIllegalArgumentException(final DistortionKind kind) {
        final var tooLong = new double[kind.getNumParameters() + 1];
        final var tooShort = new double[kind.getNumParameters() - 1];

        assertThrows(IllegalArgumentException.class, () -> Distortion.create(kind, tooLong));
        assertThrows(IllegalArgumentException.class, () -> Distortion.create(kind, tooShort));
    }

    @Test
    void create_whenBrownRadialWithAnyLength_returnsRadialDistortion() {
        final var distortion = Distortion.create(DistortionKind.BROWN_RADIAL_DISTORTION,
                new double[]{-0.1, 0.02, 0.003});

        assertArrayEquals(new double[]{-0.1, 0.02, 0.003}, distortion.getParameters(), 0.0);
    }

    @Test
    void distortUndistort_whenListOverloadsOfBrownConrady_matchSinglePointResults()
            throws NotSupportedException, DistortionException {
        final var distortion = Distortion.create(DistortionKind.BROWN_CONRADY_DISTORTION,
                new double[]{-0.28, 0.09, 0.0012, -0.0008, -0.012});
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.1, -0.2),
                new InhomogeneousPoint2D(0.3, 0.25), new InhomogeneousPoint2D(-0.45, 0.35));

        final var distorted = distortion.distort(points);
        final var undistorted = distortion.undistort(distorted);

        assertEquals(3, distorted.size());
        assertEquals(3, undistorted.size());
        for (var i = 0; i < 3; i++) {
            final var single = distortion.distort(points.get(i));
            assertEquals(single.getInhomX(), distorted.get(i).getInhomX(), 0.0);
            assertEquals(single.getInhomY(), distorted.get(i).getInhomY(), 0.0);
            assertEquals(points.get(i).getInhomX(), undistorted.get(i).getInhomX(), ABSOLUTE_ERROR);
            assertEquals(points.get(i).getInhomY(), undistorted.get(i).getInhomY(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void distortUndistort_whenOutputListLargerThanInput_throwsIllegalArgumentException() {
        final var distortion = Distortion.create(DistortionKind.DIVISION_DISTORTION, new double[]{-0.2});
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.1, -0.2));
        final var output = new ArrayList<Point2D>(List.of(Point2D.create(), Point2D.create()));

        assertThrows(IllegalArgumentException.class, () -> distortion.distort(points, output));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(points, output));
    }

    private static double[] parametersOf(final DistortionKind kind) {
        return switch (kind) {
            case BROWN_RADIAL_DISTORTION -> new double[]{-0.25, 0.08};
            case BROWN_CONRADY_DISTORTION -> new double[]{-0.28, 0.09, 0.0012, -0.0008, -0.012};
            case RATIONAL_DISTORTION -> new double[]{0.15, -0.05, 0.0011, -0.0009, 0.01, 0.35, 0.06, 0.004};
            case KANNALA_BRANDT_DISTORTION -> new double[]{-0.035, 0.012, -0.006, 0.001};
            case FIELD_OF_VIEW_DISTORTION -> new double[]{0.9};
            case THIN_PRISM_FISHEYE_DISTORTION ->
                    new double[]{-0.035, 0.012, 0.0012, -0.0008, -0.006, 0.001, 0.0005, -0.0007};
            case DIVISION_DISTORTION -> new double[]{-0.2};
        };
    }

    private static Class<? extends Distortion> expectedClassOf(final DistortionKind kind) {
        return switch (kind) {
            case BROWN_RADIAL_DISTORTION -> RadialDistortion.class;
            case BROWN_CONRADY_DISTORTION -> BrownConradyDistortion.class;
            case RATIONAL_DISTORTION -> RationalDistortion.class;
            case KANNALA_BRANDT_DISTORTION -> KannalaBrandtDistortion.class;
            case FIELD_OF_VIEW_DISTORTION -> FieldOfViewDistortion.class;
            case THIN_PRISM_FISHEYE_DISTORTION -> ThinPrismFisheyeDistortion.class;
            case DIVISION_DISTORTION -> DivisionDistortion.class;
        };
    }

    /**
     * Distortion implementing only the abstract methods, which does nothing to points.
     */
    private static class ExternalDistortion extends Distortion {

        /**
         * Parameters.
         */
        private double[] values = new double[2];

        @Override
        public ExternalDistortion copy() {
            final var result = new ExternalDistortion();
            result.copyFrom(this);
            return result;
        }

        @Override
        public void copyFrom(final Distortion other) {
            values = other.getParameters();
        }

        @Override
        public void distort(final Point2D undistortedPoint, final Point2D distortedPoint) {
            distortedPoint.copyFrom(undistortedPoint);
        }

        @Override
        public void undistort(final Point2D distortedPoint, final Point2D undistortedPoint) {
            undistortedPoint.copyFrom(distortedPoint);
        }

        @Override
        public boolean canDistort() {
            return true;
        }

        @Override
        public boolean canUndistort() {
            return true;
        }

        @Override
        public DistortionKind getKind() {
            return DistortionKind.BROWN_RADIAL_DISTORTION;
        }

        @Override
        public double[] getParameters() {
            return values.clone();
        }

        @Override
        public void setParameters(final double[] parameters) {
            values = parameters.clone();
        }

        @Override
        public boolean isDistortClosedForm() {
            return true;
        }

        @Override
        public boolean isUndistortClosedForm() {
            return true;
        }
    }
}
