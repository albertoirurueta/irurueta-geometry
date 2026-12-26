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
import com.sun.management.ThreadMXBean;
import java.lang.management.ManagementFactory;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class NormalizedDistortionTest {

    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * The offset methods reject null arrays and ranges that do not fit, without modifying anything.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void setParameters_whenRangeIsInvalid_throwsIllegalArgumentException(final DistortionKind kind) {
        final var initial = new double[kind.getNumParameters()];
        Arrays.fill(initial, 0.25);
        final var distortion = Distortion.create(kind, initial);
        final var array = new double[initial.length + 1];

        for (final var offset : new int[]{-1, 2, Integer.MAX_VALUE}) {
            assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(array, offset));
            assertThrows(IllegalArgumentException.class, () -> distortion.parameters(array, offset));
        }
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null, 0));
        assertThrows(IllegalArgumentException.class, () -> distortion.parameters(null, 0));

        assertArrayEquals(initial, distortion.getParameters());
        assertArrayEquals(new double[initial.length + 1], array);
    }

    /**
     * Values that are not finite are rejected, without modifying the distortion.
     */
    @Test
    void setParameters_whenRangeHasNonFiniteValue_throwsIllegalArgumentException() {
        final var distortion = new BrownConradyDistortion(0.1, 0.2, 0.3, 0.4, 0.5);

        assertThrows(IllegalArgumentException.class,
                () -> distortion.setParameters(new double[]{1.0, 2.0, Double.NaN, 4.0, 5.0}, 0));

        assertArrayEquals(new double[]{0.1, 0.2, 0.3, 0.4, 0.5}, distortion.getParameters());
    }

    /**
     * Reading and writing parameters through arrays, and interpolating them, creates no objects after the first
     * call, whether the model folds or not.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void setParameters_whenRepeatedWithARange_allocatesNoMemory(final DistortionKind kind) {
        final var n = kind.getNumParameters();
        final var values = new double[2 * n];
        Arrays.fill(values, 0, n, 0.25);
        Arrays.fill(values, n, 2 * n, -0.5);
        final var distortion = (NormalizedDistortion) Distortion.create(kind, Arrays.copyOf(values, n));
        final var other = (NormalizedDistortion) distortion.copy();
        final var result = new double[n];
        // the field of view has no negative values
        final var last = kind == DistortionKind.FIELD_OF_VIEW_DISTORTION ? 0 : n;
        final var counter = new int[1];

        assertNoAllocations(() -> {
            distortion.setParameters(values, counter[0]++ % 2 == 0 ? 0 : last);
            distortion.parameters(result, 0);
            distortion.getNumberOfParameters();
        });
        assertNoAllocations(() -> distortion.setInterpolatedParameters(other, distortion, 0.5));
    }

    /**
     * Interpolated parameters are exact at both ends, and either distortion can be the one receiving them.
     */
    @Test
    void setInterpolatedParameters_whenValid_interpolatesLinearly() {
        final var a = new DivisionDistortion(-0.1);
        final var b = new DivisionDistortion(-0.3);
        final var result = new DivisionDistortion();

        result.setInterpolatedParameters(a, b, 0.0);
        assertEquals(-0.1, result.getLambda());
        result.setInterpolatedParameters(a, b, 1.0);
        assertEquals(-0.3, result.getLambda());
        a.setInterpolatedParameters(a, b, 0.5);
        assertEquals(-0.2, a.getLambda(), ABSOLUTE_ERROR);
        assertEquals(-0.3, b.getLambda());
    }

    /**
     * Other classes, kinds or numbers of parameters, and invalid factors, are rejected without modifying anything.
     */
    @Test
    void setInterpolatedParameters_whenArgumentsAreInvalid_throwsIllegalArgumentException() {
        final var result = new DivisionDistortion(-0.1);
        final var valid = new DivisionDistortion(-0.2);
        final var scale = new ScaleDistortion(new double[]{0.5});
        final var variable = new VariableDistortion(new double[]{0.1});

        assertThrows(IllegalArgumentException.class, () -> result.setInterpolatedParameters(null, valid, 0.5));
        assertThrows(IllegalArgumentException.class, () -> result.setInterpolatedParameters(valid, null, 0.5));
        assertThrows(IllegalArgumentException.class, () -> result.setInterpolatedParameters(scale, valid, 0.5));
        assertThrows(IllegalArgumentException.class, () -> result.setInterpolatedParameters(valid, scale, 0.5));
        assertThrows(IllegalArgumentException.class,
                () -> variable.setInterpolatedParameters(variable, new VariableDistortion(new double[2]), 0.5));
        for (final var t : new double[]{-0.1, 1.1, Double.NaN}) {
            assertThrows(IllegalArgumentException.class, () -> result.setInterpolatedParameters(valid, valid, t));
        }

        assertEquals(-0.1, result.getLambda());
        assertArrayEquals(new double[]{0.1}, variable.getParameters());
    }

    /**
     * Setting parameters of the same length keeps the owned array private, and another length replaces it.
     */
    @Test
    void setParameters_whenLengthChanges_replacesParameters() {
        final var distortion = new VariableDistortion(new double[]{0.1, 0.2});
        final var values = new double[]{0.3, 0.4, 0.5};

        distortion.setParameters(values);
        distortion.setParameters(values, 0);
        values[0] = 1.0;

        assertEquals(3, distortion.getNumberOfParameters());
        assertArrayEquals(new double[]{0.3, 0.4, 0.5}, distortion.getParameters());
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(50, NormalizedDistortion.DEFAULT_MAX_ITERS);
        assertEquals(1e-12, NormalizedDistortion.DEFAULT_TOLERANCE, 0.0);
    }

    @Test
    void constructor_whenValidParameters_storesCopy() {
        final var parameters = new double[]{0.1};
        final var distortion = new ScaleDistortion(parameters);
        parameters[0] = 5.0;

        assertArrayEquals(new double[]{0.1}, distortion.getParameters(), 0.0);
        assertEquals(DistortionKind.DIVISION_DISTORTION, distortion.getKind());
        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
    }

    @Test
    void constructor_whenInvalidParameters_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new ScaleDistortion(null));
        assertThrows(IllegalArgumentException.class, () -> new ScaleDistortion(new double[2]));
        assertThrows(IllegalArgumentException.class, () -> new ScaleDistortion(new double[]{Double.NaN}));
        assertThrows(IllegalArgumentException.class,
                () -> new ScaleDistortion(new double[]{Double.POSITIVE_INFINITY}));
    }

    @Test
    void constructor_whenVariableNumberOfParameters_acceptsAnyLength() {
        final var distortion = new VariableDistortion(new double[]{1.0, 2.0, 3.0});

        assertEquals(3, distortion.getParameters().length);
    }

    @Test
    void getParameters_whenModifyingResult_doesNotChangeDistortion() {
        final var distortion = new ScaleDistortion(new double[]{0.1});

        distortion.getParameters()[0] = 7.0;

        assertArrayEquals(new double[]{0.1}, distortion.getParameters(), 0.0);
        assertNotSame(distortion.getParameters(), distortion.getParameters());
    }

    @Test
    void setParameters_whenValid_replacesParameters() {
        final var distortion = new ScaleDistortion(new double[]{0.1});

        distortion.setParameters(new double[]{0.3});

        assertArrayEquals(new double[]{0.3}, distortion.getParameters(), 0.0);
    }

    @Test
    void distort_whenDifferentPoints_returnsDistortedPoint() throws NotSupportedException, DistortionException {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var input = new InhomogeneousPoint2D(0.2, -0.4);
        final var output = new InhomogeneousPoint2D();

        distortion.distort(input, output);

        assertEquals(0.3, output.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.6, output.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(0.2, input.getInhomX(), 0.0);
    }

    @Test
    void distort_whenSameInstance_overwritesPoint() throws NotSupportedException, DistortionException {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new InhomogeneousPoint2D(0.2, -0.4);

        distortion.distort(point, point);

        assertEquals(0.3, point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.6, point.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void undistort_whenSameInstance_overwritesPoint() throws NotSupportedException, DistortionException {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new InhomogeneousPoint2D(0.3, -0.6);

        distortion.undistort(point, point);

        assertEquals(0.2, point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.4, point.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(50, ScaleDistortion.lastMaxIters);
        assertEquals(1e-12, ScaleDistortion.lastTolerance, 0.0);
    }

    @Test
    void undistort_whenExplicitIterationsAndTolerance_passesThem() throws NotSupportedException,
            DistortionException {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new InhomogeneousPoint2D(0.3, -0.6);

        distortion.undistort(point, point, 7, 1e-6);

        assertEquals(7, ScaleDistortion.lastMaxIters);
        assertEquals(1e-6, ScaleDistortion.lastTolerance, 0.0);
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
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

    @Test
    void undistort_whenPointIsNotFinite_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var value : values) {
            for (final var point : new Point2D[]{
                    new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                final var output = new InhomogeneousPoint2D(1.0, 2.0);

                assertThrows(DistortionException.class, () -> distortion.undistort(point, output));
                assertThrows(DistortionException.class, () -> distortion.undistort(point, output, 5, 1e-6));

                assertEquals(1.0, output.getInhomX(), 0.0);
                assertEquals(2.0, output.getInhomY(), 0.0);
            }
        }
    }

    @Test
    void distortAndUndistort_whenPointIsAtInfinity_throwsDistortionException() {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new HomogeneousPoint2D(1.0, 0.0, 0.0);
        final var output = new InhomogeneousPoint2D(1.0, 2.0);

        assertThrows(DistortionException.class, () -> distortion.distort(point, output));
        assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);
    }

    @Test
    void distortAndUndistort_whenResultIsNotFinite_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new ScaleDistortion(new double[]{Double.MAX_VALUE});
        final var point = new InhomogeneousPoint2D(2.0, 1.0);
        final var output = new InhomogeneousPoint2D(1.0, 2.0);

        // distorting overflows
        assertThrows(DistortionException.class, () -> distortion.distort(point, output));
        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);

        // un-distorting a huge point with a scale below one overflows
        final var shrinking = new ScaleDistortion(new double[]{-0.5});
        final var huge = new InhomogeneousPoint2D(Double.MAX_VALUE, 1.0);
        assertThrows(DistortionException.class, () -> shrinking.undistort(huge, output));
        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);
    }

    @Test
    void undistort_whenNonPositiveIterationsOrTolerance_throwsIllegalArgumentException() {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new InhomogeneousPoint2D(0.3, -0.6);

        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 0, 1e-6));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 5, 0.0));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 5, Double.NaN));
    }

    @Test
    void isDistortClosedForm_whenImplemented_returnsConfiguredValues() {
        final var distortion = new ScaleDistortion(new double[]{0.5});

        assertTrue(distortion.isDistortClosedForm());
        assertTrue(distortion.isUndistortClosedForm());
    }

    @Test
    void copy_whenScaleDistortion_returnsIndependentCopyWithClonedParameters() {
        final var source = new ScaleDistortion(new double[]{0.5});

        final var copy = source.copy();

        assertNotSame(source, copy);
        assertEquals(ScaleDistortion.class, copy.getClass());
        assertArrayEquals(new double[]{0.5}, copy.getParameters(), 0.0);
        copy.setParameters(new double[]{0.25});
        assertArrayEquals(new double[]{0.5}, source.getParameters(), 0.0);
    }

    @Test
    void copyFrom_whenSameClass_copiesParameters() {
        final var destination = new VariableDistortion(new double[]{1.0});
        final var source = new VariableDistortion(new double[]{1.0, 2.0, 3.0});

        destination.copyFrom(source);

        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, destination.getParameters(), 0.0);
        source.setParameters(new double[]{4.0});
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, destination.getParameters(), 0.0);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsParameters() {
        final var destination = new ScaleDistortion(new double[]{0.5});

        assertThrows(IllegalArgumentException.class,
                () -> destination.copyFrom(new VariableDistortion(new double[]{1.0})));

        assertArrayEquals(new double[]{0.5}, destination.getParameters(), 0.0);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new ScaleDistortion(new double[]{0.5});

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    @Test
    void copyTo_whenSameClass_copiesParametersIntoResult() {
        final var source = new ScaleDistortion(new double[]{0.5});
        final var result = new ScaleDistortion(new double[]{0.1});

        source.copyTo(result);

        assertArrayEquals(new double[]{0.5}, result.getParameters(), 0.0);
    }

    /**
     * Asserts that an action allocates no memory once it has been run repeatedly.
     *
     * @param action action to be run.
     */
    private static void assertNoAllocations(final Runnable action) {
        final var bean = allocationBean();
        for (var i = 0; i < 20_000; i++) {
            action.run();
        }
        final var before = bean.getCurrentThreadAllocatedBytes();
        for (var i = 0; i < 10_000; i++) {
            action.run();
        }
        final var allocated = bean.getCurrentThreadAllocatedBytes() - before;

        // less than one byte per call, to ignore unrelated allocations of the JVM
        assertTrue(allocated < 10_000, "allocated bytes: " + allocated);
    }

    /**
     * Gets the bean measuring allocated memory, skipping the test if it is not supported.
     *
     * @return the bean.
     */
    private static ThreadMXBean allocationBean() {
        final var bean = ManagementFactory.getThreadMXBean();
        assumeTrue(bean instanceof ThreadMXBean);
        final var result = (ThreadMXBean) bean;
        assumeTrue(result.isThreadAllocatedMemorySupported() && result.isThreadAllocatedMemoryEnabled());
        return result;
    }

    private static class ScaleDistortion extends NormalizedDistortion {

        private static final long serialVersionUID = 1L;

        private static int lastMaxIters;

        private static double lastTolerance;

        ScaleDistortion(final double[] parameters) {
            super(DistortionKind.DIVISION_DISTORTION, parameters);
        }

        @Override
        public ScaleDistortion copy() {
            return new ScaleDistortion(getParameters());
        }

        @Override
        public boolean isDistortClosedForm() {
            return true;
        }

        @Override
        public boolean isUndistortClosedForm() {
            return true;
        }

        @Override
        protected void distort(final double x, final double y, final double[] result) {
            final var scale = 1.0 + getParameters()[0];
            result[0] = x * scale;
            result[1] = y * scale;
        }

        @Override
        protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                                 final double[] result) {
            lastMaxIters = maxIters;
            lastTolerance = tolerance;
            final var scale = 1.0 + getParameters()[0];
            result[0] = x / scale;
            result[1] = y / scale;
        }
    }

    private static class VariableDistortion extends NormalizedDistortion {

        private static final long serialVersionUID = 1L;

        VariableDistortion(final double[] parameters) {
            super(DistortionKind.BROWN_RADIAL_DISTORTION, parameters);
        }

        @Override
        public VariableDistortion copy() {
            return new VariableDistortion(getParameters());
        }

        @Override
        public boolean isDistortClosedForm() {
            return true;
        }

        @Override
        public boolean isUndistortClosedForm() {
            return false;
        }

        @Override
        protected void distort(final double x, final double y, final double[] result) {
            result[0] = x;
            result[1] = y;
        }

        @Override
        protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                                 final double[] result) {
            result[0] = x;
            result[1] = y;
        }
    }
}
