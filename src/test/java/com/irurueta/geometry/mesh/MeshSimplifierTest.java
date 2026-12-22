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
package com.irurueta.geometry.mesh;

import com.irurueta.geometry.estimators.LockedException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.function.Consumer;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests the behaviour common to every {@link MeshSimplifier}, and its factory.
 */
class MeshSimplifierTest {

    /**
     * Subdivision level of the sphere used in tests, which has 1280 triangles.
     */
    private static final int SPHERE_LEVEL = 3;

    /**
     * Number of quads along each side of the textured grid.
     */
    private static final int GRID_SIZE = 8;

    /**
     * Target ratio used to run a simplification.
     */
    private static final double RATIO = 0.5;

    /**
     * Target number of triangles.
     */
    private static final int TARGET = 100;

    /**
     * Maximum error.
     */
    private static final double MAXIMUM_ERROR = 0.1;

    /**
     * Progress delta different from the default one.
     */
    private static final float PROGRESS_DELTA = 0.2f;

    /**
     * The default factory method creates an edge collapse simplifier.
     */
    @Test
    void create_whenNoMethod_returnsDefaultImplementation() {
        assertEquals(MeshSimplifierMethod.QUADRIC_EDGE_COLLAPSE, MeshSimplifier.DEFAULT_METHOD);
        assertInstanceOf(QuadricEdgeCollapseMeshSimplifier.class, MeshSimplifier.create());
    }

    /**
     * The factory creates the implementation of each method.
     *
     * @param method method of the simplifier.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void create_whenMethod_returnsImplementation(final MeshSimplifierMethod method) {
        final var simplifier = MeshSimplifier.create(method);

        final var expected = switch (method) {
            case QUADRIC_EDGE_COLLAPSE -> QuadricEdgeCollapseMeshSimplifier.class;
            case VERTEX_CLUSTERING -> VertexClusteringMeshSimplifier.class;
        };
        assertInstanceOf(expected, simplifier);
        assertEquals(method, simplifier.getMethod());
    }

    /**
     * A new instance has no stop conditions, no listener, the default progress delta and is not locked.
     *
     * @param method method of the simplifier.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void constructor_whenCreated_hasDefaultValues(final MeshSimplifierMethod method) {
        final var simplifier = MeshSimplifier.create(method);

        assertNull(simplifier.getTargetTriangles());
        assertNull(simplifier.getTargetRatio());
        assertNull(simplifier.getMaximumError());
        assertNull(simplifier.getMaximumRelativeError());
        assertNull(simplifier.getListener());
        assertEquals(MeshSimplifier.DEFAULT_PROGRESS_DELTA, simplifier.getProgressDelta());
        assertFalse(simplifier.isLocked());
    }

    /**
     * A valid target number of triangles is kept, and can be unset.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setTargetTriangles_whenValid_setsValue(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = MeshSimplifier.create(method);

        simplifier.setTargetTriangles(0);
        assertEquals(0, simplifier.getTargetTriangles());

        simplifier.setTargetTriangles(null);
        assertNull(simplifier.getTargetTriangles());
    }

    /**
     * A negative target number of triangles is rejected and the previous value is kept.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setTargetTriangles_whenNegative_throwsIllegalArgumentException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        simplifier.setTargetTriangles(TARGET);

        assertThrows(IllegalArgumentException.class, () -> simplifier.setTargetTriangles(-1));
        assertEquals(TARGET, simplifier.getTargetTriangles());
    }

    /**
     * Ratios between 0 and 1 are kept, and can be unset.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setTargetRatio_whenValid_setsValue(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = MeshSimplifier.create(method);

        for (final var value : new double[]{0.0, RATIO, 1.0}) {
            simplifier.setTargetRatio(value);
            assertEquals(value, simplifier.getTargetRatio());
        }

        simplifier.setTargetRatio(null);
        assertNull(simplifier.getTargetRatio());
    }

    /**
     * A ratio greater than one is rejected and the previous value is kept.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setTargetRatio_whenGreaterThanOne_throwsIllegalArgumentException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        simplifier.setTargetRatio(RATIO);

        assertThrows(IllegalArgumentException.class, () -> simplifier.setTargetRatio(1.5));
        assertEquals(RATIO, simplifier.getTargetRatio());
    }

    /**
     * A negative ratio is rejected and the previous value is kept.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setTargetRatio_whenNegative_throwsIllegalArgumentException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        simplifier.setTargetRatio(RATIO);

        assertThrows(IllegalArgumentException.class, () -> simplifier.setTargetRatio(-0.1));
        assertEquals(RATIO, simplifier.getTargetRatio());
    }

    /**
     * A NaN ratio is rejected and the previous value is kept.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setTargetRatio_whenNaN_throwsIllegalArgumentException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        simplifier.setTargetRatio(RATIO);

        assertThrows(IllegalArgumentException.class, () -> simplifier.setTargetRatio(Double.NaN));
        assertEquals(RATIO, simplifier.getTargetRatio());
    }

    /**
     * A valid maximum error is kept, and can be unset.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setMaximumError_whenValid_setsValue(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = MeshSimplifier.create(method);

        simplifier.setMaximumError(0.0);
        assertEquals(0.0, simplifier.getMaximumError());

        simplifier.setMaximumError(null);
        assertNull(simplifier.getMaximumError());
    }

    /**
     * A negative or NaN maximum error is rejected and the previous value is kept.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setMaximumError_whenNegativeOrNaN_throwsIllegalArgumentException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        simplifier.setMaximumError(MAXIMUM_ERROR);

        assertThrows(IllegalArgumentException.class, () -> simplifier.setMaximumError(-1.0));
        assertThrows(IllegalArgumentException.class, () -> simplifier.setMaximumError(Double.NaN));
        assertEquals(MAXIMUM_ERROR, simplifier.getMaximumError());
    }

    /**
     * A valid maximum relative error is kept, and can be unset.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setMaximumRelativeError_whenValid_setsValue(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = MeshSimplifier.create(method);

        simplifier.setMaximumRelativeError(0.0);
        assertEquals(0.0, simplifier.getMaximumRelativeError());

        simplifier.setMaximumRelativeError(null);
        assertNull(simplifier.getMaximumRelativeError());
    }

    /**
     * A negative or NaN maximum relative error is rejected and the previous value is kept.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setMaximumRelativeError_whenNegativeOrNaN_throwsIllegalArgumentException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        simplifier.setMaximumRelativeError(MAXIMUM_ERROR);

        assertThrows(IllegalArgumentException.class, () -> simplifier.setMaximumRelativeError(-1.0));
        assertThrows(IllegalArgumentException.class, () -> simplifier.setMaximumRelativeError(Double.NaN));
        assertEquals(MAXIMUM_ERROR, simplifier.getMaximumRelativeError());
    }

    /**
     * A listener is kept, and can be removed.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setListener_whenValid_setsValue(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        final var listener = progressListener(progress -> {
        });

        simplifier.setListener(listener);
        assertEquals(listener, simplifier.getListener());

        simplifier.setListener(null);
        assertNull(simplifier.getListener());
    }

    /**
     * A progress delta between 0 and 1 is kept.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setProgressDelta_whenValid_setsValue(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = MeshSimplifier.create(method);

        for (final var value : new float[]{0.0f, PROGRESS_DELTA, 1.0f}) {
            simplifier.setProgressDelta(value);
            assertEquals(value, simplifier.getProgressDelta());
        }
    }

    /**
     * A progress delta outside 0 and 1 or NaN is rejected and the previous value is kept.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        simplifier.setProgressDelta(PROGRESS_DELTA);

        for (final var value : new float[]{-0.1f, 1.1f, Float.NaN}) {
            assertThrows(IllegalArgumentException.class, () -> simplifier.setProgressDelta(value));
        }
        assertEquals(PROGRESS_DELTA, simplifier.getProgressDelta());
    }

    /**
     * A {@code null} mesh is rejected.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void simplify_whenMeshIsNull_throwsNullPointerException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = createWithRatio(method);

        assertThrows(NullPointerException.class, () -> simplifier.simplify(null));
    }

    /**
     * A run without any stop condition is rejected.
     *
     * @param method method of the simplifier.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void simplify_whenNoStopCondition_throwsIllegalArgumentException(final MeshSimplifierMethod method) {
        final var simplifier = MeshSimplifier.create(method);
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);

        assertThrows(IllegalArgumentException.class, () -> simplifier.simplify(mesh));
        assertFalse(simplifier.isLocked());
    }

    /**
     * Vertices used by a triangle must have finite coordinates, but unused ones are ignored.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void simplify_whenUsedVertexIsNotFinite_throwsIllegalArgumentException(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = createWithRatio(method);
        final var indices = new int[]{0, 1, 2};

        for (final var value : new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            final var used = new TriangleMesh3D(new double[]{0, 0, 0, 1, value, 0, 0, 1, 0}, indices);
            assertThrows(IllegalArgumentException.class, () -> simplifier.simplify(used));
            assertFalse(simplifier.isLocked());

            final var unused = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, value, 0, 0}, indices);
            assertDoesNotThrow(() -> simplifier.simplify(unused));
        }
    }

    /**
     * A non-manifold edge does not make the simplification fail.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void simplify_whenThreeTrianglesShareAnEdge_doesNotThrow(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = createWithRatio(method);
        final var mesh = new TriangleMesh3D(MeshTestData.sharedEdgeCoordinates(), MeshTestData.sharedEdgeIndices());

        assertDoesNotThrow(() -> simplifier.simplify(mesh));
    }

    /**
     * Two runs with the same mesh and configuration give the same result.
     *
     * @param method method of the simplifier.
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void simplify_whenRunTwice_returnsEqualArrays(final MeshSimplifierMethod method)
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = createWithRatio(method);
        final var mesh = MeshTestData.unitSquareGridWithAttributes(GRID_SIZE, GRID_SIZE);

        final var first = simplifier.simplify(mesh);
        final var second = simplifier.simplify(mesh);

        assertEqualArrays(first.mesh(), second.mesh());
        assertEquals(first.maximumDistance(), second.maximumDistance());
        assertEquals(first.meanDistance(), second.meanDistance());
    }

    /**
     * The input mesh is not modified.
     *
     * @param method method of the simplifier.
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void simplify_whenCalled_leavesInputUnchanged(final MeshSimplifierMethod method)
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = createWithRatio(method);
        final var mesh = MeshTestData.unitSquareGridWithAttributes(GRID_SIZE, GRID_SIZE);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() < mesh.getNumberOfTriangles());
        assertEqualArrays(MeshTestData.unitSquareGridWithAttributes(GRID_SIZE, GRID_SIZE), mesh);
    }

    /**
     * The listener is told about the start and end of the run, and receives progress values which never decrease and
     * end at 1.0.
     *
     * @param method method of the simplifier.
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void simplify_whenListener_reportsIncreasingProgress(final MeshSimplifierMethod method)
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = createWithRatio(method);
        simplifier.setProgressDelta(0.0f);
        final var events = new ArrayList<String>();
        final var values = new ArrayList<Float>();
        simplifier.setListener(new MeshSimplifierListener() {
            @Override
            public void onSimplifyStart(final MeshSimplifier source) {
                events.add("start");
            }

            @Override
            public void onSimplifyEnd(final MeshSimplifier source) {
                events.add("end");
            }

            @Override
            public void onSimplifyProgressChange(final MeshSimplifier source, final float progress) {
                values.add(progress);
            }
        });

        simplifier.simplify(MeshTestData.icosphere(SPHERE_LEVEL));

        assertEquals("start,end", String.join(",", events));
        assertTrue(values.size() > 1);
        var previous = 0.0f;
        for (final var value : values) {
            assertTrue(value >= previous && value <= 1.0f);
            previous = value;
        }
        assertEquals(1.0f, values.getLast());
    }

    /**
     * Cancelling from the listener ends the run, and the instance can be used again afterwards.
     *
     * @param method method of the simplifier.
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void simplify_whenCancelledFromListener_throwsMeshSimplifierCancelledException(final MeshSimplifierMethod method)
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = createWithRatio(method);
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);
        simplifier.setListener(progressListener(MeshSimplifier::cancel));

        assertThrows(MeshSimplifierCancelledException.class, () -> simplifier.simplify(mesh));
        assertFalse(simplifier.isLocked());

        simplifier.setListener(null);
        final var result = simplifier.simplify(mesh);
        assertTrue(result.triangles() < mesh.getNumberOfTriangles());
        assertFalse(simplifier.isLocked());
    }

    /**
     * Cancelling when nothing is running has no effect on the following run.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void cancel_whenNotRunning_hasNoEffect(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = createWithRatio(method);

        simplifier.cancel();

        assertDoesNotThrow(() -> simplifier.simplify(MeshTestData.icosphere(SPHERE_LEVEL)));
    }

    /**
     * Cancelling when the run has already ended has no effect.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void cancel_whenCalledFromOnSimplifyEnd_hasNoEffect(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = createWithRatio(method);
        final var ended = new ArrayList<MeshSimplifier>();
        simplifier.setListener(new MeshSimplifierListener() {
            @Override
            public void onSimplifyStart(final MeshSimplifier source) {
                // nothing to do
            }

            @Override
            public void onSimplifyEnd(final MeshSimplifier source) {
                ended.add(source);
                source.cancel();
            }

            @Override
            public void onSimplifyProgressChange(final MeshSimplifier source, final float progress) {
                // nothing to do
            }
        });

        assertDoesNotThrow(() -> simplifier.simplify(MeshTestData.icosphere(SPHERE_LEVEL)));
        assertEquals(1, ended.size());
    }

    /**
     * The instance is locked while running, and unlocked after succeeding.
     *
     * @param method method of the simplifier.
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void isLocked_whenRunSucceeds_returnsFalseAfterwards(final MeshSimplifierMethod method)
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = createWithRatio(method);
        final var locked = new ArrayList<Boolean>();
        simplifier.setListener(progressListener(source -> locked.add(source.isLocked())));

        simplifier.simplify(MeshTestData.icosphere(SPHERE_LEVEL));

        assertTrue(!locked.isEmpty() && locked.stream().allMatch(Boolean::booleanValue));
        assertFalse(simplifier.isLocked());
    }

    /**
     * The instance is unlocked when the listener throws an exception.
     *
     * @param method method of the simplifier.
     * @throws LockedException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void isLocked_whenListenerThrows_returnsFalseAfterwards(final MeshSimplifierMethod method)
            throws LockedException {
        final var simplifier = createWithRatio(method);
        simplifier.setListener(progressListener(source -> {
            throw new IllegalStateException();
        }));
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);

        assertThrows(IllegalStateException.class, () -> simplifier.simplify(mesh));
        assertFalse(simplifier.isLocked());
    }

    /**
     * No setting can be changed, nor another run started, while running.
     *
     * @param method method of the simplifier.
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @ParameterizedTest
    @EnumSource(MeshSimplifierMethod.class)
    void setters_whenRunning_throwLockedException(final MeshSimplifierMethod method)
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = createWithRatio(method);
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);
        final var calls = new ArrayList<MeshSimplifier>();
        final var listener = progressListener(source -> {
            assertThrows(LockedException.class, () -> source.setTargetTriangles(TARGET));
            assertThrows(LockedException.class, () -> source.setTargetRatio(1.0));
            assertThrows(LockedException.class, () -> source.setMaximumError(MAXIMUM_ERROR));
            assertThrows(LockedException.class, () -> source.setMaximumRelativeError(MAXIMUM_ERROR));
            assertThrows(LockedException.class, () -> source.setListener(null));
            assertThrows(LockedException.class, () -> source.setProgressDelta(PROGRESS_DELTA));
            assertThrows(LockedException.class, () -> source.simplify(mesh));
            calls.add(source);
        });
        simplifier.setListener(listener);

        simplifier.simplify(mesh);

        assertFalse(calls.isEmpty());
        assertNull(simplifier.getTargetTriangles());
        assertEquals(RATIO, simplifier.getTargetRatio());
        assertNull(simplifier.getMaximumError());
        assertNull(simplifier.getMaximumRelativeError());
        assertEquals(listener, simplifier.getListener());
        assertEquals(MeshSimplifier.DEFAULT_PROGRESS_DELTA, simplifier.getProgressDelta());
    }

    /**
     * Creates a simplifier with a target ratio.
     *
     * @param method method of the simplifier.
     * @return the simplifier.
     * @throws LockedException never.
     */
    private static MeshSimplifier createWithRatio(final MeshSimplifierMethod method) throws LockedException {
        final var simplifier = MeshSimplifier.create(method);
        simplifier.setTargetRatio(RATIO);
        return simplifier;
    }

    /**
     * Creates a listener which only reacts to progress changes.
     *
     * @param action action run with the simplifier on each progress change.
     * @return the listener.
     */
    private static MeshSimplifierListener progressListener(final Consumer<MeshSimplifier> action) {
        return new MeshSimplifierListener() {
            @Override
            public void onSimplifyStart(final MeshSimplifier source) {
                // nothing to do
            }

            @Override
            public void onSimplifyEnd(final MeshSimplifier source) {
                // nothing to do
            }

            @Override
            public void onSimplifyProgressChange(final MeshSimplifier source, final float progress) {
                action.accept(source);
            }
        };
    }

    /**
     * Asserts that two meshes have equal arrays.
     *
     * @param expected expected mesh.
     * @param actual   actual mesh.
     */
    private static void assertEqualArrays(final TriangleMesh3D expected, final TriangleMesh3D actual) {
        assertArrayEquals(expected.getCoordinates(), actual.getCoordinates());
        assertArrayEquals(expected.getIndices(), actual.getIndices());
        assertArrayEquals(expected.getNormals(), actual.getNormals());
        assertArrayEquals(expected.getColors(), actual.getColors());
        assertArrayEquals(expected.getTextureCoordinates(), actual.getTextureCoordinates());
        assertArrayEquals(expected.getTextureCoordinates2(), actual.getTextureCoordinates2());
    }
}
