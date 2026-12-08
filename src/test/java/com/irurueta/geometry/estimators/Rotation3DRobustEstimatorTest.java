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

import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests the common settings of {@link Rotation3DRobustEstimator} using a minimal concrete subclass.
 */
class Rotation3DRobustEstimatorTest {

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(0.05f, Rotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.0f, Rotation3DRobustEstimator.MIN_PROGRESS_DELTA, 0.0f);
        assertEquals(1.0f, Rotation3DRobustEstimator.MAX_PROGRESS_DELTA, 0.0f);
        assertEquals(0.99, Rotation3DRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(5000, Rotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(0.0, Rotation3DRobustEstimator.MIN_CONFIDENCE, 0.0);
        assertEquals(1.0, Rotation3DRobustEstimator.MAX_CONFIDENCE, 0.0);
        assertEquals(1, Rotation3DRobustEstimator.MIN_ITERATIONS);
        assertTrue(Rotation3DRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(Rotation3DRobustEstimator.DEFAULT_KEEP_COVARIANCE);
    }

    @Test
    void constructor_whenNoListener_setsDefaults() {
        final var estimator = new TestEstimator();

        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Rotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertEquals(Rotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Rotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
    }

    @Test
    void constructor_whenListener_setsListenerAndDefaults() {
        final var listener = new TestListener();
        final var estimator = new TestEstimator(listener);

        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(Rotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertEquals(Rotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(Rotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
    }

    @Test
    void setListener_whenNotLocked_setsListener() throws LockedException {
        final var estimator = new TestEstimator();
        final var listener = new TestListener();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    @Test
    void setListener_whenLocked_throwsLockedException() {
        final var estimator = new TestEstimator();
        estimator.setLockedForTest(true);

        assertThrows(LockedException.class, () -> estimator.setListener(new TestListener()));
        assertNull(estimator.getListener());
    }

    @Test
    void setProgressDelta_whenValid_setsValue() throws LockedException {
        final var estimator = new TestEstimator();

        estimator.setProgressDelta(0.5f);
        assertEquals(0.5f, estimator.getProgressDelta(), 0.0f);

        estimator.setProgressDelta(Rotation3DRobustEstimator.MIN_PROGRESS_DELTA);
        assertEquals(Rotation3DRobustEstimator.MIN_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);

        estimator.setProgressDelta(Rotation3DRobustEstimator.MAX_PROGRESS_DELTA);
        assertEquals(Rotation3DRobustEstimator.MAX_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
    }

    @Test
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new TestEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-0.1f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(1.1f));
        assertEquals(Rotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
    }

    @Test
    void setProgressDelta_whenLocked_throwsLockedException() {
        final var estimator = new TestEstimator();
        estimator.setLockedForTest(true);

        assertThrows(LockedException.class, () -> estimator.setProgressDelta(0.5f));
    }

    @Test
    void setConfidence_whenValid_setsValue() throws LockedException {
        final var estimator = new TestEstimator();

        estimator.setConfidence(0.5);
        assertEquals(0.5, estimator.getConfidence(), 0.0);

        estimator.setConfidence(Rotation3DRobustEstimator.MIN_CONFIDENCE);
        assertEquals(Rotation3DRobustEstimator.MIN_CONFIDENCE, estimator.getConfidence(), 0.0);

        estimator.setConfidence(Rotation3DRobustEstimator.MAX_CONFIDENCE);
        assertEquals(Rotation3DRobustEstimator.MAX_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    @Test
    void setConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new TestEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-0.1));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(1.1));
        assertEquals(Rotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    @Test
    void setConfidence_whenLocked_throwsLockedException() {
        final var estimator = new TestEstimator();
        estimator.setLockedForTest(true);

        assertThrows(LockedException.class, () -> estimator.setConfidence(0.5));
    }

    @Test
    void setMaxIterations_whenValid_setsValue() throws LockedException {
        final var estimator = new TestEstimator();

        estimator.setMaxIterations(10);
        assertEquals(10, estimator.getMaxIterations());

        estimator.setMaxIterations(Rotation3DRobustEstimator.MIN_ITERATIONS);
        assertEquals(Rotation3DRobustEstimator.MIN_ITERATIONS, estimator.getMaxIterations());
    }

    @Test
    void setMaxIterations_whenLessThanMinimum_throwsIllegalArgumentException() {
        final var estimator = new TestEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
        assertEquals(Rotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    @Test
    void setMaxIterations_whenLocked_throwsLockedException() {
        final var estimator = new TestEstimator();
        estimator.setLockedForTest(true);

        assertThrows(LockedException.class, () -> estimator.setMaxIterations(10));
    }

    @Test
    void setResultRefined_whenNotLocked_setsValue() throws LockedException {
        final var estimator = new TestEstimator();

        estimator.setResultRefined(false);
        assertFalse(estimator.isResultRefined());

        estimator.setResultRefined(true);
        assertTrue(estimator.isResultRefined());
    }

    @Test
    void setResultRefined_whenLocked_throwsLockedException() {
        final var estimator = new TestEstimator();
        estimator.setLockedForTest(true);

        assertThrows(LockedException.class, () -> estimator.setResultRefined(false));
        assertTrue(estimator.isResultRefined());
    }

    @Test
    void setCovarianceKept_whenNotLocked_setsValue() throws LockedException {
        final var estimator = new TestEstimator();

        estimator.setCovarianceKept(true);
        assertTrue(estimator.isCovarianceKept());

        estimator.setCovarianceKept(false);
        assertFalse(estimator.isCovarianceKept());
    }

    @Test
    void setCovarianceKept_whenLocked_throwsLockedException() {
        final var estimator = new TestEstimator();
        estimator.setLockedForTest(true);

        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertFalse(estimator.isCovarianceKept());
    }

    @Test
    void estimateAndGetMethod_whenImplemented_returnsSubclassValues() throws Exception {
        final var estimator = new TestEstimator();

        assertNotNull(estimator.estimate());
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
        assertEquals(1.0, estimator.getRefinementStandardDeviation(), 0.0);
    }

    /**
     * Minimal concrete subclass exposing the protected state of the abstract estimator.
     */
    private static class TestEstimator extends Rotation3DRobustEstimator {

        /**
         * Constructor.
         */
        TestEstimator() {
            super();
        }

        /**
         * Constructor.
         *
         * @param listener listener to be notified of events.
         */
        TestEstimator(final Rotation3DRobustEstimatorListener listener) {
            super(listener);
        }

        /**
         * Sets the locked flag.
         *
         * @param locked value to be set.
         */
        public void setLockedForTest(final boolean locked) {
            this.locked = locked;
        }

        @Override
        public Rotation3D estimate() {
            return new MatrixRotation3D();
        }

        @Override
        public RobustEstimatorMethod getMethod() {
            return RobustEstimatorMethod.RANSAC;
        }

        @Override
        protected double getRefinementStandardDeviation() {
            return 1.0;
        }
    }

    /**
     * Minimal listener ignoring all events.
     */
    private static class TestListener implements Rotation3DRobustEstimatorListener {

        @Override
        public void onEstimateStart(final Rotation3DRobustEstimator estimator) {
            // no action needed
        }

        @Override
        public void onEstimateEnd(final Rotation3DRobustEstimator estimator) {
            // no action needed
        }

        @Override
        public void onEstimateNextIteration(final Rotation3DRobustEstimator estimator, final int iteration) {
            // no action needed
        }

        @Override
        public void onEstimateProgressChange(final Rotation3DRobustEstimator estimator, final float progress) {
            // no action needed
        }
    }
}
