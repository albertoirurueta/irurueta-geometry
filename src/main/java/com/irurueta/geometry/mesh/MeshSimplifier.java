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

import java.util.Arrays;
import java.util.Objects;

/**
 * Base class of mesh simplifiers, which create a mesh with fewer triangles approximating the shape of a
 * {@link TriangleMesh3D}. The input mesh is never modified.
 * <p>
 * How far a mesh is simplified is determined by the stop conditions: a target number of triangles, a target ratio of
 * the original number of triangles, a maximum error as an absolute distance, and a maximum error relative to the size
 * of the mesh. Each one is {@code null} when not set. When both a target number and a target ratio are set, the one
 * resulting in the larger number of triangles applies. When both maximum errors are set, the smaller distance
 * applies.
 * <p>
 * While {@link #simplify(TriangleMesh3D)} is running the instance is locked and its settings cannot be changed. A run
 * can be stopped by calling {@link #cancel()} from the listener.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/mesh-simplification.html">
 * Mesh simplification</a>.
 */
public abstract class MeshSimplifier {

    /**
     * Method used by {@link #create()}.
     */
    public static final MeshSimplifierMethod DEFAULT_METHOD = MeshSimplifierMethod.QUADRIC_EDGE_COLLAPSE;

    /**
     * Default minimum progress variation notified to the listener.
     */
    public static final float DEFAULT_PROGRESS_DELTA = 0.05f;

    /**
     * Progress value notified when a run succeeds.
     */
    private static final float COMPLETE_PROGRESS = 1.0f;

    /**
     * Target number of triangles, or {@code null} when not set.
     */
    private Integer targetTriangles;

    /**
     * Target ratio of the original number of triangles, or {@code null} when not set.
     */
    private Double targetRatio;

    /**
     * Maximum error as an absolute distance, or {@code null} when not set.
     */
    private Double maximumError;

    /**
     * Maximum error as a fraction of the bounding box diagonal, or {@code null} when not set.
     */
    private Double maximumRelativeError;

    /**
     * Listener of simplification events, or {@code null}.
     */
    private MeshSimplifierListener listener;

    /**
     * Minimum progress variation notified to the listener.
     */
    private float progressDelta = DEFAULT_PROGRESS_DELTA;

    /**
     * Indicates whether a simplification is running.
     */
    private boolean locked;

    /**
     * Indicates whether the running simplification has been asked to stop.
     */
    private boolean cancelled;

    /**
     * Last progress notified to the listener during the running simplification.
     */
    private float notifiedProgress;

    /**
     * Constructor.
     */
    protected MeshSimplifier() {
    }

    /**
     * Creates a simplifier using the default method.
     *
     * @return a new simplifier using {@link #DEFAULT_METHOD}.
     */
    public static MeshSimplifier create() {
        return create(DEFAULT_METHOD);
    }

    /**
     * Creates a simplifier using provided method.
     *
     * @param method method used to simplify meshes.
     * @return a new simplifier using provided method.
     * @throws NullPointerException if method is {@code null}.
     */
    public static MeshSimplifier create(final MeshSimplifierMethod method) {
        return switch (method) {
            case QUADRIC_EDGE_COLLAPSE -> new QuadricEdgeCollapseMeshSimplifier();
            case VERTEX_CLUSTERING -> new VertexClusteringMeshSimplifier();
        };
    }

    /**
     * Gets the method used to simplify meshes.
     *
     * @return method used to simplify meshes.
     */
    public abstract MeshSimplifierMethod getMethod();

    /**
     * Simplifies provided mesh according to the current settings.
     *
     * @param mesh mesh to be simplified. It is not modified.
     * @return the simplified mesh together with its counts and measured error.
     * @throws NullPointerException             if mesh is {@code null}.
     * @throws LockedException                  if this instance is already running.
     * @throws IllegalArgumentException         if the configuration is not valid, for instance, when no stop condition
     *                                          is set, or if any vertex used by a triangle has a coordinate which is
     *                                          infinite or NaN.
     * @throws MeshSimplifierCancelledException if the run is cancelled.
     */
    public final MeshSimplificationResult simplify(final TriangleMesh3D mesh)
            throws LockedException, MeshSimplifierCancelledException {
        Objects.requireNonNull(mesh);
        checkLocked();
        checkConfiguration();
        checkFinite(mesh);

        cancelled = false;
        notifiedProgress = 0.0f;
        locked = true;
        try {
            if (listener != null) {
                listener.onSimplifyStart(this);
            }
            checkCancelled();

            final var result = doSimplify(mesh);

            deliverProgress(COMPLETE_PROGRESS);
            checkCancelled();

            if (listener != null) {
                listener.onSimplifyEnd(this);
            }
            return result;
        } finally {
            locked = false;
        }
    }

    /**
     * Cancels the running simplification, which then ends with a {@link MeshSimplifierCancelledException}. It is meant
     * to be called from the listener, and has no effect when no simplification is running, nor from
     * {@link MeshSimplifierListener#onSimplifyEnd(MeshSimplifier)}, because the result is already complete then.
     */
    public void cancel() {
        if (locked) {
            cancelled = true;
        }
    }

    /**
     * Indicates whether a simplification is running.
     *
     * @return {@code true} if a simplification is running, {@code false} otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Gets the target number of triangles.
     *
     * @return target number of triangles, or {@code null} when not set.
     */
    public Integer getTargetTriangles() {
        return targetTriangles;
    }

    /**
     * Sets the target number of triangles. A target below what the topology of a mesh allows results in the smallest
     * valid mesh.
     *
     * @param targetTriangles target number of triangles, or {@code null} to unset it.
     * @throws LockedException          if this instance is running.
     * @throws IllegalArgumentException if the value is negative.
     */
    public void setTargetTriangles(final Integer targetTriangles) throws LockedException {
        checkLocked();
        if (targetTriangles != null && targetTriangles < 0) {
            throw new IllegalArgumentException("Target number of triangles must not be negative");
        }
        this.targetTriangles = targetTriangles;
    }

    /**
     * Gets the target ratio of the original number of triangles.
     *
     * @return target ratio, or {@code null} when not set.
     */
    public Double getTargetRatio() {
        return targetRatio;
    }

    /**
     * Sets the target ratio of the original number of triangles. The target number of triangles is the ratio times the
     * number of triangles of the mesh, rounded down.
     *
     * @param targetRatio target ratio between 0 and 1, or {@code null} to unset it.
     * @throws LockedException          if this instance is running.
     * @throws IllegalArgumentException if the value is not between 0 and 1.
     */
    public void setTargetRatio(final Double targetRatio) throws LockedException {
        checkLocked();
        if (targetRatio != null && !(targetRatio >= 0.0 && targetRatio <= 1.0)) {
            throw new IllegalArgumentException("Target ratio must be between 0 and 1");
        }
        this.targetRatio = targetRatio;
    }

    /**
     * Gets the maximum error as an absolute distance.
     *
     * @return maximum error, or {@code null} when not set.
     */
    public Double getMaximumError() {
        return maximumError;
    }

    /**
     * Sets the maximum error as an absolute distance between the original vertices and the simplified surface.
     *
     * @param maximumError maximum error, or {@code null} to unset it.
     * @throws LockedException          if this instance is running.
     * @throws IllegalArgumentException if the value is negative or NaN.
     */
    public void setMaximumError(final Double maximumError) throws LockedException {
        checkLocked();
        if (maximumError != null && (maximumError < 0.0 || maximumError.isNaN())) {
            throw new IllegalArgumentException("Maximum error must not be negative or NaN");
        }
        this.maximumError = maximumError;
    }

    /**
     * Gets the maximum error as a fraction of the bounding box diagonal.
     *
     * @return maximum relative error, or {@code null} when not set.
     */
    public Double getMaximumRelativeError() {
        return maximumRelativeError;
    }

    /**
     * Sets the maximum error as a fraction of the diagonal of the bounding box of the vertices used by the triangles of
     * the mesh.
     *
     * @param maximumRelativeError maximum relative error, or {@code null} to unset it.
     * @throws LockedException          if this instance is running.
     * @throws IllegalArgumentException if the value is negative or NaN.
     */
    public void setMaximumRelativeError(final Double maximumRelativeError) throws LockedException {
        checkLocked();
        if (maximumRelativeError != null && (maximumRelativeError < 0.0 || maximumRelativeError.isNaN())) {
            throw new IllegalArgumentException("Maximum relative error must not be negative or NaN");
        }
        this.maximumRelativeError = maximumRelativeError;
    }

    /**
     * Gets the listener of simplification events.
     *
     * @return listener, or {@code null} when not set.
     */
    public MeshSimplifierListener getListener() {
        return listener;
    }

    /**
     * Sets the listener of simplification events.
     *
     * @param listener listener, or {@code null} to remove it.
     * @throws LockedException if this instance is running.
     */
    public void setListener(final MeshSimplifierListener listener) throws LockedException {
        checkLocked();
        this.listener = listener;
    }

    /**
     * Gets the minimum progress variation notified to the listener.
     *
     * @return progress delta between 0 and 1.
     */
    public float getProgressDelta() {
        return progressDelta;
    }

    /**
     * Sets the minimum progress variation notified to the listener. The final progress of 1.0 is notified regardless of
     * this value.
     *
     * @param progressDelta progress delta between 0 and 1.
     * @throws LockedException          if this instance is running.
     * @throws IllegalArgumentException if the value is not between 0 and 1.
     */
    public void setProgressDelta(final float progressDelta) throws LockedException {
        checkLocked();
        if (!(progressDelta >= 0.0f && progressDelta <= 1.0f)) {
            throw new IllegalArgumentException("Progress delta must be between 0 and 1");
        }
        this.progressDelta = progressDelta;
    }

    /**
     * Checks that the current settings allow running a simplification. By default, at least one stop condition must be
     * set. Implementations overriding this method must throw {@link IllegalArgumentException} for any invalid
     * configuration.
     *
     * @throws IllegalArgumentException if the configuration is not valid.
     */
    protected void checkConfiguration() {
        if (!isStopConditionSet()) {
            throw new IllegalArgumentException("At least one stop condition must be set");
        }
    }

    /**
     * Simplifies provided mesh. It is called by {@link #simplify(TriangleMesh3D)} once the configuration has been
     * checked and this instance has been locked. Implementations must not modify the mesh, and should call
     * {@link #notifyProgress(double)} regularly so that the run can be cancelled.
     *
     * @param mesh mesh to be simplified.
     * @return result of the simplification.
     * @throws MeshSimplifierCancelledException if the run is cancelled.
     */
    protected abstract MeshSimplificationResult doSimplify(TriangleMesh3D mesh)
            throws MeshSimplifierCancelledException;

    /**
     * Notifies the progress of the running simplification and stops it if it has been cancelled.
     * <p>
     * The listener is only called when progress has increased by at least the progress delta since the last
     * notification. The value 1.0 is never notified by this method, because
     * {@link #simplify(TriangleMesh3D)} notifies it exactly once when the run succeeds.
     *
     * @param progress progress between 0 and 1.
     * @throws MeshSimplifierCancelledException if the run has been cancelled.
     */
    protected final void notifyProgress(final double progress) throws MeshSimplifierCancelledException {
        final var value = (float) progress;
        if (value < COMPLETE_PROGRESS && value > notifiedProgress && value - notifiedProgress >= progressDelta) {
            deliverProgress(value);
        }
        checkCancelled();
    }

    /**
     * Indicates whether any stop condition is set.
     *
     * @return {@code true} if a target number, target ratio, maximum error or maximum relative error is set.
     */
    protected final boolean isStopConditionSet() {
        return targetTriangles != null || targetRatio != null || maximumError != null || maximumRelativeError != null;
    }

    /**
     * Computes the target number of triangles for provided mesh, combining the target number and the target ratio.
     *
     * @param mesh mesh to be simplified.
     * @return the larger of the target number and the number given by the target ratio, or {@code null} when neither
     * of them is set.
     */
    protected final Integer effectiveTargetTriangles(final TriangleMesh3D mesh) {
        if (targetRatio == null) {
            return targetTriangles;
        }

        final var fromRatio = (int) Math.floor(targetRatio * mesh.getNumberOfTriangles());
        return targetTriangles == null ? fromRatio : Math.max(targetTriangles, fromRatio);
    }

    /**
     * Computes the maximum error for provided mesh as an absolute distance, combining the absolute and relative maximum
     * errors.
     *
     * @param mesh mesh to be simplified.
     * @return the smaller of the absolute maximum error and the distance given by the relative one, or {@code null}
     * when neither of them is set.
     */
    protected final Double effectiveMaximumError(final TriangleMesh3D mesh) {
        if (maximumRelativeError == null) {
            return maximumError;
        }

        final var diagonal = usedDiagonal(mesh);
        // a zero diagonal is handled apart because it would give NaN with an infinite relative error
        final var fromRelative = diagonal > 0.0 ? maximumRelativeError * diagonal : 0.0;
        return maximumError == null ? fromRelative : Math.min(maximumError, fromRelative);
    }

    /**
     * Checks that no simplification is running.
     *
     * @throws LockedException if this instance is running.
     */
    private void checkLocked() throws LockedException {
        if (locked) {
            throw new LockedException();
        }
    }

    /**
     * Stops the running simplification if it has been cancelled.
     *
     * @throws MeshSimplifierCancelledException if the run has been cancelled.
     */
    private void checkCancelled() throws MeshSimplifierCancelledException {
        if (cancelled) {
            throw new MeshSimplifierCancelledException();
        }
    }

    /**
     * Passes progress to the listener, if any, and remembers it.
     *
     * @param progress progress between 0 and 1.
     */
    private void deliverProgress(final float progress) {
        notifiedProgress = progress;
        if (listener != null) {
            listener.onSimplifyProgressChange(this, progress);
        }
    }

    /**
     * Checks that the vertices used by the triangles of a mesh have finite coordinates.
     *
     * @param mesh a mesh.
     * @throws IllegalArgumentException if any coordinate is infinite or NaN.
     */
    private static void checkFinite(final TriangleMesh3D mesh) {
        final var coordinates = mesh.getCoordinates();
        for (final var index : mesh.getIndices()) {
            final var offset = index * TriangleMesh3D.COORDINATES_PER_VERTEX;
            for (var i = 0; i < TriangleMesh3D.COORDINATES_PER_VERTEX; i++) {
                if (!Double.isFinite(coordinates[offset + i])) {
                    throw new IllegalArgumentException("Coordinates of used vertices must be finite");
                }
            }
        }
    }

    /**
     * Computes the diagonal of the bounding box of the vertices used by the triangles of a mesh. Unused vertices are
     * ignored because they are not part of the surface.
     *
     * @param mesh a mesh.
     * @return length of the diagonal, or 0 when the mesh has no triangles.
     */
    private static double usedDiagonal(final TriangleMesh3D mesh) {
        final var indices = mesh.getIndices();
        if (indices.length == 0) {
            return 0.0;
        }

        final var coordinates = mesh.getCoordinates();
        final var min = new double[TriangleMesh3D.COORDINATES_PER_VERTEX];
        final var max = new double[TriangleMesh3D.COORDINATES_PER_VERTEX];
        Arrays.fill(min, Double.POSITIVE_INFINITY);
        Arrays.fill(max, Double.NEGATIVE_INFINITY);
        for (final var index : indices) {
            final var offset = index * TriangleMesh3D.COORDINATES_PER_VERTEX;
            for (var i = 0; i < TriangleMesh3D.COORDINATES_PER_VERTEX; i++) {
                min[i] = Math.min(min[i], coordinates[offset + i]);
                max[i] = Math.max(max[i], coordinates[offset + i]);
            }
        }

        var diagonal = 0.0;
        for (var i = 0; i < TriangleMesh3D.COORDINATES_PER_VERTEX; i++) {
            diagonal = Math.hypot(diagonal, max[i] - min[i]);
        }
        return diagonal;
    }
}
