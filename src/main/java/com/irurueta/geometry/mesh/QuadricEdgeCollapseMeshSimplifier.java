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

/**
 * Simplifies meshes by collapsing edges, ordered by the quadric error metric described by Garland and Heckbert in
 * "Surface Simplification Using Quadric Error Metrics".
 * <p>
 * Vertices of the input at the same position are a single vertex for the geometry. When their attributes differ, the
 * edges between them are seams, whose sides are collapsed together so that no crack appears. Boundary and seam edges
 * are preserved by penalty planes weighted by {@link #getBoundaryWeight()}, or their vertices can be locked. Vertices
 * of non-manifold parts never move. A collapse is rejected when it would change the topology, turn a triangle more
 * than {@link #getMaximumNormalDeviation()}, or move the surface farther than the maximum error from an original
 * vertex. When no edge can be collapsed, edges of flat areas are flipped so that collapsing can continue.
 * <p>
 * The maximum error is a distance, not a quadric cost: it is never exceeded by the distance from any original vertex
 * used by a triangle of non-zero area to the simplified surface, nor by the distance from any original boundary vertex
 * to the simplified boundary, so holes and open borders keep their shape. At least one stop condition must be set.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/mesh-simplification.html">
 * Mesh simplification</a>.
 */
public class QuadricEdgeCollapseMeshSimplifier extends MeshSimplifier {

    /**
     * By default boundary vertices are not locked.
     */
    public static final boolean DEFAULT_BOUNDARY_LOCKED = false;

    /**
     * Default weight of the penalty planes of boundary and seam edges.
     */
    public static final double DEFAULT_BOUNDARY_WEIGHT = 10.0;

    /**
     * By default seam vertices are not locked.
     */
    public static final boolean DEFAULT_SEAMS_LOCKED = false;

    /**
     * Default maximum angle, in radians, that the normal of a triangle can turn in a collapse (60 degrees).
     */
    public static final double DEFAULT_MAXIMUM_NORMAL_DEVIATION = Math.PI / 3.0;

    /**
     * Whether boundary vertices are locked.
     */
    private boolean boundaryLocked = DEFAULT_BOUNDARY_LOCKED;

    /**
     * Weight of the penalty planes of boundary and seam edges.
     */
    private double boundaryWeight = DEFAULT_BOUNDARY_WEIGHT;

    /**
     * Whether seam vertices are locked.
     */
    private boolean seamsLocked = DEFAULT_SEAMS_LOCKED;

    /**
     * Maximum angle, in radians, that the normal of a triangle can turn in a collapse.
     */
    private double maximumNormalDeviation = DEFAULT_MAXIMUM_NORMAL_DEVIATION;

    /**
     * Constructor.
     */
    public QuadricEdgeCollapseMeshSimplifier() {
        super();
    }

    /**
     * {@inheritDoc}
     */
    @Override
    public MeshSimplifierMethod getMethod() {
        return MeshSimplifierMethod.QUADRIC_EDGE_COLLAPSE;
    }

    /**
     * Indicates whether boundary vertices are locked, so that they never move nor disappear.
     *
     * @return {@code true} if boundary vertices are locked.
     */
    public boolean isBoundaryLocked() {
        return boundaryLocked;
    }

    /**
     * Sets whether boundary vertices are locked, so that they never move nor disappear.
     *
     * @param boundaryLocked {@code true} to lock boundary vertices.
     * @throws LockedException if this instance is running.
     */
    public void setBoundaryLocked(final boolean boundaryLocked) throws LockedException {
        checkNotRunning();
        this.boundaryLocked = boundaryLocked;
    }

    /**
     * Gets the weight of the planes that penalize moving boundary and seam edges.
     *
     * @return weight of the penalty planes.
     */
    public double getBoundaryWeight() {
        return boundaryWeight;
    }

    /**
     * Sets the weight of the planes that penalize moving boundary and seam edges.
     *
     * @param boundaryWeight weight of the penalty planes, zero to add no penalty.
     * @throws LockedException          if this instance is running.
     * @throws IllegalArgumentException if the value is negative, infinite or NaN.
     */
    public void setBoundaryWeight(final double boundaryWeight) throws LockedException {
        checkNotRunning();
        if (!(boundaryWeight >= 0.0 && boundaryWeight < Double.POSITIVE_INFINITY)) {
            throw new IllegalArgumentException("Boundary weight must be finite and not negative");
        }
        this.boundaryWeight = boundaryWeight;
    }

    /**
     * Indicates whether seam vertices are locked, so that they never move nor disappear.
     *
     * @return {@code true} if seam vertices are locked.
     */
    public boolean isSeamsLocked() {
        return seamsLocked;
    }

    /**
     * Sets whether seam vertices are locked, so that they never move nor disappear.
     *
     * @param seamsLocked {@code true} to lock seam vertices.
     * @throws LockedException if this instance is running.
     */
    public void setSeamsLocked(final boolean seamsLocked) throws LockedException {
        checkNotRunning();
        this.seamsLocked = seamsLocked;
    }

    /**
     * Gets the maximum angle that the normal of a triangle can turn in a collapse.
     *
     * @return maximum angle in radians.
     */
    public double getMaximumNormalDeviation() {
        return maximumNormalDeviation;
    }

    /**
     * Sets the maximum angle that the normal of a triangle can turn in a collapse.
     *
     * @param maximumNormalDeviation maximum angle in radians, between 0 and PI.
     * @throws LockedException          if this instance is running.
     * @throws IllegalArgumentException if the value is not between 0 and PI.
     */
    public void setMaximumNormalDeviation(final double maximumNormalDeviation) throws LockedException {
        checkNotRunning();
        if (!(maximumNormalDeviation >= 0.0 && maximumNormalDeviation <= Math.PI)) {
            throw new IllegalArgumentException("Maximum normal deviation must be between 0 and PI");
        }
        this.maximumNormalDeviation = maximumNormalDeviation;
    }

    /**
     * {@inheritDoc}
     */
    @Override
    protected MeshSimplificationResult doSimplify(final TriangleMesh3D mesh)
            throws MeshSimplifierCancelledException {
        final var collapseMesh = new CollapseMesh(mesh, boundaryLocked, seamsLocked);
        final var target = effectiveTargetTriangles(mesh);
        new EdgeCollapser(this, collapseMesh, target != null ? target : 0, effectiveMaximumError(mesh)).run();

        final var simplified = collapseMesh.toMesh();
        final var distances = new MeshSurfaceDistance(simplified.getCoordinates(), simplified.getIndices())
                .measure(surfacePoints(mesh));
        return new MeshSimplificationResult(simplified, mesh.getNumberOfVertices(), mesh.getNumberOfTriangles(),
                simplified.getNumberOfVertices(), simplified.getNumberOfTriangles(), distances.maximum(),
                distances.mean());
    }

    /**
     * Gets the coordinates of the vertices used by the triangles having a non-zero area, from which distances are
     * measured.
     *
     * @param mesh input mesh.
     * @return coordinates of those vertices.
     */
    private static double[] surfacePoints(final TriangleMesh3D mesh) {
        final var coordinates = mesh.getCoordinates();
        final var indices = mesh.getIndices();
        final var used = new boolean[mesh.getNumberOfVertices()];
        for (var t = 0; t < indices.length / 3; t++) {
            if (mesh.getTriangleArea(t) > 0.0) {
                used[indices[3 * t]] = true;
                used[indices[3 * t + 1]] = true;
                used[indices[3 * t + 2]] = true;
            }
        }

        final var result = new double[coordinates.length];
        var length = 0;
        for (var v = 0; v < used.length; v++) {
            if (used[v]) {
                System.arraycopy(coordinates, 3 * v, result, length, 3);
                length += 3;
            }
        }
        return Arrays.copyOf(result, length);
    }

    /**
     * Checks that no simplification is running.
     *
     * @throws LockedException if this instance is running.
     */
    private void checkNotRunning() throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
    }
}
