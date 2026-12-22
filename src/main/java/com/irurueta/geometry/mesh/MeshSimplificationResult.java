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

import java.util.Objects;

/**
 * Result of a mesh simplification.
 * <p>
 * Contains the new simplified mesh together with the size of the input and output meshes and the measured error. The
 * input mesh of the operation is never modified.
 * <p>
 * Distances are measured from each original vertex used by a non-degenerate triangle to the closest point of the
 * simplified surface.
 *
 * @param mesh              new simplified mesh.
 * @param originalVertices  number of vertices of the input mesh.
 * @param originalTriangles number of triangles of the input mesh.
 * @param vertices          number of vertices of the simplified mesh.
 * @param triangles         number of triangles of the simplified mesh.
 * @param maximumDistance   maximum distance from the original vertices to the simplified surface.
 * @param meanDistance      mean distance from the original vertices to the simplified surface.
 */
public record MeshSimplificationResult(TriangleMesh3D mesh, int originalVertices, int originalTriangles,
                                       int vertices, int triangles, double maximumDistance, double meanDistance) {

    /**
     * Validates the result components.
     *
     * @throws NullPointerException     if the mesh is null.
     * @throws IllegalArgumentException if any of the counts is negative, or any of the distances is negative or NaN.
     */
    public MeshSimplificationResult {
        Objects.requireNonNull(mesh);
        if (originalVertices < 0 || originalTriangles < 0 || vertices < 0 || triangles < 0) {
            throw new IllegalArgumentException("Counts must not be negative");
        }
        if (Double.isNaN(maximumDistance) || Double.isNaN(meanDistance) || maximumDistance < 0.0
                || meanDistance < 0.0) {
            throw new IllegalArgumentException("Distances must not be negative or NaN");
        }
    }
}
