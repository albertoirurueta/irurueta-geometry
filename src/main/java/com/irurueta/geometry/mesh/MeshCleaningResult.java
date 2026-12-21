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
 * Result of a mesh cleaning operation.
 * <p>
 * Contains the new cleaned mesh together with counters describing what the operation did. The input mesh of the
 * operation is never modified.
 *
 * @param mesh             new cleaned mesh (the input mesh is never modified).
 * @param removedVertices  number of vertices removed (merged by weld, or unreferenced).
 * @param removedTriangles number of triangles removed.
 * @param changedTriangles number of triangles changed but kept (flipped by orientation, collapsed by weld).
 */
public record MeshCleaningResult(TriangleMesh3D mesh, int removedVertices, int removedTriangles,
                                 int changedTriangles) {

    /**
     * Validates the result components.
     *
     * @throws NullPointerException     if the mesh is null.
     * @throws IllegalArgumentException if any of the counters is negative.
     */
    public MeshCleaningResult {
        Objects.requireNonNull(mesh);
        if (removedVertices < 0 || removedTriangles < 0 || changedTriangles < 0) {
            throw new IllegalArgumentException("Counters must not be negative");
        }
    }
}
