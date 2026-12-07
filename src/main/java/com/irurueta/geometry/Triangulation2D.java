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
package com.irurueta.geometry;

import java.util.List;

/**
 * Repaired 2D Delaunay triangulation, expressed in indices of the original points.
 *
 * @param triangles       counter-clockwise triangles, each one containing three indices of original points.
 * @param uniqueToOriginal index of the first occurrence in the original list of each distinct point. Duplicated
 *                        points are merged, so any duplicate maps to its first occurrence.
 */
record Triangulation2D(List<int[]> triangles, List<Integer> uniqueToOriginal) {

    /**
     * Constructor. Lists are defensively copied (triangle arrays are shared).
     *
     * @param triangles       counter-clockwise triangles in original point indices.
     * @param uniqueToOriginal first occurrence index of each distinct point.
     */
    Triangulation2D {
        triangles = List.copyOf(triangles);
        uniqueToOriginal = List.copyOf(uniqueToOriginal);
    }
}
