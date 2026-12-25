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

/**
 * This package contains indexed triangle meshes.
 * <p>
 * {@link com.irurueta.geometry.mesh.TriangleMesh3D} stores a mesh in primitive arrays, so that vertices are shared
 * between triangles:
 * <ul>
 *     <li>{@code coordinates}: {@code x, y, z} of each vertex (three values per vertex).</li>
 *     <li>{@code indices}: three vertex indices per triangle, in winding order.</li>
 *     <li>Optional per-vertex attributes: normals (three values per vertex), colors (one to four components per
 *     vertex), up to two sets of texture coordinates (two values per vertex), and extra attributes (a fixed number of
 *     values per vertex).</li>
 *     <li>Optional triangle groups: one group number per triangle.</li>
 * </ul>
 * <p>
 * {@link com.irurueta.geometry.mesh.MeshCleaner} cleans meshes (weld vertices, remove degenerate, duplicated and
 * small components, orient consistently, remove unreferenced vertices) and returns a
 * {@link com.irurueta.geometry.mesh.MeshCleaningResult} with the new mesh and counters.
 * <p>
 * {@link com.irurueta.geometry.mesh.MeshSimplifier} is the base class of the algorithms reducing the number of
 * triangles of a mesh:
 * {@link com.irurueta.geometry.mesh.QuadricEdgeCollapseMeshSimplifier}, which collapses edges ordered by the quadric
 * error metric and is the default, and {@link com.irurueta.geometry.mesh.VertexClusteringMeshSimplifier}, which is
 * faster but has a lower quality. Instances are created with
 * {@link com.irurueta.geometry.mesh.MeshSimplifier#create(com.irurueta.geometry.mesh.MeshSimplifierMethod)}, choosing
 * a {@link com.irurueta.geometry.mesh.MeshSimplifierMethod}. A
 * {@link com.irurueta.geometry.mesh.MeshSimplifierListener} is notified of progress and can cancel a run, which then
 * ends with a {@link com.irurueta.geometry.mesh.MeshSimplifierCancelledException}. Simplifiers return a
 * {@link com.irurueta.geometry.mesh.MeshSimplificationResult} with the new mesh and the measured error.
 * <p>
 * See the documentation pages
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/meshes.html">Meshes</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/mesh-cleaning.html">Mesh
 * cleaning</a> and
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/mesh-simplification.html">Mesh
 * simplification</a>.
 */
package com.irurueta.geometry.mesh;
