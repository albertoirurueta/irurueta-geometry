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

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.KDTree3D;
import com.irurueta.geometry.Point3D;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;

/**
 * Utility class to clean {@link TriangleMesh3D} meshes, such as those coming from 3D reconstructions, surface
 * triangulators or file loaders.
 * <p>
 * Available operations:
 * <ul>
 *     <li>{@link #weld(TriangleMesh3D, double)}: merges vertices that are closer than a tolerance.</li>
 *     <li>{@link #removeDegenerateTriangles(TriangleMesh3D)}: removes triangles that repeat a vertex or have
 *     (almost) zero area.</li>
 *     <li>{@link #removeDuplicatedTriangles(TriangleMesh3D)}: removes triangles using the same three
 *     vertices.</li>
 *     <li>{@link #removeSmallComponents(TriangleMesh3D, int)}: removes small floating fragments.</li>
 *     <li>{@link #orientConsistently(TriangleMesh3D)}: makes the winding of triangles consistent.</li>
 *     <li>{@link #removeUnreferencedVertices(TriangleMesh3D)}: removes vertices not used by any triangle.</li>
 * </ul>
 * Every operation returns a new mesh together with counters in a {@link MeshCleaningResult}, and never modifies
 * its input. Attributes of the mesh (normals, colors, texture coordinates and extra attributes) and triangle groups
 * are kept when present. Operations that remove triangles never remove vertices; call
 * {@link #removeUnreferencedVertices(TriangleMesh3D)} at the end to drop the vertices that are no longer used.
 * <p>
 * Welding does not compare extra attributes nor triangle groups (as it does not compare normals nor colors), so a
 * welded vertex can be used by triangles of several groups and has the attributes of the first vertex. When removing
 * duplicated triangles, the group of the first triangle is the one that is kept.
 * <p>
 * Recommended order: weld, remove degenerate triangles, remove duplicated triangles, remove small components,
 * orient consistently and, finally, remove unreferenced vertices.
 * <p>
 * This class is stateless. Meshes are not thread-safe, so the same mesh must not be used concurrently.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/mesh-cleaning.html">Mesh
 * cleaning</a>.
 */
public final class MeshCleaner {

    /**
     * Default tolerance used to compare texture coordinates when welding vertices.
     */
    public static final double DEFAULT_TEXTURE_TOLERANCE = 1e-6;

    /**
     * Initial number of neighbours requested to the k-d tree.
     */
    private static final int INITIAL_NEIGHBORS = 16;

    /**
     * Constructor. Not meant to be instantiated.
     */
    private MeshCleaner() {
    }

    /**
     * Merges vertices closer than a tolerance, comparing texture coordinates with
     * {@link #DEFAULT_TEXTURE_TOLERANCE}, so vertices of different texture seams are not merged.
     *
     * @param mesh      mesh to be cleaned. It is not modified.
     * @param tolerance maximum Euclidean distance between merged vertices. Zero merges only equal vertices.
     * @return result with the welded mesh. Removed vertices is the number of merged vertices, and changed triangles
     * the number of triangles that collapsed (repeat a vertex) because of the weld. No triangle is removed.
     * @throws NullPointerException     if mesh is {@code null}.
     * @throws IllegalArgumentException if tolerance is negative or NaN.
     * @see #weld(TriangleMesh3D, double, double, boolean)
     */
    public static MeshCleaningResult weld(final TriangleMesh3D mesh, final double tolerance) {
        return weld(mesh, tolerance, DEFAULT_TEXTURE_TOLERANCE, false);
    }

    /**
     * Merges vertices closer than a tolerance.
     * <p>
     * The merge is greedy: vertices are visited in index order, and each vertex that has not been merged yet takes
     * every later vertex within the tolerance that has compatible texture coordinates. The kept vertex is the first
     * one, with all its attributes (nothing is averaged), and the relative order of vertices is kept.
     * Normals, colors, extra attributes and triangle groups are not compared.
     *
     * @param mesh                    mesh to be cleaned. It is not modified.
     * @param tolerance               maximum Euclidean distance between merged vertices. Zero merges only equal
     *                                vertices.
     * @param textureTolerance        maximum difference of each texture coordinate component for vertices to be
     *                                merged.
     * @param mergeAcrossTextureSeams if {@code true} texture coordinates are ignored.
     * @return result with the welded mesh. Removed vertices is the number of merged vertices, and changed triangles
     * the number of triangles that collapsed (repeat a vertex) because of the weld. No triangle is removed.
     * @throws NullPointerException     if mesh is {@code null}.
     * @throws IllegalArgumentException if any tolerance is negative or NaN.
     */
    public static MeshCleaningResult weld(final TriangleMesh3D mesh, final double tolerance,
                                          final double textureTolerance, final boolean mergeAcrossTextureSeams) {
        Objects.requireNonNull(mesh);
        checkNonNegative(tolerance, "tolerance");
        checkNonNegative(textureTolerance, "textureTolerance");

        final var numVertices = mesh.getNumberOfVertices();
        if (numVertices == 0) {
            return new MeshCleaningResult(mesh.copy(), 0, 0, 0);
        }

        final var coordinates = mesh.getCoordinates();
        final var tex1 = mergeAcrossTextureSeams ? null : mesh.getTextureCoordinates();
        final var tex2 = mergeAcrossTextureSeams ? null : mesh.getTextureCoordinates2();

        final var map = new int[numVertices];
        Arrays.fill(map, -1);
        final var heads = new ArrayList<Integer>();
        if (numVertices < 3) {
            for (var i = 0; i < numVertices; i++) {
                if (map[i] >= 0) {
                    continue;
                }
                map[i] = heads.size();
                for (var j = i + 1; j < numVertices; j++) {
                    if (map[j] < 0 && distance(coordinates, i, j) <= tolerance
                            && texturesCompatible(tex1, tex2, i, j, textureTolerance)) {
                        map[j] = heads.size();
                    }
                }
                heads.add(i);
            }
        } else if (tolerance == 0.0) {
            weldExact(coordinates, tex1, tex2, textureTolerance, map, heads);
        } else {
            weldWithTolerance(coordinates, tolerance, tex1, tex2, textureTolerance, map, heads);
        }

        final var indices = mesh.getIndices();
        var changed = 0;
        for (var t = 0; t < indices.length; t += TriangleMesh3D.VERTICES_PER_TRIANGLE) {
            final var a = indices[t];
            final var b = indices[t + 1];
            final var c = indices[t + 2];
            if (!repeats(a, b, c) && repeats(map[a], map[b], map[c])) {
                changed++;
            }
        }
        final var result = compactVertices(mesh, map, heads.size());
        return new MeshCleaningResult(result, numVertices - heads.size(), 0, changed);
    }

    /**
     * Removes degenerate triangles, that is, triangles that repeat a vertex index or have zero area (collinear
     * vertices). Vertices are not removed.
     *
     * @param mesh mesh to be cleaned. It is not modified.
     * @return result with the cleaned mesh and the number of removed triangles.
     * @throws NullPointerException if mesh is {@code null}.
     */
    public static MeshCleaningResult removeDegenerateTriangles(final TriangleMesh3D mesh) {
        return removeDegenerateTriangles(mesh, 0.0);
    }

    /**
     * Removes degenerate triangles, that is, triangles that repeat a vertex index or have an area lower than or
     * equal to a threshold. Vertices are not removed.
     *
     * @param mesh          mesh to be cleaned. It is not modified.
     * @param areaThreshold triangles with an area lower than or equal to this value are removed.
     * @return result with the cleaned mesh and the number of removed triangles.
     * @throws NullPointerException     if mesh is {@code null}.
     * @throws IllegalArgumentException if the threshold is negative or NaN.
     */
    public static MeshCleaningResult removeDegenerateTriangles(final TriangleMesh3D mesh,
                                                               final double areaThreshold) {
        Objects.requireNonNull(mesh);
        checkNonNegative(areaThreshold, "areaThreshold");
        final var indices = mesh.getIndices();
        final var numTriangles = mesh.getNumberOfTriangles();
        final var keep = new boolean[numTriangles];
        for (var t = 0; t < numTriangles; t++) {
            final var offset = t * TriangleMesh3D.VERTICES_PER_TRIANGLE;
            keep[t] = !repeats(indices[offset], indices[offset + 1], indices[offset + 2])
                    && mesh.getTriangleArea(t) > areaThreshold;
        }
        return keepTriangles(mesh, keep);
    }

    /**
     * Removes duplicated triangles, that is, triangles using the same three vertex indices in any order (so a
     * triangle and its flipped copy are duplicates). The first occurrence is kept. Vertices are not removed.
     *
     * @param mesh mesh to be cleaned. It is not modified.
     * @return result with the cleaned mesh and the number of removed triangles.
     * @throws NullPointerException if mesh is {@code null}.
     */
    public static MeshCleaningResult removeDuplicatedTriangles(final TriangleMesh3D mesh) {
        Objects.requireNonNull(mesh);
        final var indices = mesh.getIndices();
        final var numTriangles = mesh.getNumberOfTriangles();
        final var keep = new boolean[numTriangles];
        final var seen = new HashSet<TriangleKey>();
        final var sorted = new int[TriangleMesh3D.VERTICES_PER_TRIANGLE];
        for (var t = 0; t < numTriangles; t++) {
            System.arraycopy(indices, t * TriangleMesh3D.VERTICES_PER_TRIANGLE, sorted, 0, sorted.length);
            Arrays.sort(sorted);
            keep[t] = seen.add(new TriangleKey(sorted[0], sorted[1], sorted[2]));
        }
        return keepTriangles(mesh, keep);
    }

    /**
     * Removes vertices that are not used by any triangle, keeping the attributes of the remaining vertices
     * aligned and the relative order of vertices.
     *
     * @param mesh mesh to be cleaned. It is not modified.
     * @return result with the cleaned mesh and the number of removed vertices.
     * @throws NullPointerException if mesh is {@code null}.
     */
    public static MeshCleaningResult removeUnreferencedVertices(final TriangleMesh3D mesh) {
        Objects.requireNonNull(mesh);
        final var numVertices = mesh.getNumberOfVertices();
        final var used = new boolean[numVertices];
        for (final var index : mesh.getIndices()) {
            used[index] = true;
        }
        final var map = new int[numVertices];
        var count = 0;
        for (var v = 0; v < numVertices; v++) {
            map[v] = used[v] ? count++ : -1;
        }
        final var result = compactVertices(mesh, map, count);
        return new MeshCleaningResult(result, numVertices - count, 0, 0);
    }

    /**
     * Removes connected components (groups of triangles joined by shared edges) having fewer triangles than a
     * minimum. Triangles that repeat a vertex index belong to no component and are kept. Vertices are not
     * removed.
     *
     * @param mesh         mesh to be cleaned. It is not modified.
     * @param minTriangles minimum number of triangles of a component to be kept.
     * @return result with the cleaned mesh and the number of removed triangles.
     * @throws NullPointerException     if mesh is {@code null}.
     * @throws IllegalArgumentException if minTriangles is negative.
     */
    public static MeshCleaningResult removeSmallComponents(final TriangleMesh3D mesh, final int minTriangles) {
        return removeSmallComponents(mesh, minTriangles, 0.0);
    }

    /**
     * Removes connected components (groups of triangles joined by shared edges) having fewer triangles than a
     * minimum or an area lower than a fraction of the total area of the mesh. Triangles that repeat a vertex index
     * belong to no component and are kept. Vertices are not removed.
     *
     * @param mesh            mesh to be cleaned. It is not modified.
     * @param minTriangles    minimum number of triangles of a component to be kept.
     * @param minAreaFraction minimum area of a component to be kept, as a fraction (between 0 and 1) of the total
     *                        area of the mesh.
     * @return result with the cleaned mesh and the number of removed triangles.
     * @throws NullPointerException     if mesh is {@code null}.
     * @throws IllegalArgumentException if minTriangles is negative, or the fraction is NaN or not between 0 and 1.
     */
    public static MeshCleaningResult removeSmallComponents(final TriangleMesh3D mesh, final int minTriangles,
                                                           final double minAreaFraction) {
        Objects.requireNonNull(mesh);
        if (minTriangles < 0) {
            throw new IllegalArgumentException("minTriangles must not be negative");
        }
        if (Double.isNaN(minAreaFraction) || minAreaFraction < 0.0 || minAreaFraction > 1.0) {
            throw new IllegalArgumentException("minAreaFraction must be between 0 and 1");
        }
        final var numTriangles = mesh.getNumberOfTriangles();
        final var components = mesh.getTriangleComponents();
        final var numComponents = mesh.getNumberOfConnectedComponents();
        final var counts = new int[numComponents];
        final var areas = new double[numComponents];
        var totalArea = 0.0;
        for (var t = 0; t < numTriangles; t++) {
            final var area = mesh.getTriangleArea(t);
            totalArea += area;
            final var component = components[t];
            if (component >= 0) {
                counts[component]++;
                areas[component] += area;
            }
        }
        final var keep = new boolean[numTriangles];
        for (var t = 0; t < numTriangles; t++) {
            final var component = components[t];
            keep[t] = component < 0 || (counts[component] >= minTriangles
                    && areas[component] >= minAreaFraction * totalArea);
        }
        return keepTriangles(mesh, keep);
    }

    /**
     * Makes the winding of triangles consistent.
     * <p>
     * Each connected component is traversed across edges shared by exactly two triangles, flipping the triangles
     * that traverse a shared edge in the same direction as their neighbour. Edges shared by three or more triangles
     * are not crossed, and contradictions found in non-orientable parts (such as a Möbius strip) are ignored.
     * Then, closed components are flipped as a whole if their signed volume is negative, so that triangles point
     * outwards, and for open components the choice that flips the fewest triangles is taken. A flip swaps the
     * second and third index of a triangle. Triangles that repeat a vertex index are not modified, and stored
     * vertex normals are not modified either.
     *
     * @param mesh mesh to be cleaned. It is not modified.
     * @return result with the cleaned mesh and the number of flipped triangles as changed triangles.
     * @throws NullPointerException if mesh is {@code null}.
     */
    public static MeshCleaningResult orientConsistently(final TriangleMesh3D mesh) {
        Objects.requireNonNull(mesh);
        final var numTriangles = mesh.getNumberOfTriangles();
        final var indices = mesh.getIndices();
        final var coordinates = mesh.getCoordinates();
        final var components = mesh.getTriangleComponents();

        final var flip = new boolean[numTriangles];
        final var visited = new boolean[numTriangles];
        for (var start = 0; start < numTriangles; start++) {
            if (components[start] < 0 || visited[start]) {
                continue;
            }
            final var members = new ArrayList<Integer>();
            final var closed = walk(mesh, indices, components, start, flip, visited, members);
            var flips = 0;
            for (final int t : members) {
                if (flip[t]) {
                    flips++;
                }
            }
            final boolean invert;
            if (closed) {
                invert = signedVolume(coordinates, indices, flip, members) < 0.0;
            } else {
                invert = 2 * flips > members.size();
            }
            if (invert) {
                for (final int t : members) {
                    flip[t] = !flip[t];
                }
            }
        }

        final var newIndices = indices.clone();
        var changed = 0;
        for (var t = 0; t < numTriangles; t++) {
            if (flip[t]) {
                final var offset = t * TriangleMesh3D.VERTICES_PER_TRIANGLE;
                newIndices[offset + 1] = indices[offset + 2];
                newIndices[offset + 2] = indices[offset + 1];
                changed++;
            }
        }
        final var result = build(mesh, mesh.getCoordinates(), newIndices, mesh.getNormals(), mesh.getColors(),
                mesh.getTextureCoordinates(), mesh.getTextureCoordinates2(), mesh.getExtraAttributes(),
                mesh.getTriangleGroups());
        return new MeshCleaningResult(result, 0, 0, changed);
    }

    /**
     * Walks the component of a triangle in breadth first order, computing which triangles need to be flipped to
     * be consistent with the start triangle.
     *
     * @param mesh       mesh being cleaned.
     * @param indices    triangle indices of the mesh.
     * @param components component of each triangle.
     * @param start      first triangle of the component.
     * @param flip       flags where flips are stored.
     * @param visited    flags of already visited triangles.
     * @param members    list where triangles of the component are stored.
     * @return true if every edge of the component belongs to exactly two triangles.
     */
    private static boolean walk(final TriangleMesh3D mesh, final int[] indices, final int[] components,
                                final int start, final boolean[] flip, final boolean[] visited,
                                final List<Integer> members) {
        var closed = true;
        final var queue = new ArrayDeque<Integer>();
        queue.add(start);
        visited[start] = true;
        while (!queue.isEmpty()) {
            final var t = queue.poll();
            members.add(t);
            final var offset = t * TriangleMesh3D.VERTICES_PER_TRIANGLE;
            final var a = indices[offset];
            final var b = flip[t] ? indices[offset + 2] : indices[offset + 1];
            final var c = flip[t] ? indices[offset + 1] : indices[offset + 2];
            final var effective = new int[]{a, b, c};
            for (var e = 0; e < effective.length; e++) {
                final var u = effective[e];
                final var v = effective[(e + 1) % effective.length];
                final var edgeTriangles = mesh.getEdgeTriangles(u, v);
                if (edgeTriangles.length != 2) {
                    closed = false;
                    continue;
                }
                final var neighbor = edgeTriangles[0] == t ? edgeTriangles[1] : edgeTriangles[0];
                if (components[neighbor] != components[t] || visited[neighbor]) {
                    continue;
                }
                visited[neighbor] = true;
                // the neighbour must traverse the edge as v -> u
                flip[neighbor] = hasDirectedEdge(indices, neighbor, u, v);
                queue.add(neighbor);
            }
        }
        return closed;
    }

    /**
     * Checks whether a triangle, in its original winding, traverses an edge from one vertex to another.
     *
     * @param indices  triangle indices of the mesh.
     * @param triangle triangle to check.
     * @param from     start vertex.
     * @param to       end vertex.
     * @return true if the triangle contains the directed edge.
     */
    private static boolean hasDirectedEdge(final int[] indices, final int triangle, final int from, final int to) {
        final var offset = triangle * TriangleMesh3D.VERTICES_PER_TRIANGLE;
        for (var e = 0; e < TriangleMesh3D.VERTICES_PER_TRIANGLE; e++) {
            final var next = indices[offset + (e + 1) % TriangleMesh3D.VERTICES_PER_TRIANGLE];
            if (indices[offset + e] == from && next == to) {
                return true;
            }
        }
        return false;
    }

    /**
     * Computes the signed volume of a set of triangles taking tentative flips into account.
     *
     * @param coordinates mesh coordinates.
     * @param indices     mesh indices.
     * @param flip        tentative flips.
     * @param members     triangles to be used.
     * @return signed volume.
     */
    private static double signedVolume(final double[] coordinates, final int[] indices, final boolean[] flip,
                                       final List<Integer> members) {
        // vertices are taken relative to a vertex of the component, so that the sign is reliable when the mesh is
        // far from the origin compared with its size
        final var reference = indices[members.get(0) * TriangleMesh3D.VERTICES_PER_TRIANGLE]
                * TriangleMesh3D.COORDINATES_PER_VERTEX;
        final var refX = coordinates[reference];
        final var refY = coordinates[reference + 1];
        final var refZ = coordinates[reference + 2];
        var sum = 0.0;
        for (final int t : members) {
            final var offset = t * TriangleMesh3D.VERTICES_PER_TRIANGLE;
            final var a = indices[offset] * TriangleMesh3D.COORDINATES_PER_VERTEX;
            final var b = (flip[t] ? indices[offset + 2] : indices[offset + 1])
                    * TriangleMesh3D.COORDINATES_PER_VERTEX;
            final var c = (flip[t] ? indices[offset + 1] : indices[offset + 2])
                    * TriangleMesh3D.COORDINATES_PER_VERTEX;
            sum += TriangleMesh3D.tripleProduct(coordinates, a, b, c, refX, refY, refZ);
        }
        return sum;
    }

    /**
     * Welds only equal coordinates using a hash.
     *
     * @param coordinates      vertex coordinates.
     * @param tex1             first texture coordinates or null to ignore them.
     * @param tex2             second texture coordinates or null to ignore them.
     * @param textureTolerance texture tolerance.
     * @param map              array where new vertex of each vertex is stored.
     * @param heads            list where first vertex of each cluster is stored.
     */
    private static void weldExact(final double[] coordinates, final float[] tex1, final float[] tex2,
                                  final double textureTolerance, final int[] map, final List<Integer> heads) {
        final var seen = new HashMap<PointKey, List<Integer>>();
        for (var i = 0; i < map.length; i++) {
            final var offset = i * TriangleMesh3D.COORDINATES_PER_VERTEX;
            // adding 0.0 turns -0.0 into 0.0
            final var key = new PointKey(coordinates[offset] + 0.0, coordinates[offset + 1] + 0.0,
                    coordinates[offset + 2] + 0.0);
            final var candidates = seen.computeIfAbsent(key, k -> new ArrayList<>());
            var found = -1;
            for (final int head : candidates) {
                if (texturesCompatible(tex1, tex2, head, i, textureTolerance)) {
                    found = map[head];
                    break;
                }
            }
            if (found >= 0) {
                map[i] = found;
            } else {
                map[i] = heads.size();
                heads.add(i);
                candidates.add(i);
            }
        }
    }

    /**
     * Welds vertices using a k-d tree.
     *
     * @param coordinates      vertex coordinates.
     * @param tolerance        distance tolerance.
     * @param tex1             first texture coordinates or null to ignore them.
     * @param tex2             second texture coordinates or null to ignore them.
     * @param textureTolerance texture tolerance.
     * @param map              array where new vertex of each vertex is stored (-1 initially).
     * @param heads            list where first vertex of each cluster is stored.
     */
    private static void weldWithTolerance(final double[] coordinates, final double tolerance, final float[] tex1,
                                          final float[] tex2, final double textureTolerance, final int[] map,
                                          final List<Integer> heads) {
        final var numVertices = map.length;
        final var points = new ArrayList<Point3D>(numVertices);
        for (var i = 0; i < numVertices; i++) {
            final var offset = i * TriangleMesh3D.COORDINATES_PER_VERTEX;
            points.add(new InhomogeneousPoint3D(coordinates[offset], coordinates[offset + 1],
                    coordinates[offset + 2]));
        }
        final var tree = new KDTree3D(points);
        var nmax = INITIAL_NEIGHBORS;
        var list = new int[nmax];
        for (var i = 0; i < numVertices; i++) {
            if (map[i] >= 0) {
                continue;
            }
            var found = tree.locateNear(points.get(i), tolerance, list, nmax);
            while (found == nmax && nmax < numVertices) {
                nmax = Math.min(numVertices, nmax * 2);
                list = new int[nmax];
                found = tree.locateNear(points.get(i), tolerance, list, nmax);
            }
            final var cluster = heads.size();
            for (var j = 0; j < found; j++) {
                final var other = list[j];
                if (map[other] < 0 && texturesCompatible(tex1, tex2, i, other, textureTolerance)) {
                    map[other] = cluster;
                }
            }
            map[i] = cluster;
            heads.add(i);
        }
    }

    /**
     * Computes the Euclidean distance between two vertices.
     *
     * @param coordinates vertex coordinates.
     * @param v1          first vertex.
     * @param v2          second vertex.
     * @return distance.
     */
    private static double distance(final double[] coordinates, final int v1, final int v2) {
        final var o1 = v1 * TriangleMesh3D.COORDINATES_PER_VERTEX;
        final var o2 = v2 * TriangleMesh3D.COORDINATES_PER_VERTEX;
        final var dx = coordinates[o1] - coordinates[o2];
        final var dy = coordinates[o1 + 1] - coordinates[o2 + 1];
        final var dz = coordinates[o1 + 2] - coordinates[o2 + 2];
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    /**
     * Checks whether two vertices have compatible texture coordinates.
     *
     * @param tex1      first texture coordinates or null.
     * @param tex2      second texture coordinates or null.
     * @param v1        first vertex.
     * @param v2        second vertex.
     * @param tolerance maximum difference of each component.
     * @return true if compatible.
     */
    private static boolean texturesCompatible(final float[] tex1, final float[] tex2, final int v1, final int v2,
                                              final double tolerance) {
        return compatible(tex1, v1, v2, tolerance) && compatible(tex2, v1, v2, tolerance);
    }

    /**
     * Checks whether two vertices have compatible values in one texture coordinates set.
     *
     * @param tex       texture coordinates or null.
     * @param v1        first vertex.
     * @param v2        second vertex.
     * @param tolerance maximum difference of each component.
     * @return true if compatible.
     */
    private static boolean compatible(final float[] tex, final int v1, final int v2, final double tolerance) {
        if (tex == null) {
            return true;
        }
        final var o1 = v1 * TriangleMesh3D.TEXTURE_COMPONENTS;
        final var o2 = v2 * TriangleMesh3D.TEXTURE_COMPONENTS;
        for (var k = 0; k < TriangleMesh3D.TEXTURE_COMPONENTS; k++) {
            if (Math.abs((double) tex[o1 + k] - (double) tex[o2 + k]) > tolerance) {
                return false;
            }
        }
        return true;
    }

    /**
     * Checks whether any index is repeated.
     *
     * @param a first index.
     * @param b second index.
     * @param c third index.
     * @return true if any two are equal.
     */
    private static boolean repeats(final int a, final int b, final int c) {
        return a == b || b == c || a == c;
    }

    /**
     * Builds a mesh keeping only some vertices and remapping indices.
     *
     * @param mesh     original mesh.
     * @param oldToNew new index of each vertex, or -1 for dropped vertices. The first vertex mapped to a new index
     *                 provides its data.
     * @param newCount number of new vertices.
     * @return new mesh.
     */
    private static TriangleMesh3D compactVertices(final TriangleMesh3D mesh, final int[] oldToNew,
                                                  final int newCount) {
        final var coordinates = mesh.getCoordinates();
        final var normals = mesh.getNormals();
        final var colors = mesh.getColors();
        final var colorComponents = mesh.getColorComponents();
        final var tex1 = mesh.getTextureCoordinates();
        final var tex2 = mesh.getTextureCoordinates2();
        final var extra = mesh.getExtraAttributes();
        final var extraComponents = mesh.getExtraAttributeComponents();

        final var newCoordinates = new double[newCount * TriangleMesh3D.COORDINATES_PER_VERTEX];
        final var newNormals = normals != null ? new double[newCount * TriangleMesh3D.NORMAL_COMPONENTS] : null;
        final var newColors = colors != null ? new float[newCount * colorComponents] : null;
        final var newTex1 = tex1 != null ? new float[newCount * TriangleMesh3D.TEXTURE_COMPONENTS] : null;
        final var newTex2 = tex2 != null ? new float[newCount * TriangleMesh3D.TEXTURE_COMPONENTS] : null;
        final var newExtra = extra != null ? new float[newCount * extraComponents] : null;

        final var filled = new boolean[newCount];
        for (var v = 0; v < oldToNew.length; v++) {
            final var n = oldToNew[v];
            if (n < 0 || filled[n]) {
                continue;
            }
            filled[n] = true;
            copy(coordinates, v, newCoordinates, n, TriangleMesh3D.COORDINATES_PER_VERTEX);
            if (newNormals != null) {
                copy(normals, v, newNormals, n, TriangleMesh3D.NORMAL_COMPONENTS);
            }
            if (newColors != null) {
                copy(colors, v, newColors, n, colorComponents);
            }
            if (newTex1 != null) {
                copy(tex1, v, newTex1, n, TriangleMesh3D.TEXTURE_COMPONENTS);
            }
            if (newTex2 != null) {
                copy(tex2, v, newTex2, n, TriangleMesh3D.TEXTURE_COMPONENTS);
            }
            if (newExtra != null) {
                copy(extra, v, newExtra, n, extraComponents);
            }
        }

        final var indices = mesh.getIndices();
        final var newIndices = new int[indices.length];
        for (var i = 0; i < indices.length; i++) {
            newIndices[i] = oldToNew[indices[i]];
        }
        return build(mesh, newCoordinates, newIndices, newNormals, newColors, newTex1, newTex2, newExtra,
                mesh.getTriangleGroups());
    }

    /**
     * Copies the data of one vertex.
     *
     * @param source     source array.
     * @param sourceItem source vertex.
     * @param target     target array.
     * @param targetItem target vertex.
     * @param size       number of values per vertex.
     */
    private static void copy(final Object source, final int sourceItem, final Object target, final int targetItem,
                             final int size) {
        System.arraycopy(source, sourceItem * size, target, targetItem * size, size);
    }

    /**
     * Builds a result that keeps only some triangles, leaving vertices untouched.
     *
     * @param mesh original mesh.
     * @param keep flags of triangles to be kept.
     * @return result with the new mesh.
     */
    private static MeshCleaningResult keepTriangles(final TriangleMesh3D mesh, final boolean[] keep) {
        final var indices = mesh.getIndices();
        var kept = 0;
        for (final var flag : keep) {
            if (flag) {
                kept++;
            }
        }
        final var newIndices = new int[kept * TriangleMesh3D.VERTICES_PER_TRIANGLE];
        final var groups = mesh.getTriangleGroups();
        final var newGroups = groups != null ? new int[kept] : null;
        var pos = 0;
        for (var t = 0; t < keep.length; t++) {
            if (keep[t]) {
                System.arraycopy(indices, t * TriangleMesh3D.VERTICES_PER_TRIANGLE, newIndices,
                        pos * TriangleMesh3D.VERTICES_PER_TRIANGLE, TriangleMesh3D.VERTICES_PER_TRIANGLE);
                if (newGroups != null) {
                    newGroups[pos] = groups[t];
                }
                pos++;
            }
        }
        final var result = build(mesh, mesh.getCoordinates(), newIndices, mesh.getNormals(), mesh.getColors(),
                mesh.getTextureCoordinates(), mesh.getTextureCoordinates2(), mesh.getExtraAttributes(), newGroups);
        return new MeshCleaningResult(result, 0, keep.length - kept, 0);
    }

    /**
     * Builds a mesh with the 7-argument constructor, adding extra attributes and triangle groups.
     *
     * @param mesh            original mesh, used to get the number of color and extra attribute components.
     * @param coordinates     coordinates.
     * @param indices         indices.
     * @param normals         normals or null.
     * @param colors          colors or null.
     * @param tex1            first texture coordinates or null.
     * @param tex2            second texture coordinates or null.
     * @param extraAttributes extra attributes or null.
     * @param triangleGroups  triangle groups or null.
     * @return new mesh.
     */
    private static TriangleMesh3D build(final TriangleMesh3D mesh, final double[] coordinates, final int[] indices,
                                        final double[] normals, final float[] colors, final float[] tex1,
                                        final float[] tex2, final float[] extraAttributes,
                                        final int[] triangleGroups) {
        final var result = new TriangleMesh3D(coordinates, indices, normals, colors, mesh.getColorComponents(), tex1,
                tex2);
        result.setExtraAttributes(extraAttributes, mesh.getExtraAttributeComponents());
        result.setTriangleGroups(triangleGroups);
        return result;
    }

    /**
     * Checks that a value is not negative nor NaN.
     *
     * @param value value to check.
     * @param name  name of the parameter.
     * @throws IllegalArgumentException if invalid.
     */
    private static void checkNonNegative(final double value, final String name) {
        if (Double.isNaN(value) || value < 0.0) {
            throw new IllegalArgumentException(name + " must be positive or zero");
        }
    }

    /**
     * Key of a point to find equal points.
     *
     * @param x x coordinate.
     * @param y y coordinate.
     * @param z z coordinate.
     */
    private record PointKey(double x, double y, double z) {
    }

    /**
     * Key of a triangle with its sorted indices.
     *
     * @param a lowest index.
     * @param b middle index.
     * @param c highest index.
     */
    private record TriangleKey(int a, int b, int c) {
    }
}
