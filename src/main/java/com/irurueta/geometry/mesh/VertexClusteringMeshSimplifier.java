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
import java.util.HashMap;
import java.util.HashSet;

/**
 * Simplifies meshes by vertex clustering: space is divided into a uniform grid of cubic cells, starting at the minimum
 * corner of the bounding box of the mesh, and the vertices of each cell are replaced by their mean position. It is
 * faster than edge collapse, but it does not preserve topology and gives a larger error for the same number of
 * triangles.
 * <p>
 * Normals, colors and texture coordinates of the clustered vertices are averaged. Normals are normalized again, and
 * are zero when they cancel out. When the mesh has texture coordinates, the vertices of a cell which are not connected
 * through edges inside the cell remain separate vertices at the same position, each with its own averaged attributes,
 * so that the two sides of a texture seam are not averaged. Triangles having two corners in the same cell, triangles
 * with zero area and repeated triangles are removed.
 * <p>
 * The size of the cells can be set with {@link #setCellSize(Double)}, in which case no stop condition can be set.
 * Otherwise, at least one stop condition must be set, and the cell size is searched by bisection:
 * <ul>
 * <li>With a target number of triangles, the smallest cell size whose number of triangles is at most the target is
 * searched. It is returned if its error is within the maximum error, if any.</li>
 * <li>Otherwise, or without a target, the result is that of the largest tested cell size whose measured error is within
 * the maximum error. Without a maximum error this is the coarsest mesh still having triangles.</li>
 * <li>If no tested cell size is within the maximum error, the result is the input mesh without its degenerate triangles
 * and unused vertices.</li>
 * </ul>
 * Because the number of triangles and the error do not always vary monotonically with the cell size, only tested and
 * verified sizes are returned, which might not be optimal. A search never returns a mesh without triangles, unless the
 * input has no triangles with a non-zero area.
 * <p>
 * The reported distances are positive infinity when the result has no triangles but the input had a surface, which
 * only happens with a cell size which is too large for the mesh.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/mesh-simplification.html">
 * Mesh simplification</a>.
 */
public class VertexClusteringMeshSimplifier extends MeshSimplifier {

    /**
     * Number of bisection steps of each search of a cell size.
     */
    private static final int SEARCH_STEPS = 24;

    /**
     * Smallest searched cell size, relative to the diagonal of the bounding box.
     */
    private static final double MINIMUM_RELATIVE_CELL_SIZE = 1e-9;

    /**
     * Largest searched cell size, relative to the diagonal of the bounding box. All vertices fall in one cell.
     */
    private static final double MAXIMUM_RELATIVE_CELL_SIZE = 2.0;

    /**
     * Norm of a sum of normals, relative to the sum of their norms, below which normals are considered to cancel out.
     */
    private static final double NORMAL_CANCELLATION_TOLERANCE = 1e-12;

    /**
     * Progress notified once vertices have been assigned to cells, when the cell size is set.
     */
    private static final double CELLS_PROGRESS = 0.25;

    /**
     * Progress notified once the mesh has been clustered, when the cell size is set.
     */
    private static final double CLUSTERING_PROGRESS = 0.5;

    /**
     * Size of the cells of the grid, or {@code null} to search it.
     */
    private Double cellSize;

    /**
     * Constructor.
     */
    public VertexClusteringMeshSimplifier() {
        super();
    }

    /**
     * Gets the size of the cells of the grid.
     *
     * @return length of the side of each cell, or {@code null} when the size is searched to meet the stop conditions.
     */
    public Double getCellSize() {
        return cellSize;
    }

    /**
     * Sets the size of the cells of the grid. When set, no stop condition can be set. A size so small that the number of
     * cells along the mesh is not a finite value makes {@link #simplify(TriangleMesh3D)} throw an
     * {@link IllegalArgumentException}.
     *
     * @param cellSize length of the side of each cell, or {@code null} to search it according to the stop conditions.
     * @throws LockedException          if this instance is running.
     * @throws IllegalArgumentException if the value is not greater than zero and finite.
     */
    public void setCellSize(final Double cellSize) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (cellSize != null && !(cellSize > 0.0 && cellSize < Double.POSITIVE_INFINITY)) {
            throw new IllegalArgumentException("Cell size must be greater than zero and finite");
        }
        this.cellSize = cellSize;
    }

    /**
     * {@inheritDoc}
     */
    @Override
    public MeshSimplifierMethod getMethod() {
        return MeshSimplifierMethod.VERTEX_CLUSTERING;
    }

    /**
     * Checks that either a cell size or at least one stop condition is set, but not both.
     *
     * @throws IllegalArgumentException if a cell size and a stop condition are set, or neither of them.
     */
    @Override
    protected void checkConfiguration() {
        if (cellSize != null && isStopConditionSet()) {
            throw new IllegalArgumentException("A cell size cannot be combined with stop conditions");
        }
        if (cellSize == null && !isStopConditionSet()) {
            throw new IllegalArgumentException("A cell size or a stop condition must be set");
        }
    }

    /**
     * {@inheritDoc}
     *
     * @throws IllegalArgumentException if the cell size is too small for the size of the mesh.
     */
    @Override
    protected MeshSimplificationResult doSimplify(final TriangleMesh3D mesh)
            throws MeshSimplifierCancelledException {
        final var input = new Input(mesh);
        final TriangleMesh3D simplified;
        if (cellSize != null) {
            if (Double.isInfinite(input.diagonal / cellSize)) {
                throw new IllegalArgumentException("Cell size is too small for the size of the mesh");
            }
            simplified = cluster(input, cellSize, true);
        } else if (input.cleaned.getNumberOfTriangles() == 0) {
            simplified = input.cleaned;
        } else {
            simplified = search(input, effectiveTargetTriangles(mesh), effectiveMaximumError(mesh));
        }

        final var distances = input.measure(simplified);
        return new MeshSimplificationResult(simplified, mesh.getNumberOfVertices(), mesh.getNumberOfTriangles(),
                simplified.getNumberOfVertices(), simplified.getNumberOfTriangles(), distances.maximum(),
                distances.mean());
    }

    /**
     * Searches the cell size meeting the stop conditions.
     *
     * @param input        data of the input mesh, which has triangles with a non-zero area.
     * @param target       target number of triangles, or {@code null}.
     * @param maximumError maximum error, or {@code null}.
     * @return the simplified mesh.
     * @throws MeshSimplifierCancelledException if the run is cancelled.
     */
    private TriangleMesh3D search(final Input input, final Integer target, final Double maximumError)
            throws MeshSimplifierCancelledException {
        final var minimum = Math.log(input.diagonal * MINIMUM_RELATIVE_CELL_SIZE);
        final var maximum = Math.log(input.diagonal * MAXIMUM_RELATIVE_CELL_SIZE);
        final var totalSteps = 2.0 * SEARCH_STEPS + 1.0;
        var step = 0;

        if (target != null) {
            // a size of zero, which changes nothing but the removal of degenerate data, is the smallest possible one
            if (input.cleaned.getNumberOfTriangles() <= target && isWithin(input, input.cleaned, maximumError)) {
                return input.cleaned;
            }

            TriangleMesh3D best = null;
            var low = minimum;
            var high = maximum;
            for (var i = 0; i < SEARCH_STEPS; i++) {
                final var middle = 0.5 * (low + high);
                final var candidate = cluster(input, Math.exp(middle), false);
                final var triangles = candidate.getNumberOfTriangles();
                if (triangles <= target) {
                    // sizes are tested in decreasing order among those meeting the target
                    if (triangles > 0) {
                        best = candidate;
                    }
                    high = middle;
                } else {
                    low = middle;
                }
                notifyProgress(++step / totalSteps);
            }
            if (best != null && isWithin(input, best, maximumError)) {
                return best;
            }
        }

        var best = input.cleaned;
        var low = minimum;
        var high = maximum;
        for (var i = 0; i < SEARCH_STEPS; i++) {
            final var middle = 0.5 * (low + high);
            final var candidate = cluster(input, Math.exp(middle), false);
            if (candidate.getNumberOfTriangles() > 0 && isWithin(input, candidate, maximumError)) {
                // sizes are tested in increasing order among those which are valid
                best = candidate;
                low = middle;
            } else {
                high = middle;
            }
            notifyProgress(++step / totalSteps);
        }
        return best;
    }

    /**
     * Indicates whether the error of a mesh is within a limit.
     *
     * @param input        data of the input mesh.
     * @param candidate    simplified mesh.
     * @param maximumError maximum error, or {@code null} when there is no limit.
     * @return {@code true} if there is no limit or the measured error does not exceed it.
     */
    private static boolean isWithin(final Input input, final TriangleMesh3D candidate, final Double maximumError) {
        return maximumError == null || input.measure(candidate).maximum() <= maximumError;
    }

    /**
     * Clusters the vertices of a mesh with a given cell size.
     *
     * @param input          data of the input mesh.
     * @param size           length of the side of each cell.
     * @param reportProgress whether progress of this single clustering is notified.
     * @return the clustered mesh.
     * @throws MeshSimplifierCancelledException if the run is cancelled.
     */
    private TriangleMesh3D cluster(final Input input, final double size, final boolean reportProgress)
            throws MeshSimplifierCancelledException {
        final var vertices = input.used.length;

        // cell of each used vertex, numbered in the order of its first vertex
        final var cells = new HashMap<Cell, Integer>();
        final var cellOf = new int[vertices];
        for (var v = 0; v < vertices; v++) {
            if (input.used[v]) {
                final var cell = new Cell(Math.floor((input.coordinates[3 * v] - input.minimum[0]) / size),
                        Math.floor((input.coordinates[3 * v + 1] - input.minimum[1]) / size),
                        Math.floor((input.coordinates[3 * v + 2] - input.minimum[2]) / size));
                cellOf[v] = cells.computeIfAbsent(cell, key -> cells.size());
            }
        }
        if (reportProgress) {
            notifyProgress(CELLS_PROGRESS);
        }

        // vertex of the output of each used vertex, numbered in the order of its first vertex
        final var groupOf = input.textured ? connectedGroups(input.indices, cellOf, vertices) : cellOf;
        final var clusterOfGroup = new int[input.textured ? vertices : cells.size()];
        Arrays.fill(clusterOfGroup, -1);
        final var clusterOf = new int[vertices];
        var clusters = 0;
        for (var v = 0; v < vertices; v++) {
            if (input.used[v]) {
                if (clusterOfGroup[groupOf[v]] < 0) {
                    clusterOfGroup[groupOf[v]] = clusters++;
                }
                clusterOf[v] = clusterOfGroup[groupOf[v]];
            }
        }

        // positions are averaged by cell, so that split vertices of a cell stay together
        final var positions = average(input.coordinates, 3, input.used, cellOf, cells.size());
        final var cellOfCluster = new int[clusters];
        for (var v = 0; v < vertices; v++) {
            if (input.used[v]) {
                cellOfCluster[clusterOf[v]] = cellOf[v];
            }
        }
        final var coordinates = new double[3 * clusters];
        for (var c = 0; c < clusters; c++) {
            System.arraycopy(positions, 3 * cellOfCluster[c], coordinates, 3 * c, 3);
        }

        final var indices = clusterTriangles(input.indices, cellOf, clusterOf, coordinates);
        if (reportProgress) {
            notifyProgress(CLUSTERING_PROGRESS);
        }

        final var normals = input.normals == null ? null
                : averageNormals(input.normals, input.used, clusterOf, clusters);
        final var colors = input.colors == null ? null
                : average(input.colors, input.colorComponents, input.used, clusterOf, clusters);
        final var textureCoordinates = input.textureCoordinates == null ? null
                : average(input.textureCoordinates, TriangleMesh3D.TEXTURE_COMPONENTS, input.used, clusterOf,
                clusters);
        final var textureCoordinates2 = input.textureCoordinates2 == null ? null
                : average(input.textureCoordinates2, TriangleMesh3D.TEXTURE_COMPONENTS, input.used, clusterOf,
                clusters);

        return compact(coordinates, indices, normals, colors, input.colorComponents, textureCoordinates,
                textureCoordinates2);
    }

    /**
     * Groups vertices of the same cell which are connected through edges inside the cell.
     *
     * @param indices  vertex indices of the triangles.
     * @param cellOf   cell of each vertex.
     * @param vertices number of vertices.
     * @return for each vertex, a representative vertex of its group.
     */
    private static int[] connectedGroups(final int[] indices, final int[] cellOf, final int vertices) {
        final var parents = new int[vertices];
        for (var v = 0; v < vertices; v++) {
            parents[v] = v;
        }
        for (var i = 0; i < indices.length; i += 3) {
            for (var corner = 0; corner < 3; corner++) {
                final var a = indices[i + corner];
                final var b = indices[i + (corner + 1) % 3];
                if (cellOf[a] == cellOf[b]) {
                    parents[root(parents, a)] = root(parents, b);
                }
            }
        }
        for (var v = 0; v < vertices; v++) {
            parents[v] = root(parents, v);
        }
        return parents;
    }

    /**
     * Finds the representative of a vertex in a disjoint set forest, shortening the path to it.
     *
     * @param parents parent of each vertex.
     * @param vertex  a vertex.
     * @return representative of the set of the vertex.
     */
    private static int root(final int[] parents, final int vertex) {
        var v = vertex;
        while (parents[v] != v) {
            parents[v] = parents[parents[v]];
            v = parents[v];
        }
        return v;
    }

    /**
     * Builds the triangles of the clustered mesh, removing those having two corners in the same cell, zero area or
     * the same vertices as a previous one.
     *
     * @param indices     vertex indices of the input triangles.
     * @param cellOf      cell of each input vertex.
     * @param clusterOf   output vertex of each input vertex.
     * @param coordinates coordinates of the output vertices.
     * @return vertex indices of the output triangles.
     */
    private static int[] clusterTriangles(final int[] indices, final int[] cellOf, final int[] clusterOf,
                                          final double[] coordinates) {
        final var candidates = new int[indices.length];
        var size = 0;
        for (var i = 0; i < indices.length; i += 3) {
            final var a = indices[i];
            final var b = indices[i + 1];
            final var c = indices[i + 2];
            if (cellOf[a] != cellOf[b] && cellOf[b] != cellOf[c] && cellOf[c] != cellOf[a]) {
                candidates[size++] = clusterOf[a];
                candidates[size++] = clusterOf[b];
                candidates[size++] = clusterOf[c];
            }
        }

        final var mesh = new TriangleMesh3D(coordinates, Arrays.copyOf(candidates, size));
        final var seen = new HashSet<Triangle>();
        final var result = new int[size];
        var length = 0;
        for (var t = 0; t < size / 3; t++) {
            if (mesh.getTriangleArea(t) > 0.0 && seen.add(Triangle.of(candidates[3 * t], candidates[3 * t + 1],
                    candidates[3 * t + 2]))) {
                System.arraycopy(candidates, 3 * t, result, length, 3);
                length += 3;
            }
        }
        return Arrays.copyOf(result, length);
    }

    /**
     * Averages the values of the used vertices of each group. Values are accumulated relative to those of the first
     * vertex of the group, so that a group of equal values keeps them exactly.
     *
     * @param values     values of the vertices.
     * @param components number of values per vertex.
     * @param used       whether each vertex is used.
     * @param groupOf    group of each vertex.
     * @param groups     number of groups.
     * @return mean values of each group.
     */
    private static double[] average(final double[] values, final int components, final boolean[] used,
                                    final int[] groupOf, final int groups) {
        final var first = new int[groups];
        Arrays.fill(first, -1);
        final var counts = new int[groups];
        final var result = new double[components * groups];
        for (var v = 0; v < used.length; v++) {
            if (used[v]) {
                final var group = groupOf[v];
                if (first[group] < 0) {
                    first[group] = v;
                }
                counts[group]++;
                for (var i = 0; i < components; i++) {
                    result[components * group + i] += values[components * v + i]
                            - values[components * first[group] + i];
                }
            }
        }
        for (var group = 0; group < groups; group++) {
            for (var i = 0; i < components; i++) {
                final var pos = components * group + i;
                result[pos] = values[components * first[group] + i] + result[pos] / counts[group];
            }
        }
        return result;
    }

    /**
     * Averages single precision values of the used vertices of each group.
     *
     * @param values     values of the vertices.
     * @param components number of values per vertex.
     * @param used       whether each vertex is used.
     * @param groupOf    group of each vertex.
     * @param groups     number of groups.
     * @return mean values of each group.
     */
    private static float[] average(final float[] values, final int components, final boolean[] used,
                                   final int[] groupOf, final int groups) {
        final var doubles = new double[values.length];
        for (var i = 0; i < values.length; i++) {
            doubles[i] = values[i];
        }
        final var means = average(doubles, components, used, groupOf, groups);
        final var result = new float[means.length];
        for (var i = 0; i < means.length; i++) {
            result[i] = (float) means[i];
        }
        return result;
    }

    /**
     * Averages and normalizes the normals of the used vertices of each group.
     *
     * @param normals normals of the vertices.
     * @param used    whether each vertex is used.
     * @param groupOf group of each vertex.
     * @param groups  number of groups.
     * @return unit normal of each group, or zero when the normals of the group cancel out.
     */
    private static double[] averageNormals(final double[] normals, final boolean[] used, final int[] groupOf,
                                           final int groups) {
        final var result = new double[3 * groups];
        final var norms = new double[groups];
        for (var v = 0; v < used.length; v++) {
            if (used[v]) {
                final var group = groupOf[v];
                for (var i = 0; i < 3; i++) {
                    result[3 * group + i] += normals[3 * v + i];
                }
                norms[group] += Math.hypot(Math.hypot(normals[3 * v], normals[3 * v + 1]), normals[3 * v + 2]);
            }
        }
        for (var group = 0; group < groups; group++) {
            final var pos = 3 * group;
            final var norm = Math.hypot(Math.hypot(result[pos], result[pos + 1]), result[pos + 2]);
            final var valid = norm > NORMAL_CANCELLATION_TOLERANCE * norms[group];
            for (var i = 0; i < 3; i++) {
                result[pos + i] = valid ? result[pos + i] / norm : 0.0;
            }
        }
        return result;
    }

    /**
     * Creates a mesh with only the vertices used by the triangles, keeping their relative order.
     *
     * @param coordinates         coordinates of the vertices.
     * @param indices             vertex indices of the triangles.
     * @param normals             normals, or {@code null}.
     * @param colors              colors, or {@code null}.
     * @param colorComponents     number of color components.
     * @param textureCoordinates  first texture coordinates, or {@code null}.
     * @param textureCoordinates2 second texture coordinates, or {@code null}.
     * @return the mesh.
     */
    private static TriangleMesh3D compact(final double[] coordinates, final int[] indices, final double[] normals,
                                          final float[] colors, final int colorComponents,
                                          final float[] textureCoordinates, final float[] textureCoordinates2) {
        final var vertices = coordinates.length / 3;
        final var used = new boolean[vertices];
        for (final var index : indices) {
            used[index] = true;
        }
        final var map = new int[vertices];
        final var kept = new int[vertices];
        var count = 0;
        for (var v = 0; v < vertices; v++) {
            if (used[v]) {
                kept[count] = v;
                map[v] = count++;
            }
        }
        final var newIndices = new int[indices.length];
        for (var i = 0; i < indices.length; i++) {
            newIndices[i] = map[indices[i]];
        }

        final var selected = Arrays.copyOf(kept, count);
        return new TriangleMesh3D(select(coordinates, 3, selected), newIndices,
                normals == null ? null : select(normals, TriangleMesh3D.NORMAL_COMPONENTS, selected),
                colors == null ? null : select(colors, colorComponents, selected), colorComponents,
                textureCoordinates == null ? null
                        : select(textureCoordinates, TriangleMesh3D.TEXTURE_COMPONENTS, selected),
                textureCoordinates2 == null ? null
                        : select(textureCoordinates2, TriangleMesh3D.TEXTURE_COMPONENTS, selected));
    }

    /**
     * Copies the values of some vertices.
     *
     * @param values     values of all the vertices.
     * @param components number of values per vertex.
     * @param vertices   vertices to copy.
     * @return values of the copied vertices.
     */
    private static double[] select(final double[] values, final int components, final int[] vertices) {
        final var result = new double[components * vertices.length];
        for (var i = 0; i < vertices.length; i++) {
            System.arraycopy(values, components * vertices[i], result, components * i, components);
        }
        return result;
    }

    /**
     * Copies the single precision values of some vertices.
     *
     * @param values     values of all the vertices.
     * @param components number of values per vertex.
     * @param vertices   vertices to copy.
     * @return values of the copied vertices.
     */
    private static float[] select(final float[] values, final int components, final int[] vertices) {
        final var result = new float[components * vertices.length];
        for (var i = 0; i < vertices.length; i++) {
            System.arraycopy(values, components * vertices[i], result, components * i, components);
        }
        return result;
    }

    /**
     * Cell of the grid, identified by its position along each axis.
     *
     * @param x position along the x axis.
     * @param y position along the y axis.
     * @param z position along the z axis.
     */
    private record Cell(double x, double y, double z) {
    }

    /**
     * Vertices of a triangle regardless of their order.
     *
     * @param first  lowest vertex.
     * @param second middle vertex.
     * @param third  highest vertex.
     */
    private record Triangle(int first, int second, int third) {

        /**
         * Creates the key of a triangle.
         *
         * @param a first vertex.
         * @param b second vertex.
         * @param c third vertex.
         * @return the key.
         */
        private static Triangle of(final int a, final int b, final int c) {
            final var lowest = Math.min(a, Math.min(b, c));
            final var highest = Math.max(a, Math.max(b, c));
            return new Triangle(lowest, a + b + c - lowest - highest, highest);
        }
    }

    /**
     * Data of the input mesh, read once per run.
     */
    private static final class Input {

        /**
         * Coordinates of the vertices.
         */
        private final double[] coordinates;

        /**
         * Vertex indices of the triangles.
         */
        private final int[] indices;

        /**
         * Normals of the vertices, or {@code null}.
         */
        private final double[] normals;

        /**
         * Colors of the vertices, or {@code null}.
         */
        private final float[] colors;

        /**
         * Number of color components.
         */
        private final int colorComponents;

        /**
         * First texture coordinates, or {@code null}.
         */
        private final float[] textureCoordinates;

        /**
         * Second texture coordinates, or {@code null}.
         */
        private final float[] textureCoordinates2;

        /**
         * Whether the mesh has any texture coordinates.
         */
        private final boolean textured;

        /**
         * Whether each vertex is used by any triangle.
         */
        private final boolean[] used;

        /**
         * Minimum corner of the bounding box of the used vertices.
         */
        private final double[] minimum = new double[3];

        /**
         * Length of the diagonal of the bounding box of the used vertices.
         */
        private final double diagonal;

        /**
         * Input mesh without its degenerate triangles and unused vertices.
         */
        private final TriangleMesh3D cleaned;

        /**
         * Coordinates of the vertices of the triangles having a non-zero area, from which distances are measured.
         */
        private final double[] surfacePoints;

        /**
         * Constructor.
         *
         * @param mesh input mesh.
         */
        private Input(final TriangleMesh3D mesh) {
            coordinates = mesh.getCoordinates();
            indices = mesh.getIndices();
            normals = mesh.getNormals();
            colors = mesh.getColors();
            colorComponents = mesh.getColorComponents();
            textureCoordinates = mesh.getTextureCoordinates();
            textureCoordinates2 = mesh.getTextureCoordinates2();
            textured = textureCoordinates != null || textureCoordinates2 != null;

            used = new boolean[coordinates.length / 3];
            final var maximum = new double[3];
            Arrays.fill(minimum, Double.POSITIVE_INFINITY);
            Arrays.fill(maximum, Double.NEGATIVE_INFINITY);
            for (final var index : indices) {
                used[index] = true;
                for (var axis = 0; axis < 3; axis++) {
                    minimum[axis] = Math.min(minimum[axis], coordinates[3 * index + axis]);
                    maximum[axis] = Math.max(maximum[axis], coordinates[3 * index + axis]);
                }
            }
            diagonal = indices.length == 0 ? 0.0 : Math.hypot(Math.hypot(maximum[0] - minimum[0],
                    maximum[1] - minimum[1]), maximum[2] - minimum[2]);

            final var valid = new int[indices.length];
            var length = 0;
            for (var t = 0; t < indices.length / 3; t++) {
                if (mesh.getTriangleArea(t) > 0.0) {
                    System.arraycopy(indices, 3 * t, valid, length, 3);
                    length += 3;
                }
            }
            cleaned = compact(coordinates, Arrays.copyOf(valid, length), normals, colors, colorComponents,
                    textureCoordinates, textureCoordinates2);
            surfacePoints = cleaned.getCoordinates();
        }

        /**
         * Measures the distance from the original surface vertices to a mesh.
         *
         * @param mesh simplified mesh.
         * @return maximum and mean distances.
         */
        private MeshSurfaceDistance.Distances measure(final TriangleMesh3D mesh) {
            return new MeshSurfaceDistance(mesh.getCoordinates(), mesh.getIndices()).measure(surfacePoints);
        }
    }
}
