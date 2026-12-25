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

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;

/**
 * Builds the arrays of the meshes used by the tests of this package.
 */
final class MeshTestData {

    /**
     * Constructor. Prevents instantiation.
     */
    private MeshTestData() {
    }

    /**
     * Gets the coordinates of the 8 vertices of a unit cube.
     *
     * @return cube coordinates.
     */
    public static double[] cubeCoordinates() {
        return new double[]{
                0, 0, 0,
                1, 0, 0,
                1, 1, 0,
                0, 1, 0,
                0, 0, 1,
                1, 0, 1,
                1, 1, 1,
                0, 1, 1
        };
    }

    /**
     * Gets the indices of the 12 triangles of a unit cube (outward, counterclockwise seen from outside).
     *
     * @return cube indices.
     */
    public static int[] cubeIndices() {
        return new int[]{
                0, 2, 1, 0, 3, 2,
                4, 5, 6, 4, 6, 7,
                0, 1, 5, 0, 5, 4,
                3, 7, 6, 3, 6, 2,
                0, 4, 7, 0, 7, 3,
                1, 2, 6, 1, 6, 5
        };
    }

    /**
     * Gets the coordinates of a flat grid of quads on {@code z = 0}.
     *
     * @param columns number of columns of quads.
     * @param rows    number of rows of quads.
     * @return grid coordinates, with {@code (columns + 1) * (rows + 1)} vertices.
     */
    public static double[] gridCoordinates(final int columns, final int rows) {
        final var result = new double[(columns + 1) * (rows + 1) * 3];
        var pos = 0;
        for (var row = 0; row <= rows; row++) {
            for (var column = 0; column <= columns; column++) {
                result[pos++] = column;
                result[pos++] = row;
                result[pos++] = 0.0;
            }
        }
        return result;
    }

    /**
     * Gets the indices of a flat grid of quads, two triangles per quad.
     *
     * @param columns number of columns of quads.
     * @param rows    number of rows of quads.
     * @return grid indices.
     */
    public static int[] gridIndices(final int columns, final int rows) {
        final var result = new int[columns * rows * 6];
        var pos = 0;
        for (var row = 0; row < rows; row++) {
            for (var column = 0; column < columns; column++) {
                final var v00 = row * (columns + 1) + column;
                final var v10 = v00 + 1;
                final var v01 = v00 + columns + 1;
                final var v11 = v01 + 1;
                result[pos++] = v00;
                result[pos++] = v10;
                result[pos++] = v11;
                result[pos++] = v00;
                result[pos++] = v11;
                result[pos++] = v01;
            }
        }
        return result;
    }

    /**
     * Gets the coordinates of two unit cubes, the second one translated by (3, 0, 0).
     *
     * @return coordinates of 16 vertices.
     */
    public static double[] twoCubesCoordinates() {
        final var cube = cubeCoordinates();
        final var result = new double[cube.length * 2];
        System.arraycopy(cube, 0, result, 0, cube.length);
        for (var i = 0; i < cube.length; i += 3) {
            result[cube.length + i] = cube[i] + 3.0;
            result[cube.length + i + 1] = cube[i + 1];
            result[cube.length + i + 2] = cube[i + 2];
        }
        return result;
    }

    /**
     * Gets the indices of two unit cubes (24 triangles).
     *
     * @return indices of the two cubes.
     */
    public static int[] twoCubesIndices() {
        final var cube = cubeIndices();
        final var result = new int[cube.length * 2];
        System.arraycopy(cube, 0, result, 0, cube.length);
        for (var i = 0; i < cube.length; i++) {
            result[cube.length + i] = cube[i] + 8;
        }
        return result;
    }

    /**
     * Gets the coordinates of 5 vertices where three triangles share the edge (0, 1).
     *
     * @return coordinates of 5 vertices.
     */
    public static double[] sharedEdgeCoordinates() {
        return new double[]{
                0, 0, 0,
                1, 0, 0,
                0.5, 1, 0,
                0.5, 0, 1,
                0.5, -1, 0
        };
    }

    /**
     * Gets the indices of three triangles sharing the edge (0, 1).
     *
     * @return indices of three triangles.
     */
    public static int[] sharedEdgeIndices() {
        return new int[]{0, 1, 2, 0, 1, 3, 0, 1, 4};
    }

    /**
     * Gets an icosphere of radius 1 centred at the origin, with outward triangles and shared vertices.
     *
     * @param subdivisions number of times each triangle of the icosahedron is split in four. Level 5 has 20480
     *                     triangles.
     * @return the icosphere.
     */
    public static TriangleMesh3D icosphere(final int subdivisions) {
        final var golden = (1.0 + Math.sqrt(5.0)) / 2.0;
        final var vertices = new ArrayList<double[]>();
        for (final var vertex : new double[][]{
                {-1, golden, 0}, {1, golden, 0}, {-1, -golden, 0}, {1, -golden, 0},
                {0, -1, golden}, {0, 1, golden}, {0, -1, -golden}, {0, 1, -golden},
                {golden, 0, -1}, {golden, 0, 1}, {-golden, 0, -1}, {-golden, 0, 1}}) {
            vertices.add(normalize(vertex));
        }
        var indices = new int[]{
                0, 11, 5, 0, 5, 1, 0, 1, 7, 0, 7, 10, 0, 10, 11,
                1, 5, 9, 5, 11, 4, 11, 10, 2, 10, 7, 6, 7, 1, 8,
                3, 9, 4, 3, 4, 2, 3, 2, 6, 3, 6, 8, 3, 8, 9,
                4, 9, 5, 2, 4, 11, 6, 2, 10, 8, 6, 7, 9, 8, 1
        };

        for (var level = 0; level < subdivisions; level++) {
            final var midpoints = new HashMap<Long, Integer>();
            final var result = new int[indices.length * 4];
            var pos = 0;
            for (var i = 0; i < indices.length; i += 3) {
                final var a = indices[i];
                final var b = indices[i + 1];
                final var c = indices[i + 2];
                final var ab = midpoint(a, b, vertices, midpoints);
                final var bc = midpoint(b, c, vertices, midpoints);
                final var ca = midpoint(c, a, vertices, midpoints);
                for (final var index : new int[]{a, ab, ca, b, bc, ab, c, ca, bc, ab, bc, ca}) {
                    result[pos++] = index;
                }
            }
            indices = result;
        }

        return new TriangleMesh3D(flatten(vertices), indices);
    }

    /**
     * Gets a unit cube whose faces are split into quads, with shared vertices and outward triangles.
     *
     * @param quadsPerEdge number of quads along each edge of the cube.
     * @return the cube, with {@code 12 * quadsPerEdge * quadsPerEdge} triangles.
     */
    public static TriangleMesh3D subdividedCube(final int quadsPerEdge) {
        // origin and two directions of each face, so that their cross product points outwards
        final var faces = new int[][]{
                {0, 0, 0, 0, 1, 0, 1, 0, 0},
                {0, 0, 1, 1, 0, 0, 0, 1, 0},
                {0, 0, 0, 1, 0, 0, 0, 0, 1},
                {0, 1, 0, 0, 0, 1, 1, 0, 0},
                {0, 0, 0, 0, 0, 1, 0, 1, 0},
                {1, 0, 0, 0, 1, 0, 0, 0, 1}
        };
        final var vertices = new ArrayList<double[]>();
        final var lattice = new HashMap<String, Integer>();
        final var indices = new int[faces.length * quadsPerEdge * quadsPerEdge * 6];
        var pos = 0;
        for (final var face : faces) {
            for (var row = 0; row < quadsPerEdge; row++) {
                for (var column = 0; column < quadsPerEdge; column++) {
                    final var quad = new int[4];
                    for (var corner = 0; corner < quad.length; corner++) {
                        final var u = column + (corner == 1 || corner == 2 ? 1 : 0);
                        final var v = row + (corner >= 2 ? 1 : 0);
                        final var point = new int[3];
                        for (var axis = 0; axis < 3; axis++) {
                            point[axis] = face[axis] * quadsPerEdge + u * face[3 + axis] + v * face[6 + axis];
                        }
                        quad[corner] = lattice.computeIfAbsent(Arrays.toString(point), key -> {
                            vertices.add(new double[]{(double) point[0] / quadsPerEdge,
                                    (double) point[1] / quadsPerEdge, (double) point[2] / quadsPerEdge});
                            return vertices.size() - 1;
                        });
                    }
                    for (final var corner : new int[]{0, 1, 2, 0, 2, 3}) {
                        indices[pos++] = quad[corner];
                    }
                }
            }
        }
        return new TriangleMesh3D(flatten(vertices), indices);
    }

    /**
     * Gets a flat grid of quads covering the unit square on {@code z = 0}.
     *
     * @param columns number of columns of quads.
     * @param rows    number of rows of quads.
     * @return the grid.
     */
    public static TriangleMesh3D unitSquareGrid(final int columns, final int rows) {
        return new TriangleMesh3D(unitSquareCoordinates(columns, rows), gridIndices(columns, rows));
    }

    /**
     * Gets a flat grid of quads covering the unit square on {@code z = 0}, with shared vertices and two triangle
     * groups: group 0 for the quads on the left of {@code x = 0.5} and group 1 for the others.
     *
     * @param columns number of columns of quads, which must be even.
     * @param rows    number of rows of quads.
     * @return the grid with triangle groups.
     */
    public static TriangleMesh3D unitSquareGridWithGroups(final int columns, final int rows) {
        final var mesh = unitSquareGrid(columns, rows);
        final var groups = new int[mesh.getNumberOfTriangles()];
        for (var t = 0; t < groups.length; t++) {
            final var column = (t / 2) % columns;
            groups[t] = column < columns / 2 ? 0 : 1;
        }
        mesh.setTriangleGroups(groups);
        return mesh;
    }

    /**
     * Gets a copy of a mesh where every triangle has its own three vertices, whose normals are the normal of the
     * triangle. Other attributes and triangle groups are not copied.
     *
     * @param mesh mesh to take the triangles from.
     * @return the mesh with face normals, keeping the order of the triangles.
     */
    public static TriangleMesh3D withFaceNormals(final TriangleMesh3D mesh) {
        final var coordinates = mesh.getCoordinates();
        final var indices = mesh.getIndices();
        final var faceNormals = mesh.getTriangleNormals();
        final var resultCoordinates = new double[indices.length * 3];
        final var normals = new double[indices.length * 3];
        final var resultIndices = new int[indices.length];
        for (var i = 0; i < indices.length; i++) {
            System.arraycopy(coordinates, 3 * indices[i], resultCoordinates, 3 * i, 3);
            System.arraycopy(faceNormals, 3 * (i / 3), normals, 3 * i, 3);
            resultIndices[i] = i;
        }
        return new TriangleMesh3D(resultCoordinates, resultIndices, normals, null, 0, null, null);
    }

    /**
     * Gets a sphere of radius 1 centred at the origin, split in meridians and parallels, with outward triangles,
     * shared vertices and a single vertex at each pole.
     *
     * @param segments number of vertices of each parallel, at least 3.
     * @param rings    number of bands between the poles, at least 2, so there are {@code rings - 1} parallels.
     * @return the sphere, with {@code 2 * segments * (rings - 1)} triangles.
     */
    public static TriangleMesh3D uvSphere(final int segments, final int rings) {
        final var southPole = (rings - 1) * segments + 1;
        final var coordinates = new double[(southPole + 1) * 3];
        coordinates[2] = 1.0;
        coordinates[3 * southPole + 2] = -1.0;
        for (var ring = 1; ring < rings; ring++) {
            final var polar = Math.PI * ring / rings;
            for (var segment = 0; segment < segments; segment++) {
                final var azimuth = 2.0 * Math.PI * segment / segments;
                final var offset = 3 * ((ring - 1) * segments + segment + 1);
                coordinates[offset] = Math.sin(polar) * Math.cos(azimuth);
                coordinates[offset + 1] = Math.sin(polar) * Math.sin(azimuth);
                coordinates[offset + 2] = Math.cos(polar);
            }
        }

        final var indices = new int[2 * segments * (rings - 1) * 3];
        var pos = 0;
        final var lastParallel = (rings - 2) * segments + 1;
        for (var segment = 0; segment < segments; segment++) {
            final var next = (segment + 1) % segments;
            indices[pos++] = 0;
            indices[pos++] = 1 + segment;
            indices[pos++] = 1 + next;
            indices[pos++] = southPole;
            indices[pos++] = lastParallel + next;
            indices[pos++] = lastParallel + segment;
            for (var ring = 1; ring < rings - 1; ring++) {
                final var upper = (ring - 1) * segments + 1;
                final var lower = upper + segments;
                for (final var index : new int[]{upper + segment, lower + segment, lower + next,
                        upper + segment, lower + next, upper + next}) {
                    indices[pos++] = index;
                }
            }
        }
        return new TriangleMesh3D(coordinates, indices);
    }

    /**
     * Gets a flat grid covering the unit square, with texture coordinates equal to (x, y) and colors equal to
     * (x, y, 0).
     *
     * @param columns number of columns of quads.
     * @param rows    number of rows of quads.
     * @return the grid with attributes.
     */
    public static TriangleMesh3D unitSquareGridWithAttributes(final int columns, final int rows) {
        final var coordinates = unitSquareCoordinates(columns, rows);
        final var vertices = coordinates.length / 3;
        final var colors = new float[vertices * 3];
        final var textureCoordinates = new float[vertices * 2];
        for (var i = 0; i < vertices; i++) {
            textureCoordinates[2 * i] = (float) coordinates[3 * i];
            textureCoordinates[2 * i + 1] = (float) coordinates[3 * i + 1];
            colors[3 * i] = (float) coordinates[3 * i];
            colors[3 * i + 1] = (float) coordinates[3 * i + 1];
        }
        return new TriangleMesh3D(coordinates, gridIndices(columns, rows), null, colors, 3, textureCoordinates,
                null);
    }

    /**
     * Gets a flat grid covering the unit square with a texture seam along {@code x = 0.5}. The vertices of the seam are
     * duplicated: the triangles on the right side use the copies, appended after the grid vertices. Texture
     * coordinates are equal to (x, y) on the left side and to (x + 1, y) on the right side.
     *
     * @param columns number of columns of quads, which must be even.
     * @param rows    number of rows of quads.
     * @return the grid with a seam.
     */
    public static TriangleMesh3D seamUnitSquareGrid(final int columns, final int rows) {
        final var grid = unitSquareCoordinates(columns, rows);
        final var gridVertices = grid.length / 3;
        final var vertices = gridVertices + rows + 1;
        final var coordinates = Arrays.copyOf(grid, vertices * 3);
        final var seamColumn = columns / 2;
        for (var row = 0; row <= rows; row++) {
            System.arraycopy(grid, 3 * (row * (columns + 1) + seamColumn), coordinates, 3 * (gridVertices + row), 3);
        }

        final var indices = gridIndices(columns, rows);
        for (var i = 0; i < indices.length; i++) {
            final var column = indices[i] % (columns + 1);
            final var quadColumn = (i / 6) % columns;
            if (column == seamColumn && quadColumn >= seamColumn) {
                indices[i] = gridVertices + indices[i] / (columns + 1);
            }
        }

        final var textureCoordinates = new float[vertices * 2];
        for (var i = 0; i < vertices; i++) {
            final var right = i >= gridVertices || i % (columns + 1) > seamColumn;
            textureCoordinates[2 * i] = (float) (coordinates[3 * i] + (right ? 1.0 : 0.0));
            textureCoordinates[2 * i + 1] = (float) coordinates[3 * i + 1];
        }
        return new TriangleMesh3D(coordinates, indices, null, null, 0, textureCoordinates, null);
    }

    /**
     * Gets a height field over the unit square, with two waves along each side and heights between -0.05 and 0.05.
     *
     * @param columns number of columns of quads.
     * @param rows    number of rows of quads.
     * @return the wavy grid.
     */
    public static TriangleMesh3D wavyGrid(final int columns, final int rows) {
        final var coordinates = unitSquareCoordinates(columns, rows);
        for (var i = 0; i < coordinates.length; i += 3) {
            coordinates[i + 2] = 0.05 * Math.sin(4.0 * Math.PI * coordinates[i])
                    * Math.cos(4.0 * Math.PI * coordinates[i + 1]);
        }
        return new TriangleMesh3D(coordinates, gridIndices(columns, rows));
    }

    /**
     * Gets two flat quads which are only joined by a small triangle (2, 4, 8) touching each of them at one vertex.
     *
     * @return the mesh, with 5 triangles.
     */
    public static TriangleMesh3D linkedQuads() {
        return new TriangleMesh3D(new double[]{
                0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0,
                1.1, 1, 0, 2.1, 1, 0, 2.1, 2, 0, 1.1, 2, 0,
                1.05, 1.02, 0
        }, new int[]{0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7, 2, 4, 8});
    }

    /**
     * Gets the coordinates of a flat grid of quads covering the unit square.
     *
     * @param columns number of columns of quads.
     * @param rows    number of rows of quads.
     * @return grid coordinates.
     */
    private static double[] unitSquareCoordinates(final int columns, final int rows) {
        final var result = gridCoordinates(columns, rows);
        for (var i = 0; i < result.length; i += 3) {
            result[i] /= columns;
            result[i + 1] /= rows;
        }
        return result;
    }

    /**
     * Gets the index of the vertex at the middle of an edge of a sphere, creating it if needed.
     *
     * @param a         first end of the edge.
     * @param b         second end of the edge.
     * @param vertices  vertices of the sphere.
     * @param midpoints indices of the already created middle vertices, by edge.
     * @return index of the middle vertex.
     */
    private static int midpoint(final int a, final int b, final ArrayList<double[]> vertices,
                                final HashMap<Long, Integer> midpoints) {
        final var key = ((long) Math.min(a, b) << 32) | Math.max(a, b);
        return midpoints.computeIfAbsent(key, k -> {
            final var first = vertices.get(a);
            final var second = vertices.get(b);
            vertices.add(normalize(new double[]{first[0] + second[0], first[1] + second[1], first[2] + second[2]}));
            return vertices.size() - 1;
        });
    }

    /**
     * Scales a vector to unit length.
     *
     * @param vector vector to normalize.
     * @return normalized vector.
     */
    private static double[] normalize(final double[] vector) {
        final var norm = Math.sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
        return new double[]{vector[0] / norm, vector[1] / norm, vector[2] / norm};
    }

    /**
     * Copies a list of points into an array of coordinates.
     *
     * @param points points.
     * @return coordinates.
     */
    private static double[] flatten(final ArrayList<double[]> points) {
        return points.stream().flatMapToDouble(Arrays::stream).toArray();
    }
}
