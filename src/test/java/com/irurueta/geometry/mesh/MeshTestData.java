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
}
