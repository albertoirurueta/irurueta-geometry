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

import org.junit.jupiter.api.Test;

import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link CollapseMesh}.
 */
class CollapseMeshTest {

    /**
     * Tolerance of computed values.
     */
    private static final double ERROR = 1e-12;

    /**
     * Tolerance of values stored as floats.
     */
    private static final float FLOAT_ERROR = 1e-6f;

    /**
     * Number of columns and rows of the grids used by the tests.
     */
    private static final int SIZE = 4;

    /**
     * Vertex of {@link MeshTestData#seamUnitSquareGrid(int, int)} on the seam at its lower end.
     */
    private static final int SEAM_END = 2;

    /**
     * First interior vertex of the seam of the grid.
     */
    private static final int SEAM_LOWER = 7;

    /**
     * Vertex at the centre of the grid, which is on the seam.
     */
    private static final int CENTER = 12;

    /**
     * Vertex at the left of the centre of the grid.
     */
    private static final int LEFT_OF_CENTER = 11;

    /**
     * Verifies that a {@code null} mesh is rejected.
     */
    @Test
    void constructor_whenMeshIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new CollapseMesh(null, false, false));
    }

    /**
     * Verifies that equal positions are joined and equal attributes become one wedge.
     */
    @Test
    void constructor_whenPositionsAreRepeated_joinsVerticesAndMergesEqualWedges() {
        final var coordinates = new double[]{
                0, 0, 0, 1, 0, 0, 1, 1, 0,
                -0.0, 0, 0, 1, 1, 0, 0, 1, 0};
        final var textureCoordinates = new float[]{0, 0, 1, 0, 1, 1, 0, 0, 5, 5, 0, 1};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2, 3, 4, 5}, null, null, 0,
                textureCoordinates, null);

        final var instance = new CollapseMesh(mesh, false, false);

        assertEquals(4, instance.vertexCount());
        assertEquals(2, instance.triangleCount());
        assertEquals(2, instance.liveTriangleCount());
        final var result = instance.toMesh();
        assertEquals(5, result.getNumberOfVertices());
        assertArrayEquals(new int[]{0, 1, 2, 0, 3, 4}, result.getIndices());
        assertArrayEquals(new float[]{0, 0, 1, 0, 1, 1, 5, 5, 0, 1}, result.getTextureCoordinates());
        assertTrue(instance.isSeamEdge(0, 2));
        assertTrue(instance.isSeamEdge(2, 0));
    }

    /**
     * Verifies that triangles repeating a vertex or a position, and unused vertices, are dropped.
     */
    @Test
    void constructor_whenTrianglesRepeatAPosition_dropsThem() {
        final var coordinates = new double[]{9, 9, 9, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{1, 1, 2, 1, 4, 3, 1, 2, 3});

        final var instance = new CollapseMesh(mesh, false, false);

        assertEquals(3, instance.vertexCount());
        assertEquals(1, instance.liveTriangleCount());
        assertArrayEquals(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0}, instance.toMesh().getCoordinates());
    }

    /**
     * Verifies that an empty mesh gives an empty result keeping its kinds of attributes.
     */
    @Test
    void constructor_whenMeshIsEmpty_returnsEmptyMesh() {
        final var instance = new CollapseMesh(new TriangleMesh3D(), false, false);

        final var result = instance.toMesh();

        assertEquals(0, instance.vertexCount());
        assertEquals(0, result.getNumberOfVertices());
        assertEquals(0, result.getNumberOfTriangles());
        assertNull(result.getNormals());
        assertNull(result.getColors());
    }

    /**
     * Verifies that only boundary vertices of a grid are boundary vertices, and none of them is fixed.
     */
    @Test
    void isBoundary_whenGrid_returnsTrueOnlyForBoundaryVertices() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGrid(SIZE, SIZE), false, false);

        for (var v = 0; v < instance.vertexCount(); v++) {
            assertEquals(isOnBorder(v), instance.isBoundary(v));
            assertFalse(instance.isSeam(v));
            assertFalse(instance.isFixed(v));
        }
        assertEquals(1, instance.edgeTriangleCount(0, 1));
        assertEquals(2, instance.edgeTriangleCount(SEAM_LOWER, CENTER));
        assertEquals(0, instance.edgeTriangleCount(0, CENTER));
    }

    /**
     * Verifies that locking the boundary fixes exactly the boundary vertices.
     */
    @Test
    void isFixed_whenBoundaryIsLocked_returnsTrueForBoundaryVertices() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGrid(SIZE, SIZE), true, false);

        for (var v = 0; v < instance.vertexCount(); v++) {
            assertEquals(isOnBorder(v), instance.isFixed(v));
        }
    }

    /**
     * Verifies the classification of a seam: interior vertices are seams and its ends on the boundary are fixed.
     */
    @Test
    void isSeam_whenTextureSeam_classifiesInteriorVerticesAndEnds() {
        final var instance = new CollapseMesh(MeshTestData.seamUnitSquareGrid(SIZE, SIZE), false, false);

        assertEquals(25, instance.vertexCount());
        for (var v = 0; v < instance.vertexCount(); v++) {
            final var onSeam = v % (SIZE + 1) == SIZE / 2;
            final var end = v == SEAM_END || v == SEAM_END + 4 * (SIZE + 1);
            assertEquals(onSeam, instance.isSeam(v));
            assertEquals(end, instance.isFixed(v));
        }
        assertTrue(instance.isSeamEdge(SEAM_LOWER, CENTER));
        assertFalse(instance.isSeamEdge(LEFT_OF_CENTER, CENTER));
    }

    /**
     * Verifies that locking seams fixes all the seam vertices.
     */
    @Test
    void isFixed_whenSeamsAreLocked_returnsTrueForSeamVertices() {
        final var instance = new CollapseMesh(MeshTestData.seamUnitSquareGrid(SIZE, SIZE), false, true);

        for (var v = 0; v < instance.vertexCount(); v++) {
            assertEquals(instance.isSeam(v), instance.isFixed(v));
        }
    }

    /**
     * Verifies that the ends of a seam inside the surface are fixed.
     */
    @Test
    void isFixed_whenSeamEndsInsideTheSurface_returnsTrue() {
        // only the centre is split, so the seam goes from the vertex below it to the vertex above it
        final var instance = new CollapseMesh(partialSeamGrid(), false, false);

        assertTrue(instance.isSeam(CENTER));
        assertFalse(instance.isFixed(CENTER));
        assertTrue(instance.isSeam(SEAM_LOWER));
        assertTrue(instance.isFixed(SEAM_LOWER));
        assertTrue(instance.isFixed(CENTER + SIZE + 1));
    }

    /**
     * Verifies that a vertex with two wedges and no seam edge, and one with three wedges, are fixed.
     */
    @Test
    void isFixed_whenWedgesDoNotFormASeam_returnsTrue() {
        // two separate fans meeting at vertex 0, each one with its own texture coordinates
        final var coordinates = new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, -1, 0};
        final var textureCoordinates = new float[]{0, 0, 1, 0, 0, 1, 2, 2, 1, 0, 0, 1};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2, 3, 4, 5}, null, null, 0,
                textureCoordinates, null);

        final var instance = new CollapseMesh(mesh, false, false);

        assertTrue(instance.isFixed(0));
        assertFalse(instance.isSeam(0));

        // a closed tetrahedron whose first vertex has a different attribute on each triangle
        final var tetrahedron = new TriangleMesh3D(
                new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0},
                new int[]{0, 2, 1, 4, 1, 3, 5, 3, 2, 1, 2, 3}, null, null, 0,
                new float[]{0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 2, 2}, null);

        assertTrue(new CollapseMesh(tetrahedron, false, false).isFixed(0));
    }

    /**
     * Verifies that the ends of an edge with three triangles are fixed and the edge cannot be collapsed.
     */
    @Test
    void isFixed_whenEdgeIsNonManifold_returnsTrueForItsEnds() {
        final var mesh = new TriangleMesh3D(MeshTestData.sharedEdgeCoordinates(), MeshTestData.sharedEdgeIndices());

        final var instance = new CollapseMesh(mesh, false, false);

        assertTrue(instance.isFixed(0));
        assertTrue(instance.isFixed(1));
        assertFalse(instance.isFixed(2));
        assertEquals(3, instance.edgeTriangleCount(0, 1));
        assertFalse(instance.canCollapse(0, 1));
        assertFalse(instance.canFlip(0, 1));
    }

    /**
     * Verifies that a vertex whose triangles form two fans is fixed.
     */
    @Test
    void isFixed_whenVertexHasTwoFans_returnsTrue() {
        final var coordinates = new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, -1, 0, 0, 0, -1, 0};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2, 0, 3, 4});

        final var instance = new CollapseMesh(mesh, false, false);

        assertTrue(instance.isFixed(0));
        assertFalse(instance.isFixed(1));
        assertEquals(2, instance.valence(0));
        assertArrayEquals(new int[]{1, 2, 3, 4}, instance.neighbors(0));
    }

    /**
     * Verifies that no edge of a tetrahedron can be collapsed.
     */
    @Test
    void canCollapse_whenTetrahedron_returnsFalse() {
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1},
                new int[]{0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3});

        final var instance = new CollapseMesh(mesh, false, false);

        for (var p = 0; p < 4; p++) {
            for (var q = 0; q < 4; q++) {
                assertFalse(instance.canCollapse(p, q));
            }
        }
    }

    /**
     * Verifies that no edge of a single triangle can be collapsed.
     */
    @Test
    void canCollapse_whenSingleTriangle_returnsFalse() {
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0}, new int[]{0, 1, 2});

        final var instance = new CollapseMesh(mesh, false, false);

        assertFalse(instance.canCollapse(0, 1));
        assertFalse(instance.canCollapse(1, 2));
        assertFalse(instance.canCollapse(2, 0));
    }

    /**
     * Verifies that an interior edge joining two boundary vertices cannot be collapsed, while boundary edges can.
     */
    @Test
    void canCollapse_whenInteriorEdgeJoinsBoundaryVertices_returnsFalse() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGrid(1, 1), false, false);

        assertFalse(instance.canCollapse(0, 3));
        assertTrue(instance.canCollapse(0, 1));
    }

    /**
     * Verifies that an edge whose ends have other common neighbors cannot be collapsed.
     */
    @Test
    void canCollapse_whenEndsHaveExtraCommonNeighbor_returnsFalse() {
        // a tetrahedron without its base
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1},
                new int[]{0, 1, 3, 1, 2, 3, 2, 0, 3});

        final var instance = new CollapseMesh(mesh, false, false);

        assertFalse(instance.canCollapse(0, 1));
    }

    /**
     * A triangle joining two parts that it touches at single vertices cannot disappear.
     */
    @Test
    void canCollapse_whenTriangleOnlyHasBoundaryEdges_returnsFalse() {
        final var instance = new CollapseMesh(MeshTestData.linkedQuads(), false, false);

        assertFalse(instance.canCollapse(2, 4));
        assertFalse(instance.canCollapse(4, 8));
        assertFalse(instance.canCollapse(8, 2));
        assertTrue(instance.canCollapse(0, 1));
    }

    /**
     * Verifies that vertices without a common edge cannot be collapsed, while interior edges can.
     */
    @Test
    void canCollapse_whenInteriorEdge_returnsTrueOnlyForAdjacentVertices() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGrid(SIZE, SIZE), false, false);

        assertTrue(instance.canCollapse(SEAM_LOWER, CENTER));
        assertFalse(instance.canCollapse(0, CENTER));
        assertFalse(instance.canCollapse(CENTER, CENTER));
    }

    /**
     * Verifies that a collapse removes the triangles of the edge and moves the remaining vertex.
     */
    @Test
    void collapse_whenInteriorEdge_removesTwoTrianglesAndMovesVertex() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGrid(SIZE, SIZE), false, false);
        final var position = new double[]{0.5, 0.375, 0.0};

        instance.collapse(SEAM_LOWER, CENTER, position, 0.5);

        final var result = new double[3];
        instance.position(SEAM_LOWER, result);
        assertArrayEquals(position, result, ERROR);
        assertEquals(30, instance.liveTriangleCount());
        assertEquals(0, instance.valence(CENTER));
        assertEquals(8, instance.valence(SEAM_LOWER));
        assertEquals(1, instance.version(SEAM_LOWER));
        assertEquals(1, instance.version(CENTER));
        assertEquals(30, countAlive(instance));
        for (var i = 0; i < instance.valence(SEAM_LOWER); i++) {
            final var t = instance.vertexTriangle(SEAM_LOWER, i);
            assertTrue(instance.isAlive(t));
            assertTrue(instance.hasVertex(t, SEAM_LOWER));
        }
        final var mesh = instance.toMesh();
        assertEquals(24, mesh.getNumberOfVertices());
        assertTrue(mesh.isManifold());
        assertEquals(1.0, mesh.getArea(), ERROR);
    }

    /**
     * Verifies that a collapse of an edge with a single triangle keeps the boundary properties.
     */
    @Test
    void collapse_whenBoundaryEdge_inheritsProperties() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGrid(SIZE, SIZE), true, false);
        final var position = new double[3];
        instance.position(1, position);

        // the boundary vertex is fixed, so the interior one moves to it
        instance.collapse(6, 1, position, 1.0);

        assertTrue(instance.isFixed(6));
        assertTrue(instance.isBoundary(6));
        assertTrue(instance.toMesh().isManifold());
    }

    /**
     * Verifies that collapsing a seam edge keeps both sides of the seam joined with their own attributes.
     */
    @Test
    void collapse_whenSeamEdge_keepsBothSidesJoined() {
        final var instance = new CollapseMesh(MeshTestData.seamUnitSquareGrid(SIZE, SIZE), false, false);

        instance.collapse(SEAM_LOWER, CENTER, new double[]{0.5, 0.375, 0.0}, 0.5);

        assertTrue(instance.isSeam(SEAM_LOWER));
        assertFalse(instance.isFixed(SEAM_LOWER));
        assertTrue(instance.isSeamEdge(SEAM_LOWER, CENTER + SIZE + 1));
        assertTrue(instance.isSeamEdge(SEAM_LOWER, SEAM_END));
        assertFalse(instance.isSeamEdge(SEAM_LOWER, CENTER));
        assertFalse(instance.isSeam(CENTER));
        assertSeamGridConsistent(instance.toMesh(), 30);
    }

    /**
     * Verifies that collapsing a seam vertex into a seam end keeps the attributes of the end.
     */
    @Test
    void collapse_whenSeamVertexIntoSeamEnd_keepsAttributesOfTheEnd() {
        final var instance = new CollapseMesh(MeshTestData.seamUnitSquareGrid(SIZE, SIZE), false, false);
        final var position = new double[3];
        instance.position(SEAM_END, position);

        instance.collapse(SEAM_LOWER, SEAM_END, position, 1.0);

        assertTrue(instance.isFixed(SEAM_LOWER));
        assertTrue(instance.isBoundary(SEAM_LOWER));
        assertSeamGridConsistent(instance.toMesh(), 30);
    }

    /**
     * Verifies that collapsing a vertex without seams into a seam vertex gives it the attributes of its side.
     */
    @Test
    void collapse_whenVertexWithoutSeamIntoSeamVertex_takesAttributesOfItsSide() {
        final var instance = new CollapseMesh(MeshTestData.seamUnitSquareGrid(SIZE, SIZE), false, false);
        final var position = new double[3];
        instance.position(CENTER, position);

        instance.collapse(CENTER, LEFT_OF_CENTER, position, 0.0);

        assertTrue(instance.isSeamEdge(CENTER, SEAM_LOWER));
        assertSeamGridConsistent(instance.toMesh(), 30);
    }

    /**
     * Verifies that collapsing a seam vertex into the seam end inside the surface keeps the end fixed.
     */
    @Test
    void collapse_whenSeamEndsInsideTheSurface_mergesBothSides() {
        final var instance = new CollapseMesh(partialSeamGrid(), false, false);
        final var position = new double[3];
        instance.position(SEAM_LOWER, position);

        instance.collapse(SEAM_LOWER, CENTER, position, 0.0);

        assertTrue(instance.isFixed(SEAM_LOWER));
        assertTrue(instance.isSeamEdge(SEAM_LOWER, CENTER + SIZE + 1));
        final var mesh = instance.toMesh();
        assertEquals(24, mesh.getNumberOfVertices());
        assertTrue(mesh.isManifold());
        final var coordinates = mesh.getCoordinates();
        final var textureCoordinates = mesh.getTextureCoordinates();
        for (var i = 0; i < mesh.getNumberOfVertices(); i++) {
            assertEquals((float) coordinates[3 * i], textureCoordinates[2 * i], FLOAT_ERROR);
        }
    }

    /**
     * Verifies that interpolated normals are normalized and other attributes are interpolated.
     */
    @Test
    void collapse_whenAttributes_interpolatesThem() {
        final var grid = MeshTestData.unitSquareGridWithAttributes(SIZE, SIZE);
        final var normals = new double[3 * grid.getNumberOfVertices()];
        for (var i = 0; i < grid.getNumberOfVertices(); i++) {
            normals[3 * i + 2] = 1.0;
        }
        normals[3 * CENTER] = 1.0;
        normals[3 * CENTER + 2] = 0.0;
        grid.setNormals(normals);
        final var instance = new CollapseMesh(grid, false, false);
        // the different normal of the centre does not make a seam, because each vertex has one wedge
        assertFalse(instance.isSeam(CENTER));

        instance.collapse(SEAM_LOWER, CENTER, new double[]{0.5, 0.375, 0.0}, 0.5);

        final var mesh = instance.toMesh();
        final var half = Math.sqrt(0.5);
        assertArrayEquals(new double[]{half, 0.0, half},
                Arrays.copyOfRange(mesh.getNormals(), 3 * SEAM_LOWER, 3 * SEAM_LOWER + 3), ERROR);
        assertEquals(0.375f, mesh.getTextureCoordinates()[2 * SEAM_LOWER + 1], FLOAT_ERROR);
        assertEquals(0.375f, mesh.getColors()[3 * SEAM_LOWER + 1], FLOAT_ERROR);
    }

    /**
     * Verifies that collapsing as much as possible reduces a sphere to a closed and manifold tetrahedron.
     */
    @Test
    void collapse_whenRepeatedOnSphere_endsWithTetrahedron() {
        final var instance = new CollapseMesh(MeshTestData.icosphere(2), false, false);
        final var first = new double[3];
        final var second = new double[3];

        // only the topology matters here, so the geometry of the collapses is not checked
        var changed = true;
        while (changed) {
            changed = false;
            for (var p = 0; p < instance.vertexCount(); p++) {
                for (final var q : instance.neighbors(p)) {
                    if (instance.canCollapse(p, q)) {
                        instance.position(p, first);
                        instance.position(q, second);
                        final var middle = new double[]{(first[0] + second[0]) / 2.0,
                                (first[1] + second[1]) / 2.0, (first[2] + second[2]) / 2.0};
                        instance.collapse(p, q, middle, 0.5);
                        changed = true;
                    }
                }
            }
        }

        final var mesh = instance.toMesh();
        assertEquals(4, mesh.getNumberOfTriangles());
        assertTrue(mesh.isClosed());
        assertTrue(mesh.isManifold());
    }

    /**
     * Verifies that collapsing as much as possible keeps the attributes of both sides of a seam.
     */
    @Test
    void collapse_whenRepeatedOnSeamGrid_keepsSeamConsistent() {
        final var instance = new CollapseMesh(MeshTestData.seamUnitSquareGrid(8, 8), false, false);

        collapseAll(instance);

        final var mesh = instance.toMesh();
        assertTrue(mesh.getNumberOfTriangles() < 32);
        assertTrue(mesh.isManifold());
        final var coordinates = mesh.getCoordinates();
        final var textureCoordinates = mesh.getTextureCoordinates();
        final var indices = mesh.getIndices();
        for (var i = 0; i < indices.length; i += 3) {
            var centroid = 0.0;
            for (var k = 0; k < 3; k++) {
                centroid += coordinates[3 * indices[i + k]] / 3.0;
            }
            final var shift = centroid > 0.5 ? 1.0 : 0.0;
            for (var k = 0; k < 3; k++) {
                final var v = indices[i + k];
                assertEquals(coordinates[3 * v] + shift, textureCoordinates[2 * v], FLOAT_ERROR);
                assertEquals(coordinates[3 * v + 1], textureCoordinates[2 * v + 1], FLOAT_ERROR);
            }
        }
    }

    /**
     * Verifies that an interior edge of a flat grid is flipped, keeping the orientation.
     */
    @Test
    void flip_whenInteriorEdge_joinsOppositeVertices() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGrid(SIZE, SIZE), false, false);
        final var flip = new int[4];
        assertTrue(instance.canFlip(SEAM_LOWER, CENTER));
        instance.flipTriangles(SEAM_LOWER, CENTER, flip);

        instance.flip(SEAM_LOWER, CENTER);

        final var a = flip[2];
        final var b = flip[3];
        assertEquals(0, instance.edgeTriangleCount(SEAM_LOWER, CENTER));
        assertEquals(2, instance.edgeTriangleCount(a, b));
        assertEquals(5, instance.valence(SEAM_LOWER));
        assertEquals(5, instance.valence(CENTER));
        for (final var v : new int[]{SEAM_LOWER, CENTER, a, b}) {
            assertEquals(1, instance.version(v));
        }
        final var mesh = instance.toMesh();
        assertTrue(mesh.isManifold());
        assertEquals(1.0, mesh.getArea(), ERROR);
        final var normals = mesh.getTriangleNormals();
        for (var i = 0; i < mesh.getNumberOfTriangles(); i++) {
            assertEquals(1.0, normals[3 * i + 2], ERROR);
        }
    }

    /**
     * Verifies that boundary edges, seam edges, edges of a tetrahedron and equal ends cannot be flipped.
     */
    @Test
    void canFlip_whenEdgeCannotBeReplaced_returnsFalse() {
        final var seam = new CollapseMesh(MeshTestData.seamUnitSquareGrid(SIZE, SIZE), false, false);
        assertFalse(seam.canFlip(0, 1));
        assertFalse(seam.canFlip(SEAM_LOWER, CENTER));
        assertFalse(seam.canFlip(CENTER, CENTER));

        final var tetrahedron = new CollapseMesh(new TriangleMesh3D(
                new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1},
                new int[]{0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3}), false, false);
        assertFalse(tetrahedron.canFlip(0, 1));

        // both triangles go from vertex 0 to vertex 1, so their orientation is not consistent
        final var inconsistent = new CollapseMesh(new TriangleMesh3D(
                new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, -1, 0}, new int[]{0, 1, 2, 0, 1, 3}), false, false);
        assertFalse(inconsistent.canFlip(0, 1));
    }

    /**
     * Verifies that a triangle soup is joined into a closed surface without fixed vertices.
     */
    @Test
    void toMesh_whenTriangleSoup_joinsTriangles() {
        final var cube = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
        final var shared = cube.getCoordinates();
        final var sharedIndices = cube.getIndices();
        final var coordinates = new double[3 * sharedIndices.length];
        final var indices = new int[sharedIndices.length];
        for (var i = 0; i < indices.length; i++) {
            System.arraycopy(shared, 3 * sharedIndices[i], coordinates, 3 * i, 3);
            indices[i] = i;
        }

        final var instance = new CollapseMesh(new TriangleMesh3D(coordinates, indices), false, false);

        for (var v = 0; v < instance.vertexCount(); v++) {
            assertFalse(instance.isFixed(v));
            assertFalse(instance.isBoundary(v));
        }
        final var mesh = instance.toMesh();
        assertEquals(8, mesh.getNumberOfVertices());
        assertEquals(12, mesh.getNumberOfTriangles());
        assertTrue(mesh.isClosed());
        assertEquals(1.0, mesh.getSignedVolume(), ERROR);
    }

    /**
     * Verifies that without collapses the result is the input without unused vertices and dropped triangles.
     */
    @Test
    void toMesh_whenNoCollapses_returnsCompactedInput() {
        final var coordinates = new double[]{0, 0, 0, 1, 0, 0, 7, 7, 7, 1, 1, 0, 0.1, 1, 0};
        final var normals = new double[]{0, 0, 2, 0, 1, 0, 1, 0, 0, 0.6, 0, 0.8, 0, 0, -1};
        final var colors = new float[20];
        final var textureCoordinates = new float[10];
        final var textureCoordinates2 = new float[10];
        for (var i = 0; i < colors.length; i++) {
            colors[i] = 0.05f * i;
        }
        for (var i = 0; i < textureCoordinates.length; i++) {
            textureCoordinates[i] = 0.1f * i;
            textureCoordinates2[i] = 0.3f * i;
        }
        final var mesh = new TriangleMesh3D(coordinates, new int[]{4, 0, 1, 2, 2, 0, 1, 3, 4}, normals, colors, 4,
                textureCoordinates, textureCoordinates2);

        final var result = new CollapseMesh(mesh, false, false).toMesh();

        final var kept = new int[]{0, 1, 3, 4};
        assertArrayEquals(select(coordinates, kept, 3), result.getCoordinates());
        assertArrayEquals(select(normals, kept, 3), result.getNormals());
        assertArrayEquals(select(colors, kept, 4), result.getColors());
        assertEquals(4, result.getColorComponents());
        assertArrayEquals(select(textureCoordinates, kept, 2), result.getTextureCoordinates());
        assertArrayEquals(select(textureCoordinates2, kept, 2), result.getTextureCoordinates2());
        assertArrayEquals(new int[]{3, 0, 1, 1, 2, 3}, result.getIndices());
    }

    /**
     * Verifies that the corners and normal of a triangle can be computed with a moved vertex.
     */
    @Test
    void normal_whenVertexIsMoved_usesNewPosition() {
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0}, new int[]{0, 1, 2});
        final var instance = new CollapseMesh(mesh, false, false);
        final var normal = new double[3];
        final var corners = new double[9];

        assertEquals(1.0, instance.normal(0, -1, null, normal), ERROR);
        assertArrayEquals(new double[]{0, 0, 1}, normal, ERROR);

        for (var v = 0; v < 3; v++) {
            final var position = new double[3];
            instance.position(v, position);
            assertEquals(1.0, instance.normal(0, v, position, normal), ERROR);
        }

        assertEquals(2.0, instance.normal(0, 2, new double[]{0, 0, 2}, normal), ERROR);
        assertArrayEquals(new double[]{0, -1, 0}, normal, ERROR);
        instance.triangleCoordinates(0, 2, new double[]{0, 0, 2}, corners);
        assertArrayEquals(new double[]{0, 0, 0, 1, 0, 0, 0, 0, 2}, corners);
        assertEquals(2, instance.vertex(0, 2));

        assertEquals(0.0, instance.normal(0, 2, new double[]{2, 0, 0}, normal));
        assertArrayEquals(new double[3], normal);
    }

    /**
     * Verifies that two groups sharing input vertices are separated by a seam with different wedges.
     */
    @Test
    void constructor_whenGroupsShareVertices_createsSeamBetweenThem() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGridWithGroups(SIZE, SIZE), false, false);

        assertEquals(25, instance.vertexCount());
        for (var v = 0; v < instance.vertexCount(); v++) {
            assertEquals(v % (SIZE + 1) == SIZE / 2, instance.isSeam(v));
        }
        assertTrue(instance.isSeamEdge(SEAM_LOWER, CENTER));
        assertFalse(instance.canFlip(SEAM_LOWER, CENTER));
        final var mesh = instance.toMesh();
        assertEquals(30, mesh.getNumberOfVertices());
        assertOneGroupPerVertex(mesh);
    }

    /**
     * Verifies that a vertex where three groups meet is fixed.
     */
    @Test
    void isFixed_whenVertexHasThreeGroups_returnsTrue() {
        final var grid = MeshTestData.unitSquareGrid(SIZE, SIZE);
        final var coordinates = grid.getCoordinates();
        final var indices = grid.getIndices();
        final var groups = new int[grid.getNumberOfTriangles()];
        for (var t = 0; t < groups.length; t++) {
            var x = 0.0;
            var y = 0.0;
            for (var k = 0; k < 3; k++) {
                x += coordinates[3 * indices[3 * t + k]] / 3.0;
                y += coordinates[3 * indices[3 * t + k] + 1] / 3.0;
            }
            if (x > 0.5) {
                groups[t] = y < 0.5 ? 1 : 2;
            }
        }
        grid.setTriangleGroups(groups);

        final var instance = new CollapseMesh(grid, false, false);

        assertTrue(instance.isFixed(CENTER));
        assertFalse(instance.isFixed(SEAM_LOWER));
    }

    /**
     * Verifies that collapses along seams and flips keep every vertex and triangle within its group.
     */
    @Test
    void collapse_whenRepeatedWithGroupsAndFlipped_neverMixesGroups() {
        final var instance = new CollapseMesh(MeshTestData.unitSquareGridWithGroups(8, 8), false, false);

        collapseAll(instance);

        final var collapsed = instance.toMesh();
        assertTrue(collapsed.getNumberOfTriangles() < 32);
        assertOneGroupPerVertex(collapsed);
        final var coordinates = collapsed.getCoordinates();
        final var indices = collapsed.getIndices();
        final var groups = collapsed.getTriangleGroups();
        for (var t = 0; t < groups.length; t++) {
            var x = 0.0;
            for (var k = 0; k < 3; k++) {
                x += coordinates[3 * indices[3 * t + k]] / 3.0;
            }
            assertEquals(x < 0.5 ? 0 : 1, groups[t]);
        }

        // only the topology matters for the flips, so their geometry is not checked
        final var flipped = new CollapseMesh(MeshTestData.unitSquareGridWithGroups(SIZE, SIZE), false, false);
        var count = 0;
        for (var u = 0; u < flipped.vertexCount(); u++) {
            for (final var r : flipped.neighbors(u)) {
                if (flipped.canFlip(u, r)) {
                    flipped.flip(u, r);
                    count++;
                }
            }
        }
        assertTrue(count > 0);
        assertOneGroupPerVertex(flipped.toMesh());
    }

    /**
     * Verifies that extra attributes are interpolated when an edge is collapsed.
     */
    @Test
    void collapse_whenExtraAttributes_interpolatesThem() {
        final var grid = MeshTestData.unitSquareGrid(SIZE, SIZE);
        final var coordinates = grid.getCoordinates();
        final var extra = new float[2 * grid.getNumberOfVertices()];
        for (var i = 0; i < grid.getNumberOfVertices(); i++) {
            extra[2 * i] = (float) coordinates[3 * i + 1];
            extra[2 * i + 1] = (float) (10.0 * coordinates[3 * i + 1]);
        }
        grid.setExtraAttributes(extra, 2);
        final var instance = new CollapseMesh(grid, false, false);

        instance.collapse(SEAM_LOWER, CENTER, new double[]{0.5, 0.3125, 0.0}, 0.25);

        final var mesh = instance.toMesh();
        assertEquals(2, mesh.getExtraAttributeComponents());
        assertEquals(0.3125f, mesh.getExtraAttributes()[2 * SEAM_LOWER], FLOAT_ERROR);
        assertEquals(3.125f, mesh.getExtraAttributes()[2 * SEAM_LOWER + 1], FLOAT_ERROR);
    }

    /**
     * Verifies that vertices with different extra attributes get different wedges.
     */
    @Test
    void constructor_whenExtraAttributesDiffer_keepsDifferentWedges() {
        final var mesh = new TriangleMesh3D(
                new double[]{0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0},
                new int[]{0, 1, 2, 3, 4, 5});
        mesh.setExtraAttributes(new float[]{0, 0, 0, 1, 0, 0}, 1);

        final var result = new CollapseMesh(mesh, false, false).toMesh();

        assertEquals(5, result.getNumberOfVertices());
        assertArrayEquals(new float[]{0, 0, 0, 1, 0}, result.getExtraAttributes());
    }

    /**
     * Verifies that normals within the crease angle are joined into one wedge, and sharper ones are kept.
     */
    @Test
    void constructor_whenCreaseAngle_joinsNormalsWithinItAndKeepsTheRest() {
        final var cube = MeshTestData.withFaceNormals(
                new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices()));

        final var sharp = new CollapseMesh(cube, false, false, Math.PI / 6.0);
        final var smooth = new CollapseMesh(cube, false, false, Math.PI);

        for (var v = 0; v < sharp.vertexCount(); v++) {
            assertTrue(sharp.isFixed(v));
            assertFalse(smooth.isFixed(v));
            assertFalse(smooth.isSeam(v));
        }
        assertEquals(24, sharp.toMesh().getNumberOfVertices());
        assertEquals(8, smooth.toMesh().getNumberOfVertices());
        // the input mesh is not modified
        assertEquals(36, cube.getNumberOfVertices());
    }

    /**
     * Verifies that averaged normals are weighted by the area of the triangles using each vertex.
     */
    @Test
    void constructor_whenCreaseAngleAndDifferentAreas_weightsNormalsByArea() {
        final var mesh = MeshTestData.withFaceNormals(new TriangleMesh3D(
                new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 3}, new int[]{0, 1, 2, 1, 0, 3}));

        final var result = new CollapseMesh(mesh, false, false, Math.PI / 2.0).toMesh();

        assertEquals(4, result.getNumberOfVertices());
        final var length = Math.sqrt(10.0);
        assertArrayEquals(new double[]{0.0, 3.0 / length, 1.0 / length},
                Arrays.copyOfRange(result.getNormals(), 0, 3), ERROR);
    }

    /**
     * Verifies that a crease angle is ignored when the mesh has no normals.
     */
    @Test
    void constructor_whenCreaseAngleWithoutNormals_returnsMeshWithoutNormals() {
        final var result = new CollapseMesh(MeshTestData.unitSquareGrid(1, 1), false, false, Math.PI).toMesh();

        assertNull(result.getNormals());
        assertNull(result.getTriangleGroups());
        assertNull(result.getExtraAttributes());
        assertEquals(4, result.getNumberOfVertices());
    }

    /**
     * Verifies that without collapses every corner keeps its group and extra attributes.
     */
    @Test
    void toMesh_whenNoCollapsesWithGroups_returnsSameGroupsAndExtraAttributes() {
        final var mesh = MeshTestData.unitSquareGridWithGroups(SIZE, SIZE);
        final var extra = new float[3 * mesh.getNumberOfVertices()];
        for (var i = 0; i < extra.length; i++) {
            extra[i] = i;
        }
        mesh.setExtraAttributes(extra, 3);

        final var result = new CollapseMesh(mesh, false, false).toMesh();

        assertArrayEquals(mesh.getTriangleGroups(), result.getTriangleGroups());
        assertEquals(3, result.getExtraAttributeComponents());
        final var indices = mesh.getIndices();
        final var resultIndices = result.getIndices();
        final var resultExtra = result.getExtraAttributes();
        for (var i = 0; i < indices.length; i++) {
            assertArrayEquals(Arrays.copyOfRange(extra, 3 * indices[i], 3 * indices[i] + 3),
                    Arrays.copyOfRange(resultExtra, 3 * resultIndices[i], 3 * resultIndices[i] + 3));
        }
    }

    /**
     * Gets a grid where only the centre is split in two vertices with different texture coordinates.
     *
     * @return the grid.
     */
    private static TriangleMesh3D partialSeamGrid() {
        final var grid = MeshTestData.unitSquareGridWithAttributes(SIZE, SIZE);
        final var vertices = grid.getNumberOfVertices();
        final var coordinates = Arrays.copyOf(grid.getCoordinates(), 3 * (vertices + 1));
        System.arraycopy(coordinates, 3 * CENTER, coordinates, 3 * vertices, 3);
        final var textureCoordinates = Arrays.copyOf(grid.getTextureCoordinates(), 2 * (vertices + 1));
        textureCoordinates[2 * vertices] = 2.0f;
        final var indices = grid.getIndices();
        for (var i = 0; i < indices.length; i += 3) {
            final var right = coordinates[3 * indices[i]] + coordinates[3 * indices[i + 1]]
                    + coordinates[3 * indices[i + 2]] > 1.5;
            for (var k = 0; k < 3; k++) {
                if (right && indices[i + k] == CENTER) {
                    indices[i + k] = vertices;
                }
            }
        }
        return new TriangleMesh3D(coordinates, indices, null, null, 0, textureCoordinates, null);
    }

    /**
     * Collapses edges, following the restrictions of fixed and seam vertices, until none can be collapsed. Vertices
     * only move to fixed vertices or to the middle of the edge, and no triangle is allowed to turn over.
     *
     * @param mesh mesh to be collapsed.
     */
    private static void collapseAll(final CollapseMesh mesh) {
        var changed = true;
        while (changed) {
            changed = false;
            for (var p = 0; p < mesh.vertexCount(); p++) {
                for (final var q : mesh.neighbors(p)) {
                    changed |= tryCollapse(mesh, p, q);
                }
            }
        }
    }

    /**
     * Collapses one edge when allowed.
     *
     * @param mesh mesh.
     * @param p    vertex that remains.
     * @param q    vertex that is removed.
     * @return whether the edge was collapsed.
     */
    private static boolean tryCollapse(final CollapseMesh mesh, final int p, final int q) {
        var fixedP = mesh.isFixed(p);
        var fixedQ = mesh.isFixed(q);
        fixedP |= mesh.isSeam(p) && !mesh.isSeam(q);
        fixedQ |= mesh.isSeam(q) && !mesh.isSeam(p);
        if (fixedP && fixedQ || mesh.isSeam(p) && mesh.isSeam(q) && !mesh.isSeamEdge(p, q)
                || !mesh.canCollapse(p, q)) {
            return false;
        }
        var t = 0.5;
        if (fixedP) {
            t = 0.0;
        } else if (fixedQ) {
            t = 1.0;
        }
        final var first = new double[3];
        final var second = new double[3];
        mesh.position(p, first);
        mesh.position(q, second);
        final var position = new double[3];
        for (var i = 0; i < 3; i++) {
            position[i] = first[i] + t * (second[i] - first[i]);
        }
        if (turns(mesh, p, q, position) || turns(mesh, q, p, position)) {
            return false;
        }
        mesh.collapse(p, q, position, t);
        return true;
    }

    /**
     * Indicates whether moving a vertex turns over or flattens a triangle that survives a collapse.
     *
     * @param mesh     mesh.
     * @param v        moved vertex.
     * @param other    other end of the collapsed edge.
     * @param position new position.
     * @return whether a triangle turns.
     */
    private static boolean turns(final CollapseMesh mesh, final int v, final int other, final double[] position) {
        final var before = new double[3];
        final var after = new double[3];
        for (var i = 0; i < mesh.valence(v); i++) {
            final var t = mesh.vertexTriangle(v, i);
            if (!mesh.hasVertex(t, other)) {
                mesh.normal(t, -1, null, before);
                if (mesh.normal(t, v, position, after) == 0.0
                        || before[0] * after[0] + before[1] * after[1] + before[2] * after[2] <= 0.0) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Checks that a mesh obtained from a seam grid keeps the texture coordinates of both sides of the seam.
     *
     * @param mesh      mesh.
     * @param triangles expected number of triangles.
     */
    private static void assertSeamGridConsistent(final TriangleMesh3D mesh, final int triangles) {
        assertEquals(triangles, mesh.getNumberOfTriangles());
        final var coordinates = mesh.getCoordinates();
        final var textureCoordinates = mesh.getTextureCoordinates();
        final var indices = mesh.getIndices();
        for (var i = 0; i < indices.length; i += 3) {
            var centroid = 0.0;
            for (var k = 0; k < 3; k++) {
                centroid += coordinates[3 * indices[i + k]] / 3.0;
            }
            final var shift = centroid > 0.5 ? 1.0 : 0.0;
            for (var k = 0; k < 3; k++) {
                final var v = indices[i + k];
                assertEquals(coordinates[3 * v] + shift, textureCoordinates[2 * v], FLOAT_ERROR);
                assertEquals(coordinates[3 * v + 1], textureCoordinates[2 * v + 1], FLOAT_ERROR);
            }
        }
        // both sides stay joined, so the surface still covers the square without cracks
        final var joined = new CollapseMesh(mesh, false, false);
        var boundaryLength = 0;
        for (var p = 0; p < joined.vertexCount(); p++) {
            for (final var q : joined.neighbors(p)) {
                if (p < q && joined.edgeTriangleCount(p, q) == 1) {
                    boundaryLength++;
                }
            }
        }
        var boundaryVertices = 0;
        for (var v = 0; v < joined.vertexCount(); v++) {
            if (joined.isBoundary(v)) {
                boundaryVertices++;
            }
        }
        assertEquals(boundaryVertices, boundaryLength);
        assertEquals(1.0, mesh.getArea(), ERROR);
    }

    /**
     * Checks that no vertex is used by triangles of two groups.
     *
     * @param mesh mesh with triangle groups.
     */
    private static void assertOneGroupPerVertex(final TriangleMesh3D mesh) {
        final var indices = mesh.getIndices();
        final var groups = mesh.getTriangleGroups();
        final var vertexGroups = TriangleGroupSplitter.vertexGroups(mesh);
        for (var i = 0; i < indices.length; i++) {
            assertEquals(groups[i / 3], vertexGroups[indices[i]]);
        }
    }

    /**
     * Indicates whether a vertex of the grid is on its border.
     *
     * @param v vertex.
     * @return whether it is on the border.
     */
    private static boolean isOnBorder(final int v) {
        final var column = v % (SIZE + 1);
        final var row = v / (SIZE + 1);
        return column == 0 || column == SIZE || row == 0 || row == SIZE;
    }

    /**
     * Counts the live triangles.
     *
     * @param mesh mesh.
     * @return number of live triangles.
     */
    private static int countAlive(final CollapseMesh mesh) {
        var count = 0;
        for (var t = 0; t < mesh.triangleCount(); t++) {
            if (mesh.isAlive(t)) {
                count++;
            }
        }
        return count;
    }

    /**
     * Selects the values of some vertices.
     *
     * @param values     values of all vertices.
     * @param vertices   selected vertices.
     * @param components number of values per vertex.
     * @return selected values.
     */
    private static double[] select(final double[] values, final int[] vertices, final int components) {
        final var result = new double[vertices.length * components];
        for (var i = 0; i < vertices.length; i++) {
            System.arraycopy(values, vertices[i] * components, result, i * components, components);
        }
        return result;
    }

    /**
     * Selects the values of some vertices.
     *
     * @param values     values of all vertices.
     * @param vertices   selected vertices.
     * @param components number of values per vertex.
     * @return selected values.
     */
    private static float[] select(final float[] values, final int[] vertices, final int components) {
        final var result = new float[vertices.length * components];
        for (var i = 0; i < vertices.length; i++) {
            System.arraycopy(values, vertices[i] * components, result, i * components, components);
        }
        return result;
    }
}
