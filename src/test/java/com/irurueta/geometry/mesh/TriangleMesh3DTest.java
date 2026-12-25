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

import com.irurueta.geometry.Box3D;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.SerializationHelper;
import com.irurueta.geometry.Triangle3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link TriangleMesh3D}.
 */
class TriangleMesh3DTest {

    private static final double ABSOLUTE_ERROR = 1e-12;

    private static final int CUBE_VERTICES = 8;

    private static final int CUBE_TRIANGLES = 12;

    private static final int RGB_COMPONENTS = 3;

    private static final int EXTRA_COMPONENTS = 5;

    /**
     * Tests the constants.
     */
    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(3, TriangleMesh3D.COORDINATES_PER_VERTEX);
        assertEquals(3, TriangleMesh3D.VERTICES_PER_TRIANGLE);
        assertEquals(3, TriangleMesh3D.NORMAL_COMPONENTS);
        assertEquals(2, TriangleMesh3D.TEXTURE_COMPONENTS);
        assertEquals(1, TriangleMesh3D.MIN_COLOR_COMPONENTS);
        assertEquals(4, TriangleMesh3D.MAX_COLOR_COMPONENTS);
        assertEquals(1, TriangleMesh3D.MIN_EXTRA_ATTRIBUTE_COMPONENTS);
    }

    /**
     * Tests the empty constructor.
     */
    @Test
    void constructor_whenNoArguments_createsEmptyMesh() {
        final var mesh = new TriangleMesh3D();

        assertEquals(0, mesh.getNumberOfVertices());
        assertEquals(0, mesh.getNumberOfTriangles());
        assertEquals(0, mesh.getCoordinates().length);
        assertEquals(0, mesh.getIndices().length);
        assertEquals(0, mesh.getColorComponents());
        assertFalse(mesh.areNormalsAvailable());
        assertFalse(mesh.areColorsAvailable());
        assertFalse(mesh.areTextureCoordinatesAvailable());
        assertFalse(mesh.areTextureCoordinates2Available());
    }

    /**
     * Unit cube reports 8 vertices and 12 triangles.
     */
    @Test
    void constructor_whenUnitCube_reports8VerticesAnd12Triangles() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertEquals(CUBE_VERTICES, mesh.getNumberOfVertices());
        assertEquals(CUBE_TRIANGLES, mesh.getNumberOfTriangles());
        assertArrayEquals(MeshTestData.cubeCoordinates(), mesh.getCoordinates());
        assertArrayEquals(MeshTestData.cubeIndices(), mesh.getIndices());
    }

    /**
     * Provided attributes are kept per vertex.
     */
    @Test
    void constructor_whenAttributesProvided_keepsValuesPerVertex() {
        final var normals = new double[CUBE_VERTICES * 3];
        final var colors = new float[CUBE_VERTICES * RGB_COMPONENTS];
        final var tex1 = new float[CUBE_VERTICES * 2];
        final var tex2 = new float[CUBE_VERTICES * 2];
        for (var i = 0; i < normals.length; i++) {
            normals[i] = i * 0.5;
        }
        for (var i = 0; i < colors.length; i++) {
            colors[i] = i / (float) colors.length;
        }
        for (var i = 0; i < tex1.length; i++) {
            tex1[i] = i * 0.25f;
            tex2[i] = i * 0.125f;
        }

        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices(), normals,
                colors, RGB_COMPONENTS, tex1, tex2);

        assertTrue(mesh.areNormalsAvailable());
        assertTrue(mesh.areColorsAvailable());
        assertTrue(mesh.areTextureCoordinatesAvailable());
        assertTrue(mesh.areTextureCoordinates2Available());
        assertArrayEquals(normals, mesh.getNormals());
        assertArrayEquals(colors, mesh.getColors());
        assertEquals(RGB_COMPONENTS, mesh.getColorComponents());
        assertArrayEquals(tex1, mesh.getTextureCoordinates());
        assertArrayEquals(tex2, mesh.getTextureCoordinates2());

        // input arrays are copied
        normals[0] = 100.0;
        colors[0] = 100.0f;
        tex1[0] = 100.0f;
        tex2[0] = 100.0f;
        assertNotEquals(100.0, mesh.getNormals()[0]);
        assertNotEquals(100.0f, mesh.getColors()[0]);
        assertNotEquals(100.0f, mesh.getTextureCoordinates()[0]);
        assertNotEquals(100.0f, mesh.getTextureCoordinates2()[0]);
    }

    /**
     * A mesh without attributes reports them as not available.
     */
    @Test
    void constructor_whenNoAttributes_reportsAttributesNotAvailable() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertFalse(mesh.areNormalsAvailable());
        assertFalse(mesh.areColorsAvailable());
        assertFalse(mesh.areTextureCoordinatesAvailable());
        assertFalse(mesh.areTextureCoordinates2Available());
        assertNull(mesh.getNormals());
        assertNull(mesh.getColors());
        assertNull(mesh.getTextureCoordinates());
        assertNull(mesh.getTextureCoordinates2());
        assertEquals(0, mesh.getColorComponents());
    }

    /**
     * Null coordinates or indices throw.
     */
    @Test
    void constructor_whenCoordinatesOrIndicesAreNull_throwsNullPointerException() {
        final var coordinates = MeshTestData.cubeCoordinates();
        final var indices = MeshTestData.cubeIndices();

        assertThrows(NullPointerException.class, () -> new TriangleMesh3D(null, indices));
        assertThrows(NullPointerException.class, () -> new TriangleMesh3D(coordinates, null));
        assertThrows(NullPointerException.class, () -> new TriangleMesh3D((TriangleMesh3D) null));
    }

    /**
     * Indices length that is not a multiple of 3 throws.
     */
    @Test
    void constructor_whenIndicesLengthIsNotMultipleOf3_throwsIllegalArgumentException() {
        final var coordinates = MeshTestData.cubeCoordinates();
        final var indices = new int[]{0, 1, 2, 3};

        assertThrows(IllegalArgumentException.class, () -> new TriangleMesh3D(coordinates, indices));
    }

    /**
     * Index equal to the number of vertices throws.
     */
    @Test
    void constructor_whenIndexIsNotLowerThanNumberOfVertices_throwsIllegalArgumentException() {
        final var coordinates = MeshTestData.cubeCoordinates();
        final var indices = new int[]{0, 1, CUBE_VERTICES};

        assertThrows(IllegalArgumentException.class, () -> new TriangleMesh3D(coordinates, indices));
    }

    /**
     * Negative index throws.
     */
    @Test
    void constructor_whenIndexIsNegative_throwsIllegalArgumentException() {
        final var coordinates = MeshTestData.cubeCoordinates();
        final var indices = new int[]{0, 1, -1};

        assertThrows(IllegalArgumentException.class, () -> new TriangleMesh3D(coordinates, indices));
    }

    /**
     * Coordinates length that is not a multiple of 3 throws.
     */
    @Test
    void constructor_whenCoordinatesLengthIsNotMultipleOf3_throwsIllegalArgumentException() {
        final var coordinates = new double[7];
        final var indices = new int[0];

        assertThrows(IllegalArgumentException.class, () -> new TriangleMesh3D(coordinates, indices));
    }

    /**
     * Normals with a wrong length throw.
     */
    @Test
    void constructor_whenNormalsLengthDoesNotMatch_throwsIllegalArgumentException() {
        final var coordinates = MeshTestData.cubeCoordinates();
        final var indices = MeshTestData.cubeIndices();
        final var normals = new double[21];

        assertThrows(IllegalArgumentException.class,
                () -> new TriangleMesh3D(coordinates, indices, normals, null, 0, null, null));
    }

    /**
     * Colors with a wrong length or number of components throw.
     */
    @Test
    void constructor_whenColorsAreInvalid_throwsIllegalArgumentException() {
        final var coordinates = MeshTestData.cubeCoordinates();
        final var indices = MeshTestData.cubeIndices();
        final var colors = new float[CUBE_VERTICES * RGB_COMPONENTS];
        final var shortColors = new float[CUBE_VERTICES * RGB_COMPONENTS - 1];

        assertThrows(IllegalArgumentException.class,
                () -> new TriangleMesh3D(coordinates, indices, null, shortColors, RGB_COMPONENTS, null, null));
        assertThrows(IllegalArgumentException.class,
                () -> new TriangleMesh3D(coordinates, indices, null, colors, 0, null, null));
        assertThrows(IllegalArgumentException.class,
                () -> new TriangleMesh3D(coordinates, indices, null, colors, 5, null, null));
    }

    /**
     * Texture coordinates with a wrong length throw.
     */
    @Test
    void constructor_whenTextureCoordinatesLengthDoesNotMatch_throwsIllegalArgumentException() {
        final var coordinates = MeshTestData.cubeCoordinates();
        final var indices = MeshTestData.cubeIndices();
        final var texture = new float[CUBE_VERTICES * 2];
        final var wrong = new float[CUBE_VERTICES];

        assertThrows(IllegalArgumentException.class,
                () -> new TriangleMesh3D(coordinates, indices, null, null, 0, wrong, null));
        assertThrows(IllegalArgumentException.class,
                () -> new TriangleMesh3D(coordinates, indices, null, null, 0, texture, wrong));
    }

    /**
     * Getters return copies.
     */
    @Test
    void getCoordinates_whenModifiedResult_meshIsUnchanged() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        mesh.getCoordinates()[0] = 100.0;
        mesh.getIndices()[0] = 5;

        assertArrayEquals(MeshTestData.cubeCoordinates(), mesh.getCoordinates());
        assertArrayEquals(MeshTestData.cubeIndices(), mesh.getIndices());
    }

    /**
     * Vertices can be read as points.
     */
    @Test
    void getVertex_whenValidIndex_returnsPoint() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        final var point = mesh.getVertex(6);
        assertEquals(1.0, point.getInhomX(), 0.0);
        assertEquals(1.0, point.getInhomY(), 0.0);
        assertEquals(1.0, point.getInhomZ(), 0.0);

        final var result = new InhomogeneousPoint3D();
        mesh.vertex(2, result);
        assertEquals(new InhomogeneousPoint3D(1.0, 1.0, 0.0).getInhomX(), result.getInhomX(), 0.0);
        assertEquals(1.0, result.getInhomY(), 0.0);
        assertEquals(0.0, result.getInhomZ(), 0.0);
    }

    /**
     * Vertex out of range throws.
     */
    @Test
    void getVertex_whenOutOfRange_throwsIllegalArgumentException() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertThrows(IllegalArgumentException.class, () -> mesh.getVertex(-1));
        assertThrows(IllegalArgumentException.class, () -> mesh.getVertex(CUBE_VERTICES));
        assertThrows(IllegalArgumentException.class, () -> mesh.vertex(CUBE_VERTICES, new InhomogeneousPoint3D()));
    }

    /**
     * Vertices can be modified.
     */
    @Test
    void setVertex_whenValidIndex_updatesCoordinates() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        mesh.setVertex(1, 5.0, 6.0, 7.0);
        var point = mesh.getVertex(1);
        assertEquals(5.0, point.getInhomX(), 0.0);
        assertEquals(6.0, point.getInhomY(), 0.0);
        assertEquals(7.0, point.getInhomZ(), 0.0);

        mesh.setVertex(2, new InhomogeneousPoint3D(8.0, 9.0, 10.0));
        point = mesh.getVertex(2);
        assertEquals(8.0, point.getInhomX(), 0.0);
        assertEquals(9.0, point.getInhomY(), 0.0);
        assertEquals(10.0, point.getInhomZ(), 0.0);
    }

    /**
     * Vertex setters with invalid arguments throw and leave the mesh unchanged.
     */
    @Test
    void setVertex_whenOutOfRangeOrNull_throwsAndMeshIsUnchanged() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertThrows(IllegalArgumentException.class, () -> mesh.setVertex(-1, 1.0, 1.0, 1.0));
        assertThrows(IllegalArgumentException.class,
                () -> mesh.setVertex(CUBE_VERTICES, new InhomogeneousPoint3D()));
        assertThrows(NullPointerException.class, () -> mesh.setVertex(0, null));

        assertArrayEquals(MeshTestData.cubeCoordinates(), mesh.getCoordinates());
    }

    /**
     * Triangles can be read and modified.
     */
    @Test
    void setTriangle_whenValidArguments_updatesTriangle() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertArrayEquals(new int[]{0, 2, 1}, mesh.getTriangle(0));
        final var result = new int[3];
        mesh.triangle(1, result);
        assertArrayEquals(new int[]{0, 3, 2}, result);

        mesh.setTriangle(0, 7, 6, 5);

        assertArrayEquals(new int[]{7, 6, 5}, mesh.getTriangle(0));
    }

    /**
     * Invalid triangle arguments throw and leave the mesh unchanged.
     */
    @Test
    void setTriangle_whenInvalidArguments_throwsAndMeshIsUnchanged() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
        final var result = new int[3];

        assertThrows(IllegalArgumentException.class, () -> mesh.getTriangle(-1));
        assertThrows(IllegalArgumentException.class, () -> mesh.getTriangle(CUBE_TRIANGLES));
        assertThrows(IllegalArgumentException.class, () -> mesh.triangle(CUBE_TRIANGLES, result));
        assertThrows(IllegalArgumentException.class, () -> mesh.setTriangle(CUBE_TRIANGLES, 0, 1, 2));
        assertThrows(IllegalArgumentException.class, () -> mesh.setTriangle(0, 7, 6, CUBE_VERTICES));
        assertThrows(IllegalArgumentException.class, () -> mesh.setTriangle(0, -1, 6, 5));

        assertArrayEquals(MeshTestData.cubeIndices(), mesh.getIndices());
    }

    /**
     * Setting a mesh replaces geometry and removes attributes.
     */
    @Test
    void setMesh_whenValidArrays_replacesGeometryAndRemovesAttributes() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices(),
                new double[CUBE_VERTICES * 3], null, 0, null, null);
        final var coordinates = MeshTestData.gridCoordinates(2, 2);
        final var indices = MeshTestData.gridIndices(2, 2);

        mesh.setMesh(coordinates, indices);

        assertEquals(9, mesh.getNumberOfVertices());
        assertEquals(8, mesh.getNumberOfTriangles());
        assertFalse(mesh.areNormalsAvailable());
    }

    /**
     * Setting a mesh with all attributes stores them.
     */
    @Test
    void setMesh_whenFullArguments_replacesEverything() {
        final var mesh = new TriangleMesh3D();
        final var colors = new float[CUBE_VERTICES * 4];
        final var texture = new float[CUBE_VERTICES * 2];

        mesh.setMesh(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices(), new double[CUBE_VERTICES * 3],
                colors, 4, texture, texture);

        assertEquals(CUBE_VERTICES, mesh.getNumberOfVertices());
        assertEquals(4, mesh.getColorComponents());
        assertTrue(mesh.areNormalsAvailable());
        assertTrue(mesh.areColorsAvailable());
        assertTrue(mesh.areTextureCoordinatesAvailable());
        assertTrue(mesh.areTextureCoordinates2Available());
    }

    /**
     * A failed setMesh leaves the mesh unchanged.
     */
    @Test
    void setMesh_whenInvalid_throwsAndMeshIsUnchanged() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
        final var coordinates = new double[6];
        final var indices = new int[]{0, 1, 2};

        assertThrows(IllegalArgumentException.class, () -> mesh.setMesh(coordinates, indices));
        assertThrows(NullPointerException.class, () -> mesh.setMesh(null, indices));
        assertThrows(NullPointerException.class, () -> mesh.setMesh(coordinates, null));

        assertArrayEquals(MeshTestData.cubeCoordinates(), mesh.getCoordinates());
        assertArrayEquals(MeshTestData.cubeIndices(), mesh.getIndices());
    }

    /**
     * Coordinates can be replaced when the number of vertices is kept.
     */
    @Test
    void setCoordinates_whenSameNumberOfVertices_replacesCoordinates() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
        final var coordinates = new double[CUBE_VERTICES * 3];
        coordinates[0] = 4.0;

        mesh.setCoordinates(coordinates);

        assertArrayEquals(coordinates, mesh.getCoordinates());
    }

    /**
     * Coordinates with a different number of vertices are rejected.
     */
    @Test
    void setCoordinates_whenDifferentNumberOfVertices_throwsAndMeshIsUnchanged() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertThrows(IllegalArgumentException.class, () -> mesh.setCoordinates(new double[3]));
        assertThrows(NullPointerException.class, () -> mesh.setCoordinates(null));

        assertArrayEquals(MeshTestData.cubeCoordinates(), mesh.getCoordinates());
    }

    /**
     * Indices can be replaced.
     */
    @Test
    void setIndices_whenValid_replacesIndices() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        mesh.setIndices(new int[]{0, 1, 2});

        assertEquals(1, mesh.getNumberOfTriangles());
        assertArrayEquals(new int[]{0, 1, 2}, mesh.getIndices());
    }

    /**
     * Invalid indices are rejected and the mesh is unchanged.
     */
    @Test
    void setIndices_whenInvalid_throwsAndMeshIsUnchanged() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertThrows(IllegalArgumentException.class, () -> mesh.setIndices(new int[]{0, 1}));
        assertThrows(IllegalArgumentException.class, () -> mesh.setIndices(new int[]{0, 1, CUBE_VERTICES}));
        assertThrows(NullPointerException.class, () -> mesh.setIndices(null));

        assertArrayEquals(MeshTestData.cubeIndices(), mesh.getIndices());
    }

    /**
     * Attributes can be set and removed.
     */
    @Test
    void setAttributes_whenValidOrNull_setsAndRemovesAttributes() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
        final var normals = new double[CUBE_VERTICES * 3];
        final var colors = new float[CUBE_VERTICES * 2];
        final var texture = new float[CUBE_VERTICES * 2];

        mesh.setNormals(normals);
        mesh.setColors(colors, 2);
        mesh.setTextureCoordinates(texture);
        mesh.setTextureCoordinates2(texture);

        assertTrue(mesh.areNormalsAvailable());
        assertTrue(mesh.areColorsAvailable());
        assertEquals(2, mesh.getColorComponents());
        assertTrue(mesh.areTextureCoordinatesAvailable());
        assertTrue(mesh.areTextureCoordinates2Available());

        mesh.setNormals(null);
        mesh.setColors(null, 2);
        mesh.setTextureCoordinates(null);
        mesh.setTextureCoordinates2(null);

        assertFalse(mesh.areNormalsAvailable());
        assertFalse(mesh.areColorsAvailable());
        assertEquals(0, mesh.getColorComponents());
        assertFalse(mesh.areTextureCoordinatesAvailable());
        assertFalse(mesh.areTextureCoordinates2Available());
    }

    /**
     * Invalid attributes are rejected and the mesh is unchanged.
     */
    @Test
    void setAttributes_whenInvalid_throwsAndMeshIsUnchanged() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertThrows(IllegalArgumentException.class, () -> mesh.setNormals(new double[21]));
        assertThrows(IllegalArgumentException.class, () -> mesh.setColors(new float[CUBE_VERTICES], 2));
        assertThrows(IllegalArgumentException.class, () -> mesh.setColors(new float[CUBE_VERTICES * 5], 5));
        assertThrows(IllegalArgumentException.class, () -> mesh.setTextureCoordinates(new float[3]));
        assertThrows(IllegalArgumentException.class, () -> mesh.setTextureCoordinates2(new float[3]));

        assertFalse(mesh.areNormalsAvailable());
        assertFalse(mesh.areColorsAvailable());
        assertEquals(0, mesh.getColorComponents());
        assertFalse(mesh.areTextureCoordinatesAvailable());
        assertFalse(mesh.areTextureCoordinates2Available());
    }

    /**
     * Copy has equal arrays.
     */
    @Test
    void copy_whenCalled_returnsEqualArrays() {
        final var mesh = fullMesh();

        final var copy = mesh.copy();

        assertNotSame(mesh, copy);
        assertSameContent(mesh, copy);
    }

    /**
     * Modifying the copy leaves the original unchanged.
     */
    @Test
    void copy_whenCopyIsModified_originalIsUnchanged() {
        final var mesh = fullMesh();
        final var copy = mesh.copy();

        copy.setVertex(0, 100.0, 100.0, 100.0);
        copy.setTriangle(0, 7, 6, 5);
        copy.setNormals(null);

        assertArrayEquals(MeshTestData.cubeCoordinates(), mesh.getCoordinates());
        assertArrayEquals(MeshTestData.cubeIndices(), mesh.getIndices());
        assertTrue(mesh.areNormalsAvailable());
    }

    /**
     * Copy constructor makes a deep copy.
     */
    @Test
    void constructor_whenCopyConstructor_copiesMesh() {
        final var mesh = fullMesh();

        final var copy = new TriangleMesh3D(mesh);

        assertSameContent(mesh, copy);
        copy.setVertex(0, 100.0, 100.0, 100.0);
        assertEquals(0.0, mesh.getVertex(0).getInhomX(), 0.0);
    }

    /**
     * Copy of an empty mesh without attributes.
     */
    @Test
    void copy_whenEmptyMesh_returnsEmptyMesh() {
        final var copy = new TriangleMesh3D().copy();

        assertEquals(0, copy.getNumberOfVertices());
        assertFalse(copy.areNormalsAvailable());
    }

    /**
     * copyFrom replaces the whole state, including attributes becoming null.
     */
    @Test
    void copyFrom_whenValidMesh_replacesState() {
        final var source = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
        final var destination = fullMesh();

        destination.copyFrom(source);

        assertSameContent(source, destination);
        assertFalse(destination.areNormalsAvailable());
        assertEquals(0, destination.getColorComponents());
    }

    /**
     * copyFrom with null throws.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var mesh = fullMesh();

        assertThrows(NullPointerException.class, () -> mesh.copyFrom(null));
    }

    /**
     * Copying into itself has no effect.
     */
    @Test
    void copyFrom_whenSelf_hasNoEffect() {
        final var mesh = fullMesh();

        mesh.copyFrom(mesh);

        assertSameContent(fullMesh(), mesh);
    }

    /**
     * Copying from a subclass instance throws and leaves destination unmodified.
     */
    @Test
    void copyFrom_whenSubclass_throwsIllegalArgumentException() {
        final var mesh = fullMesh();
        final var subclass = new TriangleMesh3D() {
            private static final long serialVersionUID = 1L;
        };

        assertThrows(IllegalArgumentException.class, () -> mesh.copyFrom(subclass));
        assertThrows(IllegalArgumentException.class, () -> subclass.copyFrom(mesh));
        assertSameContent(fullMesh(), mesh);
    }

    /**
     * copyTo stores a copy into the result.
     */
    @Test
    void copyTo_whenValidMesh_storesCopy() {
        final var mesh = fullMesh();
        final var result = new TriangleMesh3D();

        mesh.copyTo(result);

        assertSameContent(mesh, result);
        assertThrows(NullPointerException.class, () -> mesh.copyTo(null));
    }

    /**
     * Serialization keeps all the data.
     *
     * @throws IOException            if serialization fails.
     * @throws ClassNotFoundException if deserialization fails.
     */
    @Test
    void serialize_whenFullMesh_keepsAllData() throws IOException, ClassNotFoundException {
        final var mesh = fullMesh();

        final var bytes = SerializationHelper.serialize(mesh);
        final TriangleMesh3D deserialized = SerializationHelper.deserialize(bytes);

        assertNotSame(mesh, deserialized);
        assertSameContent(mesh, deserialized);
    }

    /**
     * Area-independent sanity check of the unit cube coordinates (tolerance usage).
     */
    @Test
    void getVertex_whenUnitCubeVertex_hasUnitCoordinates() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        final var point = mesh.getVertex(5);

        assertEquals(1.0, point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, point.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(1.0, point.getInhomZ(), ABSOLUTE_ERROR);
    }

    @Test
    void getArea_whenUnitCube_returns6() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertEquals(6.0, mesh.getArea(), 1e-12);
    }

    @Test
    void getArea_whenDegenerateTriangles_ignoresThem() {
        final var coordinates = new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 2, 0, 0};
        // triangle 0 has area 0.5, triangle 1 is collinear, triangle 2 repeats an index
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2, 0, 1, 3, 0, 0, 1});

        assertEquals(0.5, mesh.getArea(), 1e-12);
    }

    @Test
    void getArea_whenEmptyMesh_returnsZero() {
        assertEquals(0.0, new TriangleMesh3D().getArea(), 0.0);
    }

    @Test
    void getTriangleArea_whenUnitCube_returnsHalf() {
        final var mesh = cube();

        for (var t = 0; t < CUBE_TRIANGLES; t++) {
            assertEquals(0.5, mesh.getTriangleArea(t), ABSOLUTE_ERROR);
        }
    }

    @Test
    void getTriangleArea_whenCollinear_returnsZero() {
        final var coordinates = new double[]{0, 0, 0, 1, 0, 0, 2, 0, 0};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2, 0, 0, 1});

        assertEquals(0.0, mesh.getTriangleArea(0), 0.0);
        assertEquals(0.0, mesh.getTriangleArea(1), 0.0);
    }

    @Test
    void getTriangleArea_whenIndexOutOfRange_throwsIllegalArgumentException() {
        final var mesh = cube();

        assertThrows(IllegalArgumentException.class, () -> mesh.getTriangleArea(-1));
        assertThrows(IllegalArgumentException.class, () -> mesh.getTriangleArea(CUBE_TRIANGLES));
    }

    @Test
    void getSignedVolume_whenUnitCube_returns1() {
        assertEquals(1.0, cube().getSignedVolume(), ABSOLUTE_ERROR);
    }

    @Test
    void getSignedVolume_whenCubeIsInsideOut_returnsMinus1() {
        final var indices = MeshTestData.cubeIndices();
        for (var i = 0; i < indices.length; i += 3) {
            final var tmp = indices[i + 1];
            indices[i + 1] = indices[i + 2];
            indices[i + 2] = tmp;
        }
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), indices);

        assertEquals(-1.0, mesh.getSignedVolume(), ABSOLUTE_ERROR);
    }

    @Test
    void getSignedVolume_whenSmallCubeIsFarFromOrigin_returnsPositiveVolume() {
        final var side = 0.125;
        final var coordinates = MeshTestData.cubeCoordinates();
        final var offset = new double[]{4194304.0, 524288.0, 128.0};
        for (var i = 0; i < coordinates.length; i++) {
            coordinates[i] = offset[i % 3] + side * coordinates[i];
        }
        final var mesh = new TriangleMesh3D(coordinates, MeshTestData.cubeIndices());

        assertEquals(side * side * side, mesh.getSignedVolume(), ABSOLUTE_ERROR);
    }

    @Test
    void getSignedVolume_whenEmpty_returnsZero() {
        assertEquals(0.0, new TriangleMesh3D().getSignedVolume(), 0.0);
    }

    @Test
    void getBoundingBox_whenUnitCube_returnsUnitBox() throws NotAvailableException {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        final var box = mesh.getBoundingBox();

        assertEquals(0.0, box.getLo().getInhomX(), 1e-12);
        assertEquals(0.0, box.getLo().getInhomY(), 1e-12);
        assertEquals(0.0, box.getLo().getInhomZ(), 1e-12);
        assertEquals(1.0, box.getHi().getInhomX(), 1e-12);
        assertEquals(1.0, box.getHi().getInhomY(), 1e-12);
        assertEquals(1.0, box.getHi().getInhomZ(), 1e-12);
    }

    @Test
    void boundingBox_whenVertexNotUsedByTriangle_includesIt() throws NotAvailableException {
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, -5, 7, 9},
                new int[]{0, 1, 2});
        final var box = new Box3D();

        mesh.boundingBox(box);

        assertEquals(-5.0, box.getLo().getInhomX(), 1e-12);
        assertEquals(0.0, box.getLo().getInhomY(), 1e-12);
        assertEquals(0.0, box.getLo().getInhomZ(), 1e-12);
        assertEquals(1.0, box.getHi().getInhomX(), 1e-12);
        assertEquals(7.0, box.getHi().getInhomY(), 1e-12);
        assertEquals(9.0, box.getHi().getInhomZ(), 1e-12);
    }

    @Test
    void getBoundingBox_whenNoVertices_throwsNotAvailableException() {
        final var mesh = new TriangleMesh3D();

        assertThrows(NotAvailableException.class, mesh::getBoundingBox);
    }

    @Test
    void getTriangleNormals_whenUnitCube_returnsFaceNormals() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        final var normals = mesh.getTriangleNormals();

        assertEquals(36, normals.length);
        // faces: bottom, top, front (y = 0), back (y = 1), left (x = 0), right (x = 1)
        final var expected = new double[][]{{0, 0, -1}, {0, 0, 1}, {0, -1, 0}, {0, 1, 0}, {-1, 0, 0}, {1, 0, 0}};
        for (var t = 0; t < 12; t++) {
            assertArrayEquals(expected[t / 2], new double[]{normals[3 * t], normals[3 * t + 1], normals[3 * t + 2]},
                    1e-12);
        }
    }

    @Test
    void triangleNormal_whenZeroAreaTriangle_returnsZeroVector() {
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 2, 0, 0}, new int[]{0, 1, 2});
        final var result = new double[]{5, 5, 5};

        mesh.triangleNormal(0, result);

        assertArrayEquals(new double[]{0, 0, 0}, result, 0.0);
    }

    @Test
    void getTriangleNormals_whenCollinearVerticesHaveRoundingError_returnsZeroVectors() {
        // the products of these coordinates are not exact, so their cross products are tiny but not zero
        final var directions = new double[][]{{8.1, 2.8, 0.2}, {0.1, 0.2, 0.3}, {1.1, -3.3, 7.7}, {1e-7, 3e-7, 7e-7}};
        final var origins = new double[][]{{0, 0, 0}, {1000.1, -2000.2, 3000.3}};
        for (final var d : directions) {
            for (final var o : origins) {
                final var coordinates = new double[9];
                for (var i = 0; i < 3; i++) {
                    coordinates[i] = o[i];
                    coordinates[3 + i] = o[i] + d[i];
                    coordinates[6 + i] = o[i] + 3.0 * d[i];
                }
                final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2});

                assertArrayEquals(new double[3], mesh.getTriangleNormals(), 0.0);
                assertArrayEquals(new double[9], mesh.computeVertexNormals(), 0.0);
                assertEquals(0.0, mesh.getArea(), 0.0);
            }
        }
    }

    @Test
    void getTriangleNormals_whenSmallOrThinTriangle_returnsUnitNormal() {
        // small triangle, small triangle far from the origin, and thin triangle
        final var meshes = List.of(
                new TriangleMesh3D(new double[]{0, 0, 0, 1e-9, 0, 0, 0, 1e-9, 0}, new int[]{0, 1, 2}),
                new TriangleMesh3D(new double[]{1000, 1000, 0, 1000.001, 1000, 0, 1000, 1000.001, 0},
                        new int[]{0, 1, 2}),
                new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 0.5, 1e-9, 0}, new int[]{0, 1, 2}));
        for (final var mesh : meshes) {
            assertArrayEquals(new double[]{0, 0, 1}, mesh.getTriangleNormals(), 1e-12);
            assertTrue(mesh.getArea() > 0.0);
        }
    }

    @Test
    void triangleNormal_whenTriangleOutOfRange_throwsIllegalArgumentException() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
        final var result = new double[3];

        assertThrows(IllegalArgumentException.class, () -> mesh.triangleNormal(-1, result));
        assertThrows(IllegalArgumentException.class, () -> mesh.triangleNormal(12, result));
    }

    @Test
    void computeVertexNormals_whenUnitCube_returnsUnitNormalsPointingOutwards() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        final var normals = mesh.computeVertexNormals();

        assertEquals(24, normals.length);
        final var coordinates = MeshTestData.cubeCoordinates();
        for (var v = 0; v < 8; v++) {
            final var nx = normals[3 * v];
            final var ny = normals[3 * v + 1];
            final var nz = normals[3 * v + 2];
            assertEquals(1.0, Math.sqrt(nx * nx + ny * ny + nz * nz), 1e-12);
            final var dot = nx * (coordinates[3 * v] - 0.5) + ny * (coordinates[3 * v + 1] - 0.5)
                    + nz * (coordinates[3 * v + 2] - 0.5);
            assertTrue(dot > 0.0);
        }
        assertFalse(mesh.areNormalsAvailable());
    }

    @Test
    void computeVertexNormals_whenVertexIsUnused_returnsZeroVectorAndKeepsStoredNormals() {
        final var storedNormals = new double[]{0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1};
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 3, 3, 3}, new int[]{0, 1, 2},
                storedNormals, null, 0, null, null);

        final var normals = mesh.computeVertexNormals();

        assertArrayEquals(new double[]{0, 0, 0}, new double[]{normals[9], normals[10], normals[11]}, 0.0);
        assertArrayEquals(storedNormals, mesh.getNormals(), 0.0);
    }

    @Test
    void fromTriangles_whenUnitCubeAndZeroTolerance_returns8VerticesAnd12Triangles() {
        final var triangles = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices())
                .toTriangles();
        assertEquals(12, triangles.size());

        final var mesh = TriangleMesh3D.fromTriangles(triangles, 0.0);

        assertEquals(8, mesh.getNumberOfVertices());
        assertEquals(12, mesh.getNumberOfTriangles());
        assertEquals(8, TriangleMesh3D.fromTriangles(triangles).getNumberOfVertices());
    }

    @Test
    void toTriangles_whenBuiltFromTriangles_returnsSameVerticesInSameOrder() {
        final var triangles = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices())
                .toTriangles();
        final var mesh = TriangleMesh3D.fromTriangles(triangles);

        final var result = mesh.toTriangles();

        assertEquals(12, result.size());
        for (var t = 0; t < 12; t++) {
            final var expected = triangles.get(t);
            final var actual = result.get(t);
            assertEquals(0.0, expected.getVertex1().distanceTo(actual.getVertex1()), 0.0);
            assertEquals(0.0, expected.getVertex2().distanceTo(actual.getVertex2()), 0.0);
            assertEquals(0.0, expected.getVertex3().distanceTo(actual.getVertex3()), 0.0);
        }
    }

    @Test
    void toTriangles_whenCalled_doesNotShareInstances() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        final var triangles = mesh.toTriangles();

        assertNotSame(triangles.get(0).getVertex1(), triangles.get(1).getVertex1());
        assertNotSame(triangles.get(0).getVertex1(), triangles.get(0).getVertex2());
        triangles.get(0).getVertex1().setInhomogeneousCoordinates(9.0, 9.0, 9.0);
        assertEquals(0.0, mesh.getVertex(0).getInhomX(), 0.0);
    }

    @Test
    void fromTriangles_whenTolerancePositive_mergesCloseVertices() {
        final var triangles = movedCubeTriangles(1e-4);

        final var mesh = TriangleMesh3D.fromTriangles(triangles, 1e-3);

        assertEquals(8, mesh.getNumberOfVertices());
        assertEquals(12, mesh.getNumberOfTriangles());
        // coordinates of the first point are kept
        final var first = triangles.get(0).getVertex1();
        assertEquals(first.getInhomX(), mesh.getVertex(0).getInhomX(), 0.0);
    }

    @Test
    void fromTriangles_whenToleranceIsTooSmall_returnsMoreThan8Vertices() {
        final var triangles = movedCubeTriangles(1e-2);

        final var mesh = TriangleMesh3D.fromTriangles(triangles, 1e-6);

        assertTrue(mesh.getNumberOfVertices() > 8);
        assertEquals(12, mesh.getNumberOfTriangles());
    }

    @Test
    void fromTriangles_whenManyPointsWithinTolerance_mergesThemAll() {
        final var triangles = new ArrayList<Triangle3D>();
        for (var i = 0; i < 30; i++) {
            final var d = i * 1e-6;
            triangles.add(new Triangle3D(new InhomogeneousPoint3D(d, 0.0, 0.0),
                    new InhomogeneousPoint3D(d, 0.0, 0.0), new InhomogeneousPoint3D(d, 0.0, 0.0)));
        }

        final var mesh = TriangleMesh3D.fromTriangles(triangles, 1.0);

        assertEquals(1, mesh.getNumberOfVertices());
        assertEquals(30, mesh.getNumberOfTriangles());
    }

    @Test
    void fromTriangles_whenToleranceIsInvalid_throwsIllegalArgumentException() {
        final var triangles = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices())
                .toTriangles();

        assertThrows(IllegalArgumentException.class, () -> TriangleMesh3D.fromTriangles(triangles, -1.0));
        assertThrows(IllegalArgumentException.class, () -> TriangleMesh3D.fromTriangles(triangles, Double.NaN));
    }

    @Test
    void fromTriangles_whenListIsEmpty_returnsEmptyMesh() {
        final var mesh = TriangleMesh3D.fromTriangles(new ArrayList<>());

        assertEquals(0, mesh.getNumberOfVertices());
        assertEquals(0, mesh.getNumberOfTriangles());
    }

    @Test
    void fromTriangles_whenNegativeAndPositiveZero_mergesThem() {
        final var triangle = new Triangle3D(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(-0.0, -0.0, -0.0), new InhomogeneousPoint3D(1.0, 0.0, 0.0));

        final var mesh = TriangleMesh3D.fromTriangles(List.of(triangle));

        assertEquals(2, mesh.getNumberOfVertices());
        assertArrayEquals(new int[]{0, 0, 1}, mesh.getIndices());
    }

    @Test
    void fromTriangles_whenHomogeneousPoints_usesInhomogeneousCoordinates() {
        final var triangle = new Triangle3D(new HomogeneousPoint3D(2.0, 4.0, 6.0, 2.0),
                new HomogeneousPoint3D(1.0, 2.0, 3.0, 1.0), new HomogeneousPoint3D(0.0, 0.0, 1.0, 1.0));

        final var mesh = TriangleMesh3D.fromTriangles(List.of(triangle));

        assertEquals(2, mesh.getNumberOfVertices());
        assertArrayEquals(new double[]{1.0, 2.0, 3.0, 0.0, 0.0, 1.0}, mesh.getCoordinates(), 1e-12);
        assertArrayEquals(new int[]{0, 0, 1}, mesh.getIndices());
    }

    @Test
    void fromTriangles_whenTrianglesCollapse_keepsThem() {
        final var triangle = new Triangle3D(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(0.001, 0.0, 0.0), new InhomogeneousPoint3D(0.0, 0.001, 0.0));

        final var mesh = TriangleMesh3D.fromTriangles(List.of(triangle), 0.1);

        assertEquals(1, mesh.getNumberOfTriangles());
        assertEquals(1, mesh.getNumberOfVertices());
        assertArrayEquals(new int[]{0, 0, 0}, mesh.getIndices());
    }

    /**
     * Tests the edge count of the unit cube (AC1).
     */
    @Test
    void getNumberOfEdges_whenUnitCube_returns18() {
        final var mesh = cube();

        assertEquals(18, mesh.getNumberOfEdges());
        assertEquals(36, mesh.getEdges().length);
    }

    /**
     * Tests the queries of the unit cube (AC5).
     */
    @Test
    void isManifold_whenUnitCube_returnsTrue() {
        final var mesh = cube();

        assertTrue(mesh.isManifold());
        assertTrue(mesh.isClosed());
        assertEquals(0, mesh.getNumberOfBoundaryEdges());
        assertEquals(0, mesh.getBoundaryEdges().length);
        assertEquals(1, mesh.getNumberOfConnectedComponents());
        assertArrayEquals(new int[CUBE_TRIANGLES], mesh.getTriangleComponents());
    }

    /**
     * Tests the number of triangles around every vertex of the unit cube.
     */
    @Test
    void getVertexTriangles_whenUnitCube_returnsBetween3And6() {
        final var mesh = cube();

        for (var vertex = 0; vertex < CUBE_VERTICES; vertex++) {
            final var count = mesh.getVertexTriangles(vertex).length;
            assertTrue(count >= 3 && count <= 6);
        }
        assertEquals(6, mesh.getVertexTriangles(0).length);
        assertEquals(6, mesh.getVertexTriangles(6).length);
        assertArrayEquals(new int[]{0, 1, 4, 5, 8, 9}, mesh.getVertexTriangles(0));
    }

    /**
     * Tests the neighbours of a vertex.
     */
    @Test
    void getVertexNeighbors_whenUnitCube_returnsSortedNeighbors() {
        assertArrayEquals(new int[]{0, 1, 4, 6}, cube().getVertexNeighbors(5));
    }

    /**
     * Tests the triangles of an edge, in any vertex order.
     */
    @Test
    void getEdgeTriangles_whenEdgeExists_returnsItsTriangles() {
        final var mesh = cube();

        assertArrayEquals(new int[]{0, 1}, mesh.getEdgeTriangles(0, 2));
        assertArrayEquals(new int[]{0, 1}, mesh.getEdgeTriangles(2, 0));
    }

    /**
     * Tests that vertices without an edge give an empty array.
     */
    @Test
    void getEdgeTriangles_whenVerticesAreNotJoined_returnsEmptyArray() {
        assertEquals(0, cube().getEdgeTriangles(1, 3).length);
    }

    /**
     * Tests a flat grid of 2x2 quads.
     */
    @Test
    void getBoundaryEdges_whenGrid_returns8Edges() {
        final var mesh = new TriangleMesh3D(MeshTestData.gridCoordinates(2, 2), MeshTestData.gridIndices(2, 2));

        assertEquals(9, mesh.getNumberOfVertices());
        assertEquals(8, mesh.getNumberOfTriangles());
        assertEquals(16, mesh.getNumberOfEdges());
        assertEquals(8, mesh.getNumberOfBoundaryEdges());
        assertEquals(16, mesh.getBoundaryEdges().length);
        assertTrue(mesh.isManifold());
        assertFalse(mesh.isClosed());
    }

    /**
     * Tests two separated cubes.
     */
    @Test
    void getNumberOfConnectedComponents_whenTwoCubes_returns2() {
        final var mesh = new TriangleMesh3D(MeshTestData.twoCubesCoordinates(), MeshTestData.twoCubesIndices());

        assertEquals(2, mesh.getNumberOfConnectedComponents());
        assertEquals(36, mesh.getNumberOfEdges());
    }

    /**
     * Tests three triangles sharing an edge.
     */
    @Test
    void isManifold_whenThreeTrianglesShareEdge_returnsFalse() {
        final var mesh = new TriangleMesh3D(MeshTestData.sharedEdgeCoordinates(), MeshTestData.sharedEdgeIndices());

        assertFalse(mesh.isManifold());
        assertArrayEquals(new int[]{0, 1, 2}, mesh.getEdgeTriangles(0, 1));
        assertEquals(6, mesh.getNumberOfBoundaryEdges());
    }

    /**
     * Tests the adjacency of a grid with 200 000 triangles (AC8).
     */
    @Test
    @Timeout(5)
    void getNumberOfEdges_whenGridHas200000Triangles_buildsAdjacencyWithinTimeout() {
        final var mesh = new TriangleMesh3D(MeshTestData.gridCoordinates(400, 250),
                MeshTestData.gridIndices(400, 250));

        assertEquals(200_000, mesh.getNumberOfTriangles());
        assertEquals(300_650, mesh.getNumberOfEdges());
        assertEquals(1_300, mesh.getNumberOfBoundaryEdges());
    }

    /**
     * Tests that adjacency is built lazily.
     */
    @Test
    void isAdjacencyAvailable_whenQueried_isBuiltLazily() {
        final var mesh = cube();

        assertFalse(mesh.isAdjacencyAvailable());
        mesh.getNumberOfEdges();
        assertTrue(mesh.isAdjacencyAvailable());
    }

    /**
     * Tests that coordinate and attribute changes keep the cache.
     */
    @Test
    void isAdjacencyAvailable_whenCoordinatesOrAttributesChange_staysAvailable() {
        final var mesh = fullMesh();
        mesh.getNumberOfEdges();

        mesh.setVertex(0, 5.0, 5.0, 5.0);
        mesh.setCoordinates(MeshTestData.cubeCoordinates());
        mesh.setNormals(null);
        mesh.setColors(null, 0);
        mesh.setTextureCoordinates(null);
        mesh.setTextureCoordinates2(null);

        assertTrue(mesh.isAdjacencyAvailable());
    }

    /**
     * Tests that changing a triangle drops the cache and results are updated.
     */
    @Test
    void setTriangle_whenAdjacencyIsCached_dropsCache() {
        final var mesh = cube();
        mesh.getNumberOfEdges();

        mesh.setTriangle(0, 0, 0, 1);

        assertFalse(mesh.isAdjacencyAvailable());
        assertFalse(mesh.isClosed());
    }

    /**
     * Tests that changing the indices drops the cache and results are updated.
     */
    @Test
    void setIndices_whenAdjacencyIsCached_dropsCacheAndUpdatesResults() {
        final var mesh = cube();
        assertTrue(mesh.isClosed());

        mesh.setIndices(Arrays.copyOf(MeshTestData.cubeIndices(), 3 * (CUBE_TRIANGLES - 1)));

        assertFalse(mesh.isAdjacencyAvailable());
        assertEquals(3, mesh.getNumberOfBoundaryEdges());
        assertFalse(mesh.isClosed());
    }

    /**
     * Tests that replacing the mesh drops the cache.
     */
    @Test
    void setMesh_whenAdjacencyIsCached_dropsCache() {
        final var mesh = cube();
        mesh.getNumberOfEdges();

        mesh.setMesh(MeshTestData.gridCoordinates(2, 2), MeshTestData.gridIndices(2, 2));

        assertFalse(mesh.isAdjacencyAvailable());
        assertEquals(16, mesh.getNumberOfEdges());
    }

    /**
     * Tests that a copy has an equal and independent cache.
     */
    @Test
    void copy_whenAdjacencyIsCached_keepsEqualAndIndependentCache() {
        final var mesh = cube();
        mesh.getNumberOfEdges();

        final var copy = mesh.copy();
        final var constructed = new TriangleMesh3D(mesh);
        final var target = new TriangleMesh3D();
        mesh.copyTo(target);

        for (final var other : List.of(copy, constructed, target)) {
            assertTrue(other.isAdjacencyAvailable());
            assertArrayEquals(mesh.getEdges(), other.getEdges());
            assertEquals(mesh.isManifold(), other.isManifold());
        }

        copy.setTriangle(0, 0, 0, 1);

        assertFalse(copy.isAdjacencyAvailable());
        assertTrue(mesh.isAdjacencyAvailable());
        assertTrue(constructed.isAdjacencyAvailable());
        assertEquals(18, mesh.getNumberOfEdges());
    }

    /**
     * Tests that copying a mesh without a cache leaves the destination without one.
     */
    @Test
    void copyFrom_whenSourceHasNoAdjacency_destinationHasNoAdjacency() {
        final var target = cube();
        target.getNumberOfEdges();

        target.copyFrom(fullMesh());

        assertFalse(target.isAdjacencyAvailable());
    }

    /**
     * Tests that copying a mesh onto itself keeps its cache.
     */
    @Test
    void copyFrom_whenSelfCopyAndAdjacencyCached_keepsCache() {
        final var mesh = cube();
        mesh.getNumberOfEdges();

        mesh.copyFrom(mesh);

        assertTrue(mesh.isAdjacencyAvailable());
        assertEquals(18, mesh.getNumberOfEdges());
    }

    /**
     * Tests that serialization keeps the cache and the answers.
     */
    @Test
    void serialization_whenAdjacencyIsCached_keepsAnswers() throws IOException, ClassNotFoundException {
        final var mesh = cube();
        mesh.getNumberOfEdges();

        final var bytes = SerializationHelper.serialize(mesh);
        final TriangleMesh3D deserialized = SerializationHelper.deserialize(bytes);

        assertTrue(deserialized.isAdjacencyAvailable());
        assertArrayEquals(mesh.getEdges(), deserialized.getEdges());
        assertTrue(deserialized.isClosed());
        assertEquals(1, deserialized.getNumberOfConnectedComponents());
    }

    /**
     * Tests that vertices out of range are rejected.
     */
    @Test
    void getVertexTriangles_whenVertexIsOutOfRange_throwsIllegalArgumentException() {
        final var mesh = cube();

        assertThrows(IllegalArgumentException.class, () -> mesh.getVertexTriangles(-1));
        assertThrows(IllegalArgumentException.class, () -> mesh.getVertexTriangles(CUBE_VERTICES));
        assertThrows(IllegalArgumentException.class, () -> mesh.getVertexNeighbors(CUBE_VERTICES));
        assertThrows(IllegalArgumentException.class, () -> mesh.getEdgeTriangles(0, CUBE_VERTICES));
        assertThrows(IllegalArgumentException.class, () -> mesh.getEdgeTriangles(-1, 0));
    }

    /**
     * Tests the adjacency of an empty mesh.
     */
    @Test
    void getNumberOfEdges_whenMeshIsEmpty_returnsZero() {
        final var mesh = new TriangleMesh3D();

        assertEquals(0, mesh.getNumberOfEdges());
        assertTrue(mesh.isManifold());
        assertFalse(mesh.isClosed());
        assertEquals(0, mesh.getNumberOfConnectedComponents());
    }

    /**
     * A new mesh has neither triangle groups nor extra attributes.
     */
    @Test
    void constructor_whenNoGroupsNorExtraAttributes_reportsThemNotAvailable() {
        final var mesh = cube();

        assertNoGroupsNorExtraAttributes(mesh);
    }

    /**
     * Triangle groups are stored and returned as copies, and accept any value.
     */
    @Test
    void setTriangleGroups_whenValid_storesAndReturnsCopies() {
        final var mesh = cube();
        final var groups = groups();

        mesh.setTriangleGroups(groups);
        groups[0] = 100;
        mesh.getTriangleGroups()[1] = 100;

        assertTrue(mesh.areTriangleGroupsAvailable());
        assertArrayEquals(groups(), mesh.getTriangleGroups());
    }

    /**
     * Null removes the triangle groups.
     */
    @Test
    void setTriangleGroups_whenNull_removesGroups() {
        final var mesh = meshWithGroupsAndExtraAttributes();

        mesh.setTriangleGroups(null);

        assertFalse(mesh.areTriangleGroupsAvailable());
        assertNull(mesh.getTriangleGroups());
    }

    /**
     * A wrong number of triangle groups is rejected.
     */
    @Test
    void setTriangleGroups_whenLengthDoesNotMatch_throwsAndMeshIsUnchanged() {
        final var mesh = meshWithGroupsAndExtraAttributes();

        assertThrows(IllegalArgumentException.class,
                () -> mesh.setTriangleGroups(new int[CUBE_TRIANGLES - 1]));
        assertThrows(IllegalArgumentException.class,
                () -> mesh.setTriangleGroups(new int[CUBE_TRIANGLES + 1]));

        assertArrayEquals(groups(), mesh.getTriangleGroups());
    }

    /**
     * Extra attributes are stored and returned as copies.
     */
    @Test
    void setExtraAttributes_whenValid_storesAndReturnsCopies() {
        final var mesh = cube();
        final var extra = extraAttributes();

        mesh.setExtraAttributes(extra, EXTRA_COMPONENTS);
        extra[0] = 100.0f;
        mesh.getExtraAttributes()[1] = 100.0f;

        assertTrue(mesh.areExtraAttributesAvailable());
        assertEquals(EXTRA_COMPONENTS, mesh.getExtraAttributeComponents());
        assertArrayEquals(extraAttributes(), mesh.getExtraAttributes());
    }

    /**
     * Null removes the extra attributes, ignoring the number of components.
     */
    @Test
    void setExtraAttributes_whenNull_removesAttributesAndIgnoresComponents() {
        final var mesh = meshWithGroupsAndExtraAttributes();

        mesh.setExtraAttributes(null, -1);

        assertFalse(mesh.areExtraAttributesAvailable());
        assertNull(mesh.getExtraAttributes());
        assertEquals(0, mesh.getExtraAttributeComponents());
    }

    /**
     * Invalid lengths and numbers of components are rejected, including a product which overflows an int.
     */
    @Test
    void setExtraAttributes_whenInvalid_throwsAndMeshIsUnchanged() {
        final var mesh = meshWithGroupsAndExtraAttributes();
        final var valid = extraAttributes();

        assertThrows(IllegalArgumentException.class, () -> mesh.setExtraAttributes(valid, 0));
        assertThrows(IllegalArgumentException.class, () -> mesh.setExtraAttributes(valid, -1));
        assertThrows(IllegalArgumentException.class, () -> mesh.setExtraAttributes(new float[0], 0));
        assertThrows(IllegalArgumentException.class,
                () -> mesh.setExtraAttributes(new float[CUBE_VERTICES - 1], 1));
        assertThrows(IllegalArgumentException.class,
                () -> mesh.setExtraAttributes(new float[CUBE_VERTICES + 1], 1));
        // 8 * 2^29 is zero when computed as an int
        assertThrows(IllegalArgumentException.class,
                () -> mesh.setExtraAttributes(new float[0], 1 << 29));

        assertEquals(EXTRA_COMPONENTS, mesh.getExtraAttributeComponents());
        assertArrayEquals(valid, mesh.getExtraAttributes());
    }

    /**
     * Indices with the same number of triangles keep the groups.
     */
    @Test
    void setIndices_whenSameNumberOfTrianglesAndGroupsSet_keepsGroups() {
        final var mesh = meshWithGroupsAndExtraAttributes();
        final var indices = new int[CUBE_TRIANGLES * 3];

        mesh.setIndices(indices);

        assertArrayEquals(indices, mesh.getIndices());
        assertArrayEquals(groups(), mesh.getTriangleGroups());
        assertArrayEquals(extraAttributes(), mesh.getExtraAttributes());
    }

    /**
     * Indices with another number of triangles are rejected while groups are set, and accepted once removed.
     */
    @Test
    void setIndices_whenOtherNumberOfTrianglesAndGroupsSet_throwsAndMeshIsUnchanged() {
        final var mesh = meshWithGroupsAndExtraAttributes();
        final var indices = new int[]{0, 1, 2};

        assertThrows(IllegalArgumentException.class, () -> mesh.setIndices(indices));

        assertArrayEquals(MeshTestData.cubeIndices(), mesh.getIndices());
        assertArrayEquals(groups(), mesh.getTriangleGroups());

        mesh.setTriangleGroups(null);
        mesh.setIndices(indices);

        assertArrayEquals(indices, mesh.getIndices());
    }

    /**
     * Both overloads of setMesh remove groups and extra attributes.
     */
    @Test
    void setMesh_whenGroupsAndExtraAttributesSet_removesThem() {
        final var mesh1 = meshWithGroupsAndExtraAttributes();
        final var mesh2 = meshWithGroupsAndExtraAttributes();

        mesh1.setMesh(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
        mesh2.setMesh(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices(), null, null, 0, null, null);

        assertNoGroupsNorExtraAttributes(mesh1);
        assertNoGroupsNorExtraAttributes(mesh2);
    }

    /**
     * Copies keep groups and extra attributes, and are independent of the original.
     */
    @Test
    void copy_whenGroupsAndExtraAttributesSet_keepsIndependentCopies() {
        final var mesh = meshWithGroupsAndExtraAttributes();
        final var copyFromResult = new TriangleMesh3D();
        final var copyToResult = new TriangleMesh3D();

        final var copy = mesh.copy();
        copyFromResult.copyFrom(mesh);
        mesh.copyTo(copyToResult);
        mesh.setTriangleGroups(new int[CUBE_TRIANGLES]);
        mesh.setExtraAttributes(new float[CUBE_VERTICES], 1);

        for (final var result : new TriangleMesh3D[]{copy, copyFromResult, copyToResult}) {
            assertArrayEquals(groups(), result.getTriangleGroups());
            assertArrayEquals(extraAttributes(), result.getExtraAttributes());
            assertEquals(EXTRA_COMPONENTS, result.getExtraAttributeComponents());
        }
    }

    /**
     * copyFrom removes groups and extra attributes that the source does not have.
     */
    @Test
    void copyFrom_whenSourceHasNoGroupsNorExtraAttributes_removesThem() {
        final var mesh = meshWithGroupsAndExtraAttributes();

        mesh.copyFrom(cube());

        assertNoGroupsNorExtraAttributes(mesh);
    }

    /**
     * Serialization keeps groups and extra attributes.
     *
     * @throws IOException            if serialization fails.
     * @throws ClassNotFoundException if deserialization fails.
     */
    @Test
    void serialize_whenGroupsAndExtraAttributesSet_keepsThem() throws IOException, ClassNotFoundException {
        final var mesh = meshWithGroupsAndExtraAttributes();

        final var bytes = SerializationHelper.serialize(mesh);
        final TriangleMesh3D deserialized = SerializationHelper.deserialize(bytes);

        assertArrayEquals(groups(), deserialized.getTriangleGroups());
        assertArrayEquals(extraAttributes(), deserialized.getExtraAttributes());
        assertEquals(EXTRA_COMPONENTS, deserialized.getExtraAttributeComponents());
    }

    /**
     * Setting or removing groups and extra attributes keeps the cached adjacency.
     */
    @Test
    void isAdjacencyAvailable_whenGroupsOrExtraAttributesChange_staysAvailable() {
        final var mesh = cube();
        mesh.getNumberOfEdges();

        mesh.setTriangleGroups(groups());
        mesh.setExtraAttributes(extraAttributes(), EXTRA_COMPONENTS);
        assertTrue(mesh.isAdjacencyAvailable());

        mesh.setTriangleGroups(null);
        mesh.setExtraAttributes(null, 0);
        assertTrue(mesh.isAdjacencyAvailable());
    }

    private static TriangleMesh3D cube() {
        return new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
    }

    private static List<Triangle3D> movedCubeTriangles(final double shift) {
        final var triangles = new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices())
                .toTriangles();
        final var result = new ArrayList<Triangle3D>();
        var counter = 0;
        for (final var triangle : triangles) {
            final var points = new Point3D[]{triangle.getVertex1(), triangle.getVertex2(), triangle.getVertex3()};
            for (final var point : points) {
                // every point is moved a different amount lower than the shift
                counter++;
                final var delta = shift * counter / 100.0;
                point.setInhomogeneousCoordinates(point.getInhomX() + delta, point.getInhomY(), point.getInhomZ());
            }
            result.add(new Triangle3D(points[0], points[1], points[2]));
        }
        return result;
    }

    private static TriangleMesh3D fullMesh() {
        final var normals = new double[CUBE_VERTICES * 3];
        final var colors = new float[CUBE_VERTICES * RGB_COMPONENTS];
        final var tex1 = new float[CUBE_VERTICES * 2];
        final var tex2 = new float[CUBE_VERTICES * 2];
        for (var i = 0; i < normals.length; i++) {
            normals[i] = i;
        }
        for (var i = 0; i < colors.length; i++) {
            colors[i] = i * 0.01f;
        }
        for (var i = 0; i < tex1.length; i++) {
            tex1[i] = i * 0.1f;
            tex2[i] = i * 0.2f;
        }
        return new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices(), normals, colors,
                RGB_COMPONENTS, tex1, tex2);
    }

    private static int[] groups() {
        final var result = new int[CUBE_TRIANGLES];
        for (var i = 0; i < result.length; i++) {
            result[i] = i / 2 - 1;
        }
        result[CUBE_TRIANGLES - 1] = Integer.MIN_VALUE;
        return result;
    }

    private static float[] extraAttributes() {
        final var result = new float[CUBE_VERTICES * EXTRA_COMPONENTS];
        for (var i = 0; i < result.length; i++) {
            result[i] = i * 0.5f;
        }
        return result;
    }

    private static TriangleMesh3D meshWithGroupsAndExtraAttributes() {
        final var mesh = cube();
        mesh.setTriangleGroups(groups());
        mesh.setExtraAttributes(extraAttributes(), EXTRA_COMPONENTS);
        return mesh;
    }

    private static void assertNoGroupsNorExtraAttributes(final TriangleMesh3D mesh) {
        assertFalse(mesh.areTriangleGroupsAvailable());
        assertNull(mesh.getTriangleGroups());
        assertFalse(mesh.areExtraAttributesAvailable());
        assertNull(mesh.getExtraAttributes());
        assertEquals(0, mesh.getExtraAttributeComponents());
    }

    private static void assertSameContent(final TriangleMesh3D expected, final TriangleMesh3D actual) {
        assertArrayEquals(expected.getCoordinates(), actual.getCoordinates());
        assertArrayEquals(expected.getIndices(), actual.getIndices());
        assertArrayEquals(expected.getNormals(), actual.getNormals());
        assertArrayEquals(expected.getColors(), actual.getColors());
        assertEquals(expected.getColorComponents(), actual.getColorComponents());
        assertArrayEquals(expected.getTextureCoordinates(), actual.getTextureCoordinates());
        assertArrayEquals(expected.getTextureCoordinates2(), actual.getTextureCoordinates2());
    }
}
