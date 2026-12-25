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
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.KDTree3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Triangle3D;

import java.io.Serializable;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Objects;

/**
 * Indexed triangle mesh stored in primitive arrays.
 * <p>
 * Vertices are stored once, as three consecutive values ({@code x, y, z}) in {@code coordinates}, and every triangle
 * references three vertices by index in {@code indices} (three consecutive values per triangle, in winding order).
 * Optionally, each vertex can have normals (three values), colors (one to four components, by convention between 0 and
 * 1, which is not validated), up to two sets of texture coordinates (two values each) and any number of extra
 * attribute components, whose meaning is up to the caller. Each triangle can optionally belong to a group, identified
 * by any {@code int} value.
 * <p>
 * The mesh never hands out its internal arrays: arrays given to constructors and setters are copied, and getters
 * return copies. Setters validate their input and leave the mesh unchanged when an {@link IllegalArgumentException}
 * is thrown. Degenerate triangles (repeated indices or zero area) are accepted.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/meshes.html">Meshes</a>.
 */
public class TriangleMesh3D implements Serializable, Copyable<TriangleMesh3D> {

    /**
     * Number of coordinates stored for each vertex.
     */
    public static final int COORDINATES_PER_VERTEX = 3;

    /**
     * Number of vertices of each triangle.
     */
    public static final int VERTICES_PER_TRIANGLE = 3;

    /**
     * Number of components of each vertex normal.
     */
    public static final int NORMAL_COMPONENTS = 3;

    /**
     * Number of components of each vertex texture coordinate.
     */
    public static final int TEXTURE_COMPONENTS = 2;

    /**
     * Minimum number of color components of each vertex.
     */
    public static final int MIN_COLOR_COMPONENTS = 1;

    /**
     * Maximum number of color components of each vertex.
     */
    public static final int MAX_COLOR_COMPONENTS = 4;

    /**
     * Minimum number of extra attribute components of each vertex.
     */
    public static final int MIN_EXTRA_ATTRIBUTE_COMPONENTS = 1;

    /**
     * Serial version UID.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Initial number of neighbours requested to the k-d tree when merging vertices.
     */
    private static final int INITIAL_NEIGHBORS = 16;

    /**
     * Relative rounding error below which a cross product cannot be told apart from zero. Rounding the coordinates of
     * the three vertices, their differences and the products adds up to less than 8 units in the last place.
     */
    private static final double COLLINEAR_TOLERANCE = 8.0 * Math.ulp(1.0);

    /**
     * Index of the x coordinate within a vertex.
     */
    private static final int X = 0;

    /**
     * Index of the y coordinate within a vertex.
     */
    private static final int Y = 1;

    /**
     * Index of the z coordinate within a vertex.
     */
    private static final int Z = 2;

    /**
     * Coordinates ({@code x, y, z}) of each vertex.
     */
    private double[] coordinates;

    /**
     * Vertex indices of each triangle (three per triangle).
     */
    private int[] indices;

    /**
     * Normals of each vertex (three per vertex), or {@code null} when not available.
     */
    private double[] normals;

    /**
     * Colors of each vertex ({@code colorComponents} per vertex), or {@code null} when not available.
     */
    private float[] colors;

    /**
     * Number of color components per vertex (0 when there are no colors).
     */
    private int colorComponents;

    /**
     * First set of texture coordinates (two per vertex), or {@code null} when not available.
     */
    private float[] textureCoordinates;

    /**
     * Second set of texture coordinates (two per vertex), or {@code null} when not available.
     */
    private float[] textureCoordinates2;

    /**
     * Group of each triangle (one per triangle), or {@code null} when not available.
     */
    private int[] triangleGroups;

    /**
     * Extra attributes of each vertex ({@code extraAttributeComponents} per vertex), or {@code null} when not
     * available.
     */
    private float[] extraAttributes;

    /**
     * Number of extra attribute components per vertex (0 when there are no extra attributes).
     */
    private int extraAttributeComponents;

    /**
     * Cached adjacency information, or {@code null} when it has not been computed yet or the triangle indices have
     * changed since. It is serialized and copied along with the mesh.
     */
    private TriangleMeshAdjacency adjacency;

    /**
     * Constructor. Creates an empty mesh (no vertices and no triangles).
     */
    public TriangleMesh3D() {
        coordinates = new double[0];
        indices = new int[0];
    }

    /**
     * Constructor. Creates a mesh without attributes.
     *
     * @param coordinates coordinates ({@code x, y, z}) of each vertex. It is copied.
     * @param indices     vertex indices of each triangle (three per triangle). It is copied.
     * @throws NullPointerException     if any of the arrays is {@code null}.
     * @throws IllegalArgumentException if any length is invalid or an index is out of range.
     */
    public TriangleMesh3D(final double[] coordinates, final int[] indices) {
        this(coordinates, indices, null, null, 0, null, null);
    }

    /**
     * Constructor. Creates a mesh with optional attributes.
     *
     * @param coordinates         coordinates ({@code x, y, z}) of each vertex. It is copied.
     * @param indices             vertex indices of each triangle (three per triangle). It is copied.
     * @param normals             normals of each vertex (three per vertex), or {@code null} when absent. It is copied.
     * @param colors              colors of each vertex, or {@code null} when absent. It is copied.
     * @param colorComponents     number of color components per vertex (1 to 4). Ignored when colors are
     *                            {@code null}.
     * @param textureCoordinates  first set of texture coordinates (two per vertex), or {@code null} when absent. It
     *                            is copied.
     * @param textureCoordinates2 second set of texture coordinates (two per vertex), or {@code null} when absent.
     *                            It is copied.
     * @throws NullPointerException     if coordinates or indices are {@code null}.
     * @throws IllegalArgumentException if any length is invalid or an index is out of range.
     */
    public TriangleMesh3D(final double[] coordinates, final int[] indices, final double[] normals,
                          final float[] colors, final int colorComponents, final float[] textureCoordinates,
                          final float[] textureCoordinates2) {
        assign(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2);
    }

    /**
     * Copy constructor. Creates a deep copy of provided mesh.
     *
     * @param other mesh to be copied.
     * @throws NullPointerException if provided mesh is {@code null}.
     */
    public TriangleMesh3D(final TriangleMesh3D other) {
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with copies of all the arrays.
     */
    @Override
    public TriangleMesh3D copy() {
        return new TriangleMesh3D(this);
    }

    /**
     * Replaces the whole state of this instance with deep copies of the arrays of provided instance.
     * Arrays previously held by this instance are replaced, not modified.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if provided instance is {@code null}.
     * @throws IllegalArgumentException if provided instance is not of the same concrete class as this instance (this
     *                                  instance is left unmodified).
     */
    @Override
    public void copyFrom(final TriangleMesh3D other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        // the cache is copied before being invalidated, so that copying an instance onto itself keeps it
        final var adjacencyCopy = other.adjacency != null ? new TriangleMeshAdjacency(other.adjacency) : null;
        coordinates = other.coordinates.clone();
        indices = other.indices.clone();
        normals = cloneOrNull(other.normals);
        colors = cloneOrNull(other.colors);
        colorComponents = other.colorComponents;
        textureCoordinates = cloneOrNull(other.textureCoordinates);
        textureCoordinates2 = cloneOrNull(other.textureCoordinates2);
        triangleGroups = cloneOrNull(other.triangleGroups);
        extraAttributes = cloneOrNull(other.extraAttributes);
        extraAttributeComponents = other.extraAttributeComponents;
        invalidateAdjacency();
        adjacency = adjacencyCopy;
    }

    /**
     * Copies the state of this instance into provided instance.
     *
     * @param result instance where the copy is stored.
     * @throws NullPointerException     if provided instance is {@code null}.
     * @throws IllegalArgumentException if provided instance is not of the same concrete class as this instance
     *                                  (provided instance is left unmodified).
     */
    @Override
    public void copyTo(final TriangleMesh3D result) {
        result.copyFrom(this);
    }

    /**
     * Gets number of vertices.
     *
     * @return number of vertices.
     */
    public int getNumberOfVertices() {
        return coordinates.length / COORDINATES_PER_VERTEX;
    }

    /**
     * Gets number of triangles.
     *
     * @return number of triangles.
     */
    public int getNumberOfTriangles() {
        return indices.length / VERTICES_PER_TRIANGLE;
    }

    /**
     * Gets a copy of the vertex coordinates.
     *
     * @return copy of the coordinates ({@code x, y, z} per vertex).
     */
    public double[] getCoordinates() {
        return coordinates.clone();
    }

    /**
     * Gets a copy of the triangle indices.
     *
     * @return copy of the indices (three per triangle).
     */
    public int[] getIndices() {
        return indices.clone();
    }

    /**
     * Gets a copy of the vertex normals.
     *
     * @return copy of the normals (three per vertex) or {@code null} when not available.
     */
    public double[] getNormals() {
        return cloneOrNull(normals);
    }

    /**
     * Gets a copy of the vertex colors.
     *
     * @return copy of the colors ({@link #getColorComponents()} per vertex) or {@code null} when not available.
     */
    public float[] getColors() {
        return cloneOrNull(colors);
    }

    /**
     * Gets number of color components per vertex.
     *
     * @return number of color components, or 0 when colors are not available.
     */
    public int getColorComponents() {
        return colorComponents;
    }

    /**
     * Gets a copy of the first set of texture coordinates.
     *
     * @return copy of the texture coordinates (two per vertex) or {@code null} when not available.
     */
    public float[] getTextureCoordinates() {
        return cloneOrNull(textureCoordinates);
    }

    /**
     * Gets a copy of the second set of texture coordinates.
     *
     * @return copy of the texture coordinates (two per vertex) or {@code null} when not available.
     */
    public float[] getTextureCoordinates2() {
        return cloneOrNull(textureCoordinates2);
    }

    /**
     * Indicates whether vertex normals are available.
     *
     * @return {@code true} if normals are available, {@code false} otherwise.
     */
    public boolean areNormalsAvailable() {
        return normals != null;
    }

    /**
     * Indicates whether vertex colors are available.
     *
     * @return {@code true} if colors are available, {@code false} otherwise.
     */
    public boolean areColorsAvailable() {
        return colors != null;
    }

    /**
     * Indicates whether the first set of texture coordinates is available.
     *
     * @return {@code true} if available, {@code false} otherwise.
     */
    public boolean areTextureCoordinatesAvailable() {
        return textureCoordinates != null;
    }

    /**
     * Indicates whether the second set of texture coordinates is available.
     *
     * @return {@code true} if available, {@code false} otherwise.
     */
    public boolean areTextureCoordinates2Available() {
        return textureCoordinates2 != null;
    }

    /**
     * Gets a copy of the triangle groups.
     *
     * @return copy of the groups (one per triangle) or {@code null} when not available.
     */
    public int[] getTriangleGroups() {
        return cloneOrNull(triangleGroups);
    }

    /**
     * Indicates whether triangle groups are available.
     *
     * @return {@code true} if groups are available, {@code false} otherwise.
     */
    public boolean areTriangleGroupsAvailable() {
        return triangleGroups != null;
    }

    /**
     * Replaces the triangle groups.
     *
     * @param triangleGroups new group of each triangle, or {@code null} to remove them. Any value is valid. It is
     *                       copied.
     * @throws IllegalArgumentException if the length differs from the number of triangles (the mesh is left
     *                                  unchanged).
     */
    public void setTriangleGroups(final int[] triangleGroups) {
        if (triangleGroups != null && triangleGroups.length != getNumberOfTriangles()) {
            throw new IllegalArgumentException("Triangle groups length must match number of triangles");
        }
        this.triangleGroups = cloneOrNull(triangleGroups);
    }

    /**
     * Gets a copy of the extra vertex attributes.
     *
     * @return copy of the extra attributes ({@link #getExtraAttributeComponents()} per vertex) or {@code null} when
     * not available.
     */
    public float[] getExtraAttributes() {
        return cloneOrNull(extraAttributes);
    }

    /**
     * Gets number of extra attribute components per vertex.
     *
     * @return number of extra attribute components, or 0 when extra attributes are not available.
     */
    public int getExtraAttributeComponents() {
        return extraAttributeComponents;
    }

    /**
     * Indicates whether extra vertex attributes are available.
     *
     * @return {@code true} if extra attributes are available, {@code false} otherwise.
     */
    public boolean areExtraAttributesAvailable() {
        return extraAttributes != null;
    }

    /**
     * Replaces the extra vertex attributes.
     *
     * @param extraAttributes new extra attributes ({@code components} per vertex), or {@code null} to remove them. It
     *                        is copied.
     * @param components      number of extra attribute components per vertex (at least 1). Ignored when extra
     *                        attributes are {@code null}.
     * @throws IllegalArgumentException if the length or the number of components is invalid (the mesh is left
     *                                  unchanged).
     */
    public void setExtraAttributes(final float[] extraAttributes, final int components) {
        if (extraAttributes != null) {
            if (components < MIN_EXTRA_ATTRIBUTE_COMPONENTS) {
                throw new IllegalArgumentException("Extra attribute components must be at least 1");
            }
            // computed as long so that a large number of components cannot overflow
            if (extraAttributes.length != (long) components * getNumberOfVertices()) {
                throw new IllegalArgumentException(
                        "Extra attributes length must match components times number of vertices");
            }
        }
        this.extraAttributes = cloneOrNull(extraAttributes);
        this.extraAttributeComponents = extraAttributes != null ? components : 0;
    }

    /**
     * Gets a vertex as a new point.
     *
     * @param vertex index of the vertex.
     * @return a new point with the coordinates of the vertex.
     * @throws IllegalArgumentException if the vertex index is out of range.
     */
    public Point3D getVertex(final int vertex) {
        final var result = new InhomogeneousPoint3D();
        vertex(vertex, result);
        return result;
    }

    /**
     * Gets a vertex and stores it into provided point.
     *
     * @param vertex index of the vertex.
     * @param result point where the coordinates of the vertex are stored.
     * @throws IllegalArgumentException if the vertex index is out of range.
     * @throws NullPointerException     if result is {@code null}.
     */
    public void vertex(final int vertex, final Point3D result) {
        checkVertex(vertex);
        final var offset = vertex * COORDINATES_PER_VERTEX;
        result.setInhomogeneousCoordinates(coordinates[offset + X], coordinates[offset + Y],
                coordinates[offset + Z]);
    }

    /**
     * Sets the coordinates of a vertex.
     *
     * @param vertex index of the vertex.
     * @param x      x coordinate.
     * @param y      y coordinate.
     * @param z      z coordinate.
     * @throws IllegalArgumentException if the vertex index is out of range.
     */
    public void setVertex(final int vertex, final double x, final double y, final double z) {
        checkVertex(vertex);
        final var offset = vertex * COORDINATES_PER_VERTEX;
        coordinates[offset + X] = x;
        coordinates[offset + Y] = y;
        coordinates[offset + Z] = z;
    }

    /**
     * Sets the coordinates of a vertex.
     *
     * @param vertex index of the vertex.
     * @param point  point containing the new coordinates.
     * @throws IllegalArgumentException if the vertex index is out of range.
     * @throws NullPointerException     if the point is {@code null}.
     */
    public void setVertex(final int vertex, final Point3D point) {
        checkVertex(vertex);
        setVertex(vertex, point.getInhomX(), point.getInhomY(), point.getInhomZ());
    }

    /**
     * Gets the vertex indices of a triangle and stores them into provided array.
     *
     * @param triangle index of the triangle.
     * @param result   array of at least length 3 where the indices are stored.
     * @throws IllegalArgumentException if the triangle index is out of range.
     * @throws NullPointerException     if result is {@code null}.
     */
    public void triangle(final int triangle, final int[] result) {
        checkTriangle(triangle);
        System.arraycopy(indices, triangle * VERTICES_PER_TRIANGLE, result, 0, VERTICES_PER_TRIANGLE);
    }

    /**
     * Gets the vertex indices of a triangle.
     *
     * @param triangle index of the triangle.
     * @return a new array with the three vertex indices.
     * @throws IllegalArgumentException if the triangle index is out of range.
     */
    public int[] getTriangle(final int triangle) {
        final var result = new int[VERTICES_PER_TRIANGLE];
        triangle(triangle, result);
        return result;
    }

    /**
     * Sets the vertex indices of a triangle.
     *
     * @param triangle index of the triangle.
     * @param vertex1  index of the 1st vertex.
     * @param vertex2  index of the 2nd vertex.
     * @param vertex3  index of the 3rd vertex.
     * @throws IllegalArgumentException if the triangle index or any vertex index is out of range (the mesh is left
     *                                  unchanged).
     */
    public void setTriangle(final int triangle, final int vertex1, final int vertex2, final int vertex3) {
        checkTriangle(triangle);
        checkVertex(vertex1);
        checkVertex(vertex2);
        checkVertex(vertex3);
        final var offset = triangle * VERTICES_PER_TRIANGLE;
        indices[offset] = vertex1;
        indices[offset + 1] = vertex2;
        indices[offset + 2] = vertex3;
        invalidateAdjacency();
    }

    /**
     * Replaces the geometry of this mesh and removes all attributes, triangle groups and extra attributes included.
     *
     * @param coordinates coordinates ({@code x, y, z}) of each vertex. It is copied.
     * @param indices     vertex indices of each triangle (three per triangle). It is copied.
     * @throws NullPointerException     if any of the arrays is {@code null}.
     * @throws IllegalArgumentException if any length is invalid or an index is out of range (the mesh is left
     *                                  unchanged).
     */
    public void setMesh(final double[] coordinates, final int[] indices) {
        setMesh(coordinates, indices, null, null, 0, null, null);
    }

    /**
     * Replaces the whole content of this mesh. Triangle groups and extra attributes are removed.
     *
     * @param coordinates         coordinates ({@code x, y, z}) of each vertex. It is copied.
     * @param indices             vertex indices of each triangle (three per triangle). It is copied.
     * @param normals             normals of each vertex, or {@code null} when absent. It is copied.
     * @param colors              colors of each vertex, or {@code null} when absent. It is copied.
     * @param colorComponents     number of color components per vertex (1 to 4). Ignored when colors are
     *                            {@code null}.
     * @param textureCoordinates  first set of texture coordinates, or {@code null} when absent. It is copied.
     * @param textureCoordinates2 second set of texture coordinates, or {@code null} when absent. It is copied.
     * @throws NullPointerException     if coordinates or indices are {@code null}.
     * @throws IllegalArgumentException if any length is invalid or an index is out of range (the mesh is left
     *                                  unchanged).
     */
    public void setMesh(final double[] coordinates, final int[] indices, final double[] normals,
                        final float[] colors, final int colorComponents, final float[] textureCoordinates,
                        final float[] textureCoordinates2) {
        assign(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2);
    }

    /**
     * Replaces the vertex coordinates keeping the same number of vertices.
     *
     * @param coordinates new coordinates. It is copied.
     * @throws NullPointerException     if coordinates are {@code null}.
     * @throws IllegalArgumentException if the number of vertices differs from the current one (the mesh is left
     *                                  unchanged).
     */
    public void setCoordinates(final double[] coordinates) {
        Objects.requireNonNull(coordinates);
        if (coordinates.length != this.coordinates.length) {
            throw new IllegalArgumentException("Number of vertices cannot change");
        }
        this.coordinates = coordinates.clone();
    }

    /**
     * Replaces the triangle indices. Triangle groups, when available, are kept, so the number of triangles cannot
     * change while they are set.
     *
     * @param indices new indices (three per triangle). It is copied.
     * @throws NullPointerException     if indices are {@code null}.
     * @throws IllegalArgumentException if the length is invalid, an index is out of range, or triangle groups are
     *                                  available and the number of triangles differs from the current one (the mesh
     *                                  is left unchanged).
     */
    public void setIndices(final int[] indices) {
        Objects.requireNonNull(indices);
        validate(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2);
        if (triangleGroups != null && indices.length != this.indices.length) {
            throw new IllegalArgumentException("Number of triangles cannot change while triangle groups are set");
        }
        this.indices = indices.clone();
        invalidateAdjacency();
    }

    /**
     * Replaces the vertex normals.
     *
     * @param normals new normals (three per vertex) or {@code null} to remove them. It is copied.
     * @throws IllegalArgumentException if the length is invalid (the mesh is left unchanged).
     */
    public void setNormals(final double[] normals) {
        validate(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2);
        this.normals = cloneOrNull(normals);
    }

    /**
     * Replaces the vertex colors.
     *
     * @param colors          new colors or {@code null} to remove them. It is copied.
     * @param colorComponents number of color components per vertex (1 to 4). Ignored when colors are {@code null}.
     * @throws IllegalArgumentException if the length or the number of components is invalid (the mesh is left
     *                                  unchanged).
     */
    public void setColors(final float[] colors, final int colorComponents) {
        validate(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2);
        this.colors = cloneOrNull(colors);
        this.colorComponents = colors != null ? colorComponents : 0;
    }

    /**
     * Replaces the first set of texture coordinates.
     *
     * @param textureCoordinates new texture coordinates (two per vertex) or {@code null} to remove them. It is
     *                           copied.
     * @throws IllegalArgumentException if the length is invalid (the mesh is left unchanged).
     */
    public void setTextureCoordinates(final float[] textureCoordinates) {
        validate(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2);
        this.textureCoordinates = cloneOrNull(textureCoordinates);
    }

    /**
     * Replaces the second set of texture coordinates.
     *
     * @param textureCoordinates2 new texture coordinates (two per vertex) or {@code null} to remove them. It is
     *                            copied.
     * @throws IllegalArgumentException if the length is invalid (the mesh is left unchanged).
     */
    public void setTextureCoordinates2(final float[] textureCoordinates2) {
        validate(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2);
        this.textureCoordinates2 = cloneOrNull(textureCoordinates2);
    }

    /**
     * Builds a mesh from a list of triangles, merging vertices with exactly the same coordinates ({@code -0.0} and
     * {@code 0.0} are the same value).
     *
     * @param triangles triangles to convert. Their order and winding are kept.
     * @return a new mesh with one triangle per input triangle.
     * @throws NullPointerException if triangles is {@code null}.
     * @see #fromTriangles(List, double)
     */
    public static TriangleMesh3D fromTriangles(final List<Triangle3D> triangles) {
        return fromTriangles(triangles, 0.0);
    }

    /**
     * Builds a mesh from a list of triangles, merging vertices closer than a tolerance.
     * <p>
     * The merge is greedy: points are visited in input order and every later point within the tolerance of a kept
     * vertex takes its index. The kept coordinates are those of the first point (they are not averaged). Triangles
     * that collapse (because their vertices are merged) are kept, so the mesh always has as many triangles as the
     * input list.
     *
     * @param triangles triangles to convert. Their order and winding are kept.
     * @param tolerance maximum distance between points to be merged. Zero merges only equal points.
     * @return a new mesh with one triangle per input triangle.
     * @throws NullPointerException     if triangles is {@code null}.
     * @throws IllegalArgumentException if tolerance is negative or NaN.
     */
    public static TriangleMesh3D fromTriangles(final List<Triangle3D> triangles, final double tolerance) {
        if (Double.isNaN(tolerance) || tolerance < 0.0) {
            throw new IllegalArgumentException("Tolerance must be positive or zero");
        }
        final var numPoints = triangles.size() * VERTICES_PER_TRIANGLE;
        if (numPoints == 0) {
            return new TriangleMesh3D();
        }

        final var raw = new double[numPoints * COORDINATES_PER_VERTEX];
        var pos = 0;
        for (final var triangle : triangles) {
            for (final var point : new Point3D[]{triangle.getVertex1(), triangle.getVertex2(),
                    triangle.getVertex3()}) {
                raw[pos++] = point.getInhomX();
                raw[pos++] = point.getInhomY();
                raw[pos++] = point.getInhomZ();
            }
        }

        final var map = new int[numPoints];
        final var unique = new double[raw.length];
        final int numVertices;
        if (tolerance == 0.0) {
            numVertices = mergeExact(raw, map, unique);
        } else {
            numVertices = mergeWithTolerance(raw, tolerance, map, unique);
        }
        return new TriangleMesh3D(Arrays.copyOf(unique, numVertices * COORDINATES_PER_VERTEX), map);
    }

    /**
     * Converts this mesh into a list of triangles. Each triangle has three new points (no point is shared between
     * triangles). Vertex attributes are not converted.
     *
     * @return list with one triangle per mesh triangle, in order.
     */
    public List<Triangle3D> toTriangles() {
        final var numTriangles = getNumberOfTriangles();
        final var result = new ArrayList<Triangle3D>(numTriangles);
        for (var t = 0; t < numTriangles; t++) {
            final var offset = t * VERTICES_PER_TRIANGLE;
            result.add(new Triangle3D(getVertex(indices[offset]), getVertex(indices[offset + 1]),
                    getVertex(indices[offset + 2])));
        }
        return result;
    }

    /**
     * Computes the surface area of the mesh, that is, the sum of the areas of its triangles. Degenerate triangles
     * add nothing. It is computed from the arrays on every call.
     *
     * @return surface area.
     */
    public double getArea() {
        final var cross = new double[NORMAL_COMPONENTS];
        var area = 0.0;
        final var numTriangles = getNumberOfTriangles();
        for (var t = 0; t < numTriangles; t++) {
            cross(t, cross);
            area += 0.5 * norm(cross[X], cross[Y], cross[Z]);
        }
        return area;
    }

    /**
     * Computes the area of one triangle. Degenerate triangles (repeated indices or collinear vertices) have zero area.
     *
     * @param triangle index of the triangle.
     * @return area of the triangle.
     * @throws IllegalArgumentException if the triangle index is out of range.
     */
    public double getTriangleArea(final int triangle) {
        checkTriangle(triangle);
        final var cross = new double[NORMAL_COMPONENTS];
        cross(triangle, cross);
        return 0.5 * norm(cross[X], cross[Y], cross[Z]);
    }

    /**
     * Computes the signed volume enclosed by the mesh, that is, the sum over all triangles of
     * {@code a · (b × c) / 6}, where {@code a}, {@code b} and {@code c} are the triangle vertices. The result is
     * positive when the mesh is closed and its triangles point outwards, and negative when they point inwards.
     * The value is meaningless for open meshes. Triangles with repeated indices add zero. It is computed from the
     * arrays on every call.
     * <p>
     * Vertices are taken relative to the first vertex of the first triangle, which does not change the volume of a
     * closed mesh and keeps the result accurate when the mesh is far from the origin compared with its size.
     *
     * @return signed volume of the mesh.
     */
    public double getSignedVolume() {
        final var numTriangles = getNumberOfTriangles();
        if (numTriangles == 0) {
            return 0.0;
        }
        final var reference = indices[0] * COORDINATES_PER_VERTEX;
        final var refX = coordinates[reference + X];
        final var refY = coordinates[reference + Y];
        final var refZ = coordinates[reference + Z];
        var sum = 0.0;
        for (var t = 0; t < numTriangles; t++) {
            final var offset = t * VERTICES_PER_TRIANGLE;
            final var a = indices[offset] * COORDINATES_PER_VERTEX;
            final var b = indices[offset + 1] * COORDINATES_PER_VERTEX;
            final var c = indices[offset + 2] * COORDINATES_PER_VERTEX;
            sum += tripleProduct(coordinates, a, b, c, refX, refY, refZ);
        }
        return sum / 6.0;
    }

    /**
     * Gets the axis aligned bounding box of all the vertices, whether they are used by a triangle or not.
     *
     * @return a new bounding box.
     * @throws NotAvailableException if the mesh has no vertices.
     */
    public Box3D getBoundingBox() throws NotAvailableException {
        final var result = new Box3D();
        boundingBox(result);
        return result;
    }

    /**
     * Computes the axis aligned bounding box of all the vertices and stores it into provided box.
     *
     * @param result box where the result is stored.
     * @throws NotAvailableException if the mesh has no vertices.
     * @throws NullPointerException  if result is {@code null}.
     */
    public void boundingBox(final Box3D result) throws NotAvailableException {
        final var numVertices = getNumberOfVertices();
        if (numVertices == 0) {
            throw new NotAvailableException("Mesh has no vertices");
        }
        var minX = coordinates[X];
        var minY = coordinates[Y];
        var minZ = coordinates[Z];
        var maxX = minX;
        var maxY = minY;
        var maxZ = minZ;
        for (var v = 1; v < numVertices; v++) {
            final var offset = v * COORDINATES_PER_VERTEX;
            minX = Math.min(minX, coordinates[offset + X]);
            minY = Math.min(minY, coordinates[offset + Y]);
            minZ = Math.min(minZ, coordinates[offset + Z]);
            maxX = Math.max(maxX, coordinates[offset + X]);
            maxY = Math.max(maxY, coordinates[offset + Y]);
            maxZ = Math.max(maxZ, coordinates[offset + Z]);
        }
        result.setBounds(minX, minY, minZ, maxX, maxY, maxZ);
    }

    /**
     * Computes the unit normal of every triangle, as {@code (b - a) x (c - a)} normalized. Degenerate triangles
     * (vertices collinear up to the rounding error of their coordinates) get the zero vector.
     *
     * @return normals, three values per triangle.
     */
    public double[] getTriangleNormals() {
        final var numTriangles = getNumberOfTriangles();
        final var result = new double[numTriangles * NORMAL_COMPONENTS];
        final var normal = new double[NORMAL_COMPONENTS];
        for (var t = 0; t < numTriangles; t++) {
            triangleNormal(t, normal);
            System.arraycopy(normal, 0, result, t * NORMAL_COMPONENTS, NORMAL_COMPONENTS);
        }
        return result;
    }

    /**
     * Computes the unit normal of a triangle, as {@code (b - a) x (c - a)} normalized. Degenerate triangles
     * (vertices collinear up to the rounding error of their coordinates) get the zero vector.
     *
     * @param triangle index of the triangle.
     * @param result   array of at least 3 elements where the normal is stored.
     * @throws IllegalArgumentException if the triangle index is out of range.
     * @throws NullPointerException     if result is {@code null}.
     */
    public void triangleNormal(final int triangle, final double[] result) {
        checkTriangle(triangle);
        cross(triangle, result);
        final var norm = norm(result[X], result[Y], result[Z]);
        if (norm > 0.0) {
            result[X] /= norm;
            result[Y] /= norm;
            result[Z] /= norm;
        } else {
            result[X] = 0.0;
            result[Y] = 0.0;
            result[Z] = 0.0;
        }
    }

    /**
     * Computes smooth vertex normals by adding, for every triangle, its normal weighted by its area to its three
     * vertices and normalizing the result. Vertices that no triangle contributes to get the zero vector. The
     * normals stored in this mesh are not modified.
     *
     * @return normals, three values per vertex.
     */
    public double[] computeVertexNormals() {
        final var result = new double[coordinates.length];
        final var cross = new double[NORMAL_COMPONENTS];
        final var numTriangles = getNumberOfTriangles();
        for (var t = 0; t < numTriangles; t++) {
            cross(t, cross);
            for (var k = 0; k < VERTICES_PER_TRIANGLE; k++) {
                final var offset = indices[t * VERTICES_PER_TRIANGLE + k] * NORMAL_COMPONENTS;
                result[offset + X] += cross[X];
                result[offset + Y] += cross[Y];
                result[offset + Z] += cross[Z];
            }
        }
        final var numVertices = getNumberOfVertices();
        for (var v = 0; v < numVertices; v++) {
            final var offset = v * NORMAL_COMPONENTS;
            final var norm = norm(result[offset + X], result[offset + Y], result[offset + Z]);
            if (norm > 0.0) {
                result[offset + X] /= norm;
                result[offset + Y] /= norm;
                result[offset + Z] /= norm;
            } else {
                result[offset + X] = 0.0;
                result[offset + Y] = 0.0;
                result[offset + Z] = 0.0;
            }
        }
        return result;
    }

    /**
     * Indicates whether adjacency information is currently cached.
     * It is built lazily by the first adjacency query and discarded when triangle indices change
     * ({@link #setMesh(double[], int[])}, {@link #setIndices(int[])} and
     * {@link #setTriangle(int, int, int, int)}). Changing coordinates or attributes keeps it.
     *
     * @return true if adjacency information is cached, false otherwise.
     */
    public boolean isAdjacencyAvailable() {
        return adjacency != null;
    }

    /**
     * Gets the number of edges.
     * An edge is an unordered pair of vertices that are consecutive in at least one triangle. Triangles that repeat a
     * vertex index are degenerate and are ignored by every adjacency query (they have no edges, are not listed around
     * their vertices and belong to no component). Triangles of zero area with three different indices are regular
     * triangles for adjacency.
     *
     * @return number of distinct edges.
     */
    public int getNumberOfEdges() {
        return adjacency().getNumberOfEdges();
    }

    /**
     * Gets the vertices of every edge, sorted by lower and then higher vertex.
     *
     * @return array with two vertex indices (lower, higher) per edge.
     */
    public int[] getEdges() {
        return adjacency().getEdgeVertices();
    }

    /**
     * Gets the triangles that contain a vertex.
     *
     * @param vertex vertex index.
     * @return triangles around the vertex, in increasing order.
     * @throws IllegalArgumentException if the vertex is out of range.
     */
    public int[] getVertexTriangles(final int vertex) {
        checkVertex(vertex);
        return adjacency().getVertexTriangles(vertex);
    }

    /**
     * Gets the vertices joined to a vertex by an edge.
     *
     * @param vertex vertex index.
     * @return neighbour vertices, sorted and without repeats.
     * @throws IllegalArgumentException if the vertex is out of range.
     */
    public int[] getVertexNeighbors(final int vertex) {
        checkVertex(vertex);
        return adjacency().getVertexNeighbors(vertex);
    }

    /**
     * Gets the triangles that contain an edge. The order of the vertices does not matter.
     *
     * @param vertex1 first vertex index.
     * @param vertex2 second vertex index.
     * @return triangles of the edge in increasing order, or an empty array when the vertices are not joined by an
     * edge.
     * @throws IllegalArgumentException if any vertex is out of range.
     */
    public int[] getEdgeTriangles(final int vertex1, final int vertex2) {
        checkVertex(vertex1);
        checkVertex(vertex2);
        final var adj = adjacency();
        final var edge = adj.findEdge(vertex1, vertex2);
        return edge >= 0 ? adj.getEdgeTriangles(edge) : new int[0];
    }

    /**
     * Gets the boundary edges. A boundary edge belongs to exactly one triangle.
     *
     * @return array with two vertex indices (lower, higher) per boundary edge.
     */
    public int[] getBoundaryEdges() {
        return adjacency().getBoundaryEdges();
    }

    /**
     * Gets the number of boundary edges (edges that belong to exactly one triangle).
     *
     * @return number of boundary edges.
     */
    public int getNumberOfBoundaryEdges() {
        return adjacency().getNumberOfBoundaryEdges();
    }

    /**
     * Indicates whether the mesh is manifold: no edge belongs to more than two triangles and the triangles around
     * every vertex form a single fan (connected through edges that contain the vertex). Winding consistency is not
     * checked. A mesh without triangles is manifold.
     *
     * @return true if the mesh is manifold, false otherwise.
     */
    public boolean isManifold() {
        return adjacency().isManifold();
    }

    /**
     * Indicates whether the mesh is closed: it has at least one edge and no boundary edge.
     *
     * @return true if the mesh is closed, false otherwise.
     */
    public boolean isClosed() {
        return adjacency().isClosed();
    }

    /**
     * Gets the number of connected components. Triangles belong to the same component when they are linked through
     * shared edges; parts that touch only at a vertex are different components.
     *
     * @return number of connected components.
     */
    public int getNumberOfConnectedComponents() {
        return adjacency().getNumberOfComponents();
    }

    /**
     * Gets the connected component of every triangle. Components are numbered from 0 in order of first triangle.
     *
     * @return component of each triangle, -1 for degenerate triangles that repeat a vertex index.
     */
    public int[] getTriangleComponents() {
        return adjacency().getTriangleComponents();
    }

    /**
     * Computes the triple product {@code a · (b × c)} of three vertices taken relative to a reference point.
     * Subtracting a reference point close to the vertices avoids the cancellation of large terms.
     *
     * @param coordinates coordinates of the vertices.
     * @param a           position of the first coordinate of the first vertex.
     * @param b           position of the first coordinate of the second vertex.
     * @param c           position of the first coordinate of the third vertex.
     * @param refX        x coordinate of the reference point.
     * @param refY        y coordinate of the reference point.
     * @param refZ        z coordinate of the reference point.
     * @return triple product.
     */
    static double tripleProduct(final double[] coordinates, final int a, final int b, final int c,
                                final double refX, final double refY, final double refZ) {
        final var aX = coordinates[a + X] - refX;
        final var aY = coordinates[a + Y] - refY;
        final var aZ = coordinates[a + Z] - refZ;
        final var bX = coordinates[b + X] - refX;
        final var bY = coordinates[b + Y] - refY;
        final var bZ = coordinates[b + Z] - refZ;
        final var cX = coordinates[c + X] - refX;
        final var cY = coordinates[c + Y] - refY;
        final var cZ = coordinates[c + Z] - refZ;
        return aX * (bY * cZ - bZ * cY) + aY * (bZ * cX - bX * cZ) + aZ * (bX * cY - bY * cX);
    }

    /**
     * Validates and stores copies of provided data. Nothing is modified if validation fails.
     *
     * @param coordinates         coordinates of each vertex.
     * @param indices             vertex indices of each triangle.
     * @param normals             normals or {@code null}.
     * @param colors              colors or {@code null}.
     * @param colorComponents     number of color components.
     * @param textureCoordinates  first texture coordinates or {@code null}.
     * @param textureCoordinates2 second texture coordinates or {@code null}.
     * @throws NullPointerException     if coordinates or indices are {@code null}.
     * @throws IllegalArgumentException if data is invalid.
     */
    private void assign(final double[] coordinates, final int[] indices, final double[] normals,
                        final float[] colors, final int colorComponents, final float[] textureCoordinates,
                        final float[] textureCoordinates2) {
        Objects.requireNonNull(coordinates);
        Objects.requireNonNull(indices);
        validate(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2);
        this.coordinates = coordinates.clone();
        this.indices = indices.clone();
        this.normals = cloneOrNull(normals);
        this.colors = cloneOrNull(colors);
        this.colorComponents = colors != null ? colorComponents : 0;
        this.textureCoordinates = cloneOrNull(textureCoordinates);
        this.textureCoordinates2 = cloneOrNull(textureCoordinates2);
        triangleGroups = null;
        extraAttributes = null;
        extraAttributeComponents = 0;
        invalidateAdjacency();
    }

    /**
     * Hook called whenever triangle indices change, so that cached adjacency information can be discarded.
     */
    private void invalidateAdjacency() {
        adjacency = null;
    }

    /**
     * Gets the adjacency information, building and caching it on first use.
     *
     * @return adjacency information.
     */
    private TriangleMeshAdjacency adjacency() {
        if (adjacency == null) {
            adjacency = new TriangleMeshAdjacency(indices, getNumberOfVertices());
        }
        return adjacency;
    }

    /**
     * Checks that a vertex index is in range.
     *
     * @param vertex vertex index.
     * @throws IllegalArgumentException if out of range.
     */
    private void checkVertex(final int vertex) {
        if (vertex < 0 || vertex >= getNumberOfVertices()) {
            throw new IllegalArgumentException("Vertex index out of range");
        }
    }

    /**
     * Checks that a triangle index is in range.
     *
     * @param triangle triangle index.
     * @throws IllegalArgumentException if out of range.
     */
    private void checkTriangle(final int triangle) {
        if (triangle < 0 || triangle >= getNumberOfTriangles()) {
            throw new IllegalArgumentException("Triangle index out of range");
        }
    }

    /**
     * Validates mesh data.
     *
     * @param coordinates         coordinates of each vertex.
     * @param indices             vertex indices of each triangle.
     * @param normals             normals or {@code null}.
     * @param colors              colors or {@code null}.
     * @param colorComponents     number of color components (only checked when colors are given).
     * @param textureCoordinates  first texture coordinates or {@code null}.
     * @param textureCoordinates2 second texture coordinates or {@code null}.
     * @throws IllegalArgumentException if data is invalid.
     */
    private static void validate(final double[] coordinates, final int[] indices, final double[] normals,
                                 final float[] colors, final int colorComponents,
                                 final float[] textureCoordinates, final float[] textureCoordinates2) {
        if (coordinates.length % COORDINATES_PER_VERTEX != 0) {
            throw new IllegalArgumentException("Coordinates length must be a multiple of 3");
        }
        if (indices.length % VERTICES_PER_TRIANGLE != 0) {
            throw new IllegalArgumentException("Indices length must be a multiple of 3");
        }
        final var numVertices = coordinates.length / COORDINATES_PER_VERTEX;
        for (final var index : indices) {
            if (index < 0 || index >= numVertices) {
                throw new IllegalArgumentException("Index out of range");
            }
        }
        if (normals != null && normals.length != NORMAL_COMPONENTS * numVertices) {
            throw new IllegalArgumentException("Normals length must be 3 times the number of vertices");
        }
        if (colors != null) {
            if (colorComponents < MIN_COLOR_COMPONENTS || colorComponents > MAX_COLOR_COMPONENTS) {
                throw new IllegalArgumentException("Color components must be between 1 and 4");
            }
            if (colors.length != colorComponents * numVertices) {
                throw new IllegalArgumentException("Colors length must match components times number of vertices");
            }
        }
        if (textureCoordinates != null && textureCoordinates.length != TEXTURE_COMPONENTS * numVertices) {
            throw new IllegalArgumentException("Texture coordinates length must be 2 times the number of vertices");
        }
        if (textureCoordinates2 != null && textureCoordinates2.length != TEXTURE_COMPONENTS * numVertices) {
            throw new IllegalArgumentException("Second texture coordinates length must match number of vertices");
        }
    }

    /**
     * Computes the unnormalized cross product {@code (b - a) x (c - a)} of a triangle.
     * The result is exactly zero when the vertices are collinear up to the rounding error of their coordinates, because
     * otherwise its direction would be noise.
     *
     * @param triangle index of the triangle (not checked).
     * @param result   array where the product is stored.
     */
    private void cross(final int triangle, final double[] result) {
        final var offset = triangle * VERTICES_PER_TRIANGLE;
        final var a = indices[offset] * COORDINATES_PER_VERTEX;
        final var b = indices[offset + 1] * COORDINATES_PER_VERTEX;
        final var c = indices[offset + 2] * COORDINATES_PER_VERTEX;
        final var abX = coordinates[b + X] - coordinates[a + X];
        final var abY = coordinates[b + Y] - coordinates[a + Y];
        final var abZ = coordinates[b + Z] - coordinates[a + Z];
        final var acX = coordinates[c + X] - coordinates[a + X];
        final var acY = coordinates[c + Y] - coordinates[a + Y];
        final var acZ = coordinates[c + Z] - coordinates[a + Z];
        result[X] = abY * acZ - abZ * acY;
        result[Y] = abZ * acX - abX * acZ;
        result[Z] = abX * acY - abY * acX;

        // rounding error is proportional to the magnitude of the coordinates and to the length of the sides
        final var threshold = COLLINEAR_TOLERANCE * Math.max(maxAbs(a), Math.max(maxAbs(b), maxAbs(c)))
                * (norm(abX, abY, abZ) + norm(acX, acY, acZ));
        if (norm(result[X], result[Y], result[Z]) <= threshold) {
            result[X] = 0.0;
            result[Y] = 0.0;
            result[Z] = 0.0;
        }
    }

    /**
     * Gets the largest absolute value of the coordinates of a vertex.
     *
     * @param offset position of the first coordinate of the vertex.
     * @return largest absolute value.
     */
    private double maxAbs(final int offset) {
        return Math.max(Math.abs(coordinates[offset + X]),
                Math.max(Math.abs(coordinates[offset + Y]), Math.abs(coordinates[offset + Z])));
    }

    /**
     * Computes the Euclidean norm of a vector.
     *
     * @param x x component.
     * @param y y component.
     * @param z z component.
     * @return norm.
     */
    private static double norm(final double x, final double y, final double z) {
        return Math.sqrt(x * x + y * y + z * z);
    }

    /**
     * Merges points having exactly the same coordinates.
     *
     * @param raw    coordinates of all the points.
     * @param map    array where the vertex of each point is stored.
     * @param unique array where the coordinates of the vertices are stored.
     * @return number of vertices.
     */
    private static int mergeExact(final double[] raw, final int[] map, final double[] unique) {
        final var seen = new HashMap<PointKey, Integer>();
        var numVertices = 0;
        for (var i = 0; i < map.length; i++) {
            final var offset = i * COORDINATES_PER_VERTEX;
            // adding 0.0 turns -0.0 into 0.0
            final var key = new PointKey(raw[offset + X] + 0.0, raw[offset + Y] + 0.0, raw[offset + Z] + 0.0);
            final var existing = seen.get(key);
            if (existing != null) {
                map[i] = existing;
            } else {
                map[i] = numVertices;
                seen.put(key, numVertices);
                System.arraycopy(raw, offset, unique, numVertices * COORDINATES_PER_VERTEX,
                        COORDINATES_PER_VERTEX);
                numVertices++;
            }
        }
        return numVertices;
    }

    /**
     * Greedily merges points closer than a tolerance, using a k-d tree.
     *
     * @param raw       coordinates of all the points.
     * @param tolerance maximum distance to merge points.
     * @param map       array where the vertex of each point is stored.
     * @param unique    array where the coordinates of the vertices are stored.
     * @return number of vertices.
     */
    private static int mergeWithTolerance(final double[] raw, final double tolerance, final int[] map,
                                          final double[] unique) {
        final var numPoints = map.length;
        final var points = new ArrayList<Point3D>(numPoints);
        for (var i = 0; i < numPoints; i++) {
            final var offset = i * COORDINATES_PER_VERTEX;
            points.add(new InhomogeneousPoint3D(raw[offset + X], raw[offset + Y], raw[offset + Z]));
        }
        final var tree = new KDTree3D(points);

        Arrays.fill(map, -1);
        var nmax = INITIAL_NEIGHBORS;
        var list = new int[nmax];
        var numVertices = 0;
        for (var i = 0; i < numPoints; i++) {
            if (map[i] >= 0) {
                continue;
            }
            var found = tree.locateNear(points.get(i), tolerance, list, nmax);
            while (found == nmax && nmax < numPoints) {
                nmax = Math.min(numPoints, nmax * 2);
                list = new int[nmax];
                found = tree.locateNear(points.get(i), tolerance, list, nmax);
            }
            for (var j = 0; j < found; j++) {
                if (map[list[j]] < 0) {
                    map[list[j]] = numVertices;
                }
            }
            map[i] = numVertices;
            System.arraycopy(raw, i * COORDINATES_PER_VERTEX, unique, numVertices * COORDINATES_PER_VERTEX,
                    COORDINATES_PER_VERTEX);
            numVertices++;
        }
        return numVertices;
    }

    /**
     * Clones a {@code double} array.
     *
     * @param array array to be cloned, or {@code null}.
     * @return clone or {@code null}.
     */
    private static double[] cloneOrNull(final double[] array) {
        return array != null ? array.clone() : null;
    }

    /**
     * Clones a {@code float} array.
     *
     * @param array array to be cloned, or {@code null}.
     * @return clone or {@code null}.
     */
    private static float[] cloneOrNull(final float[] array) {
        return array != null ? array.clone() : null;
    }

    /**
     * Clones an array when it is not {@code null}.
     *
     * @param array array to be cloned.
     * @return a copy of the array or {@code null}.
     */
    private static int[] cloneOrNull(final int[] array) {
        return array != null ? array.clone() : null;
    }

    /**
     * Exact coordinates of a point, used as a key to merge equal points.
     *
     * @param x x coordinate.
     * @param y y coordinate.
     * @param z z coordinate.
     */
    private record PointKey(double x, double y, double z) {
    }
}
