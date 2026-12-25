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

import java.util.Arrays;
import java.util.HashMap;

/**
 * Mutable connectivity of a triangle mesh that is being simplified by collapsing and flipping edges.
 * <p>
 * Input vertices with equal coordinates become a single <em>vertex</em> of this class, and input vertices with equal
 * coordinates, equal attributes and equal triangle group become a single <em>wedge</em>. Every corner of a triangle has
 * a vertex, which defines the geometry, and a wedge, which defines its attributes (normal, color, texture coordinates
 * and extra attributes). Input triangles that repeat a vertex are dropped. Vertices and wedges are numbered in the
 * order of the input vertices they come from (after splitting the vertices shared by several groups, whose copies go
 * after the input vertices), and triangles keep their input order and their group. Indices never change: removed
 * triangles are marked as not alive, and removed vertices have no triangles.
 * <p>
 * When a crease angle is provided and the mesh has normals, the normals at each position that are within that angle are
 * averaged before wedges are built (see {@link CreaseNormals}).
 * <p>
 * An edge is a <em>boundary edge</em> when it has one triangle, and a <em>seam edge</em> when its two triangles use
 * different wedges at either end, so an edge between two groups is always a seam. A vertex is <em>fixed</em> (it must
 * never move nor disappear) in any of these cases: it is an end of an edge with three or more triangles; its triangles
 * do not form a single fan; it has more than two boundary edges or more than two wedges; it has seam edges, but not
 * exactly two seam edges, two wedges and no boundary edge; or it has two wedges and no seam edge.
 * <p>
 * This class only keeps the connectivity valid: where a collapsed edge is placed, and whether that placement is
 * acceptable, is decided by the caller.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be used from a single thread for performance reasons.
 */
final class CollapseMesh {

    /**
     * Relative size of a cross product, with respect to the squared length of the edges, below which a triangle is
     * considered degenerate.
     */
    private static final double DEGENERATE_TOLERANCE = 1e-10;

    /**
     * Initial capacity of the list of seam neighbors of a vertex.
     */
    private static final int INITIAL_SEAM_CAPACITY = 2;

    /**
     * Positions (x, y, z) of the vertices.
     */
    private final double[] positions;

    /**
     * Vertex of each corner, three per triangle.
     */
    private final int[] corners;

    /**
     * Wedge of each corner, three per triangle.
     */
    private final int[] cornerWedges;

    /**
     * Whether each triangle is still part of the mesh.
     */
    private final boolean[] alive;

    /**
     * Triangles around each vertex. Only the first {@link #valences} values of each list are used.
     */
    private final int[][] vertexTriangles;

    /**
     * Number of triangles around each vertex.
     */
    private final int[] valences;

    /**
     * Vertices joined to each vertex by a seam edge, or {@code null} for vertices that never had one.
     */
    private final int[][] seamNeighbors;

    /**
     * Number of seam edges of each vertex.
     */
    private final int[] seamCounts;

    /**
     * Whether each vertex must never move nor disappear.
     */
    private final boolean[] fixed;

    /**
     * Whether each vertex is on a boundary.
     */
    private final boolean[] boundary;

    /**
     * Number of changes of each vertex.
     */
    private final int[] versions;

    /**
     * Attributes of the wedges, {@link #stride} values per wedge: normal, color, both texture coordinates and extra
     * attributes, when available.
     */
    private final double[] attributes;

    /**
     * Number of attribute values of each wedge.
     */
    private final int stride;

    /**
     * Whether the mesh has normals.
     */
    private final boolean hasNormals;

    /**
     * Number of color components, or zero when the mesh has no colors.
     */
    private final int colorComponents;

    /**
     * Whether the mesh has a first set of texture coordinates.
     */
    private final boolean hasTextureCoordinates;

    /**
     * Whether the mesh has a second set of texture coordinates.
     */
    private final boolean hasTextureCoordinates2;

    /**
     * Number of extra attribute components, or zero when the mesh has no extra attributes.
     */
    private final int extraAttributeComponents;

    /**
     * Group of each triangle, or {@code null} when the mesh has no triangle groups.
     */
    private final int[] triangleGroups;

    /**
     * Number of wedges.
     */
    private final int numberOfWedges;

    /**
     * Scratch marks of vertices, valid when equal to {@link #stamp}.
     */
    private final int[] marks;

    /**
     * Value of the current marks.
     */
    private int stamp;

    /**
     * Number of triangles still alive.
     */
    private int liveTriangles;

    /**
     * Constructor. Builds the connectivity of a mesh, which is not modified, comparing normals exactly.
     *
     * @param mesh         mesh to be simplified.
     * @param lockBoundary whether boundary vertices are fixed.
     * @param lockSeams    whether seam vertices are fixed.
     * @throws NullPointerException if mesh is {@code null}.
     */
    CollapseMesh(final TriangleMesh3D mesh, final boolean lockBoundary, final boolean lockSeams) {
        this(mesh, lockBoundary, lockSeams, null);
    }

    /**
     * Constructor. Builds the connectivity of a mesh, which is not modified.
     *
     * @param inputMesh    mesh to be simplified.
     * @param lockBoundary whether boundary vertices are fixed.
     * @param lockSeams    whether seam vertices are fixed.
     * @param creaseAngle  largest angle, in radians, between normals at one position to be averaged, or {@code null}
     *                     to keep normals as they are.
     * @throws NullPointerException if mesh is {@code null}.
     */
    CollapseMesh(final TriangleMesh3D inputMesh, final boolean lockBoundary, final boolean lockSeams,
                 final Double creaseAngle) {
        // no vertex of the split mesh is shared by two groups
        final var mesh = TriangleGroupSplitter.split(inputMesh);
        final var coordinates = mesh.getCoordinates();
        final var indices = mesh.getIndices();
        final var normals = mesh.getNormals();
        final var colors = mesh.getColors();
        final var textureCoordinates = mesh.getTextureCoordinates();
        final var textureCoordinates2 = mesh.getTextureCoordinates2();
        final var extraAttributes = mesh.getExtraAttributes();
        final var inputTriangleGroups = mesh.getTriangleGroups();
        final var vertexGroups = TriangleGroupSplitter.vertexGroups(mesh);

        hasNormals = normals != null;
        colorComponents = colors != null ? mesh.getColorComponents() : 0;
        hasTextureCoordinates = textureCoordinates != null;
        hasTextureCoordinates2 = textureCoordinates2 != null;
        extraAttributeComponents = mesh.getExtraAttributeComponents();
        stride = (hasNormals ? TriangleMesh3D.NORMAL_COMPONENTS : 0) + colorComponents
                + (hasTextureCoordinates ? TriangleMesh3D.TEXTURE_COMPONENTS : 0)
                + (hasTextureCoordinates2 ? TriangleMesh3D.TEXTURE_COMPONENTS : 0)
                + extraAttributeComponents;

        // find the first input vertex at the position of each one
        final var inputVertices = coordinates.length / 3;
        final var positionOf = new int[inputVertices];
        final var seen = new HashMap<PositionKey, Integer>();
        for (var i = 0; i < inputVertices; i++) {
            // adding 0.0 turns -0.0 into 0.0
            final var key = new PositionKey(coordinates[3 * i] + 0.0, coordinates[3 * i + 1] + 0.0,
                    coordinates[3 * i + 2] + 0.0);
            final var previous = seen.putIfAbsent(key, i);
            positionOf[i] = previous != null ? previous : i;
        }

        // drop triangles that repeat a position
        final var inputTriangles = indices.length / 3;
        final var used = new boolean[inputVertices];
        final var kept = new int[inputTriangles];
        var triangles = 0;
        for (var t = 0; t < inputTriangles; t++) {
            final var a = positionOf[indices[3 * t]];
            final var b = positionOf[indices[3 * t + 1]];
            final var c = positionOf[indices[3 * t + 2]];
            if (a != b && b != c && a != c) {
                kept[triangles++] = t;
                used[indices[3 * t]] = true;
                used[indices[3 * t + 1]] = true;
                used[indices[3 * t + 2]] = true;
            }
        }
        liveTriangles = triangles;

        if (inputTriangleGroups != null) {
            triangleGroups = new int[triangles];
            for (var t = 0; t < triangles; t++) {
                triangleGroups[t] = inputTriangleGroups[kept[t]];
            }
        } else {
            triangleGroups = null;
        }

        if (normals != null && creaseAngle != null) {
            final var weights = vertexAreas(mesh, indices, kept, triangles);
            CreaseNormals.average(normals, positionOf, used, weights, creaseAngle);
        }

        // number vertices and wedges in the order of the input vertices
        final var positionVertices = new int[inputVertices];
        Arrays.fill(positionVertices, -1);
        final var inputToVertex = new int[inputVertices];
        final var inputToWedge = new int[inputVertices];
        final var allPositions = new double[coordinates.length];
        final var allAttributes = new double[inputVertices * stride];
        final var firstWedges = new int[inputVertices];
        final var nextWedges = new int[inputVertices];
        final var wedgeGroups = new int[inputVertices];
        var vertices = 0;
        var wedges = 0;
        final var values = new double[stride];
        for (var i = 0; i < inputVertices; i++) {
            if (!used[i]) {
                continue;
            }
            var vertex = positionVertices[positionOf[i]];
            if (vertex < 0) {
                vertex = vertices++;
                positionVertices[positionOf[i]] = vertex;
                firstWedges[vertex] = -1;
                System.arraycopy(coordinates, 3 * i, allPositions, 3 * vertex, 3);
            }
            inputToVertex[i] = vertex;

            readAttributes(i, normals, colors, textureCoordinates, textureCoordinates2, extraAttributes, values);
            final var group = vertexGroups != null ? vertexGroups[i] : 0;
            var wedge = firstWedges[vertex];
            while (wedge >= 0 && (wedgeGroups[wedge] != group || !sameAttributes(allAttributes, wedge, values))) {
                wedge = nextWedges[wedge];
            }
            if (wedge < 0) {
                wedge = wedges++;
                System.arraycopy(values, 0, allAttributes, wedge * stride, stride);
                wedgeGroups[wedge] = group;
                nextWedges[wedge] = firstWedges[vertex];
                firstWedges[vertex] = wedge;
            }
            inputToWedge[i] = wedge;
        }
        numberOfWedges = wedges;
        positions = Arrays.copyOf(allPositions, 3 * vertices);
        attributes = Arrays.copyOf(allAttributes, wedges * stride);

        corners = new int[3 * triangles];
        cornerWedges = new int[3 * triangles];
        alive = new boolean[triangles];
        Arrays.fill(alive, true);
        valences = new int[vertices];
        for (var t = 0; t < triangles; t++) {
            for (var k = 0; k < 3; k++) {
                final var input = indices[3 * kept[t] + k];
                corners[3 * t + k] = inputToVertex[input];
                cornerWedges[3 * t + k] = inputToWedge[input];
                valences[inputToVertex[input]]++;
            }
        }
        vertexTriangles = new int[vertices][];
        for (var v = 0; v < vertices; v++) {
            vertexTriangles[v] = new int[valences[v]];
            valences[v] = 0;
        }
        for (var i = 0; i < corners.length; i++) {
            final var v = corners[i];
            vertexTriangles[v][valences[v]++] = i / 3;
        }

        seamNeighbors = new int[vertices][];
        seamCounts = new int[vertices];
        fixed = new boolean[vertices];
        boundary = new boolean[vertices];
        versions = new int[vertices];
        marks = new int[vertices];
        classify(lockBoundary, lockSeams);
    }

    /**
     * Gets the number of vertices, including the removed ones.
     *
     * @return number of vertices.
     */
    int vertexCount() {
        return valences.length;
    }

    /**
     * Gets the number of triangles, including the removed ones.
     *
     * @return number of triangles.
     */
    int triangleCount() {
        return alive.length;
    }

    /**
     * Gets the number of triangles that are still part of the mesh.
     *
     * @return number of live triangles.
     */
    int liveTriangleCount() {
        return liveTriangles;
    }

    /**
     * Indicates whether a triangle is still part of the mesh.
     *
     * @param t triangle.
     * @return {@code true} if the triangle is alive.
     */
    boolean isAlive(final int t) {
        return alive[t];
    }

    /**
     * Gets the number of triangles around a vertex. It is zero for removed vertices.
     *
     * @param v vertex.
     * @return number of triangles around the vertex.
     */
    int valence(final int v) {
        return valences[v];
    }

    /**
     * Gets one of the triangles around a vertex.
     *
     * @param v vertex.
     * @param i position in the list of triangles of the vertex, from 0 to {@code valence(v) - 1}.
     * @return the triangle.
     */
    int vertexTriangle(final int v, final int i) {
        return vertexTriangles[v][i];
    }

    /**
     * Gets the vertex at a corner of a triangle.
     *
     * @param t      triangle.
     * @param corner corner, from 0 to 2, in winding order.
     * @return the vertex.
     */
    int vertex(final int t, final int corner) {
        return corners[3 * t + corner];
    }

    /**
     * Indicates whether a triangle has a vertex.
     *
     * @param t triangle.
     * @param v vertex.
     * @return {@code true} if the vertex is a corner of the triangle.
     */
    boolean hasVertex(final int t, final int v) {
        return corners[3 * t] == v || corners[3 * t + 1] == v || corners[3 * t + 2] == v;
    }

    /**
     * Gets the current position of a vertex.
     *
     * @param v      vertex.
     * @param result array of length 3 where the position is stored.
     */
    void position(final int v, final double[] result) {
        System.arraycopy(positions, 3 * v, result, 0, 3);
    }

    /**
     * Gets the coordinates of the three corners of a triangle, as if one vertex was at another position.
     *
     * @param t           triangle.
     * @param movedVertex vertex to be placed at {@code position}, or -1 to use the current positions.
     * @param position    position of the moved vertex. It can be {@code null} when no vertex is moved.
     * @param result      array of length 9 where the coordinates of the corners are stored, in winding order.
     */
    void triangleCoordinates(final int t, final int movedVertex, final double[] position, final double[] result) {
        for (var k = 0; k < 3; k++) {
            final var v = corners[3 * t + k];
            if (v == movedVertex) {
                System.arraycopy(position, 0, result, 3 * k, 3);
            } else {
                System.arraycopy(positions, 3 * v, result, 3 * k, 3);
            }
        }
    }

    /**
     * Computes the unit normal of a triangle, as if one vertex was at another position.
     *
     * @param t           triangle.
     * @param movedVertex vertex to be placed at {@code position}, or -1 to use the current positions.
     * @param position    position of the moved vertex. It can be {@code null} when no vertex is moved.
     * @param result      array of length 3 where the normal is stored. It is zero when the triangle is degenerate.
     * @return twice the area of the triangle, or zero when it is degenerate.
     */
    double normal(final int t, final int movedVertex, final double[] position, final double[] result) {
        final var v0 = corners[3 * t];
        final var v1 = corners[3 * t + 1];
        final var v2 = corners[3 * t + 2];
        final var p0 = v0 == movedVertex ? position : positions;
        final var p1 = v1 == movedVertex ? position : positions;
        final var p2 = v2 == movedVertex ? position : positions;
        final var o0 = v0 == movedVertex ? 0 : 3 * v0;
        final var o1 = v1 == movedVertex ? 0 : 3 * v1;
        final var o2 = v2 == movedVertex ? 0 : 3 * v2;

        final var ux = p1[o1] - p0[o0];
        final var uy = p1[o1 + 1] - p0[o0 + 1];
        final var uz = p1[o1 + 2] - p0[o0 + 2];
        final var vx = p2[o2] - p0[o0];
        final var vy = p2[o2 + 1] - p0[o0 + 1];
        final var vz = p2[o2 + 2] - p0[o0 + 2];
        final var x = uy * vz - uz * vy;
        final var y = uz * vx - ux * vz;
        final var z = ux * vy - uy * vx;
        final var length = Math.sqrt(x * x + y * y + z * z);
        final var scale = Math.max(ux * ux + uy * uy + uz * uz, vx * vx + vy * vy + vz * vz);
        if (length <= DEGENERATE_TOLERANCE * scale) {
            Arrays.fill(result, 0, 3, 0.0);
            return 0.0;
        }
        result[0] = x / length;
        result[1] = y / length;
        result[2] = z / length;
        return length;
    }

    /**
     * Indicates whether a vertex must never move nor disappear.
     *
     * @param v vertex.
     * @return {@code true} if the vertex is fixed.
     */
    boolean isFixed(final int v) {
        return fixed[v];
    }

    /**
     * Indicates whether a vertex is on a boundary.
     *
     * @param v vertex.
     * @return {@code true} if the vertex is on a boundary.
     */
    boolean isBoundary(final int v) {
        return boundary[v];
    }

    /**
     * Indicates whether a vertex has seam edges.
     *
     * @param v vertex.
     * @return {@code true} if the vertex is on a seam.
     */
    boolean isSeam(final int v) {
        return seamCounts[v] > 0;
    }

    /**
     * Indicates whether two vertices are joined by a seam edge.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return {@code true} if the edge is a seam edge.
     */
    boolean isSeamEdge(final int p, final int q) {
        for (var i = 0; i < seamCounts[p]; i++) {
            if (seamNeighbors[p][i] == q) {
                return true;
            }
        }
        return false;
    }

    /**
     * Gets the number of triangles of an edge.
     *
     * @param p one end of the edge.
     * @param q other end of the edge, different from {@code p}.
     * @return number of triangles having both vertices: zero if there is no edge, one for boundary edges.
     */
    int edgeTriangleCount(final int p, final int q) {
        var count = 0;
        for (var i = 0; i < valences[p]; i++) {
            if (hasVertex(vertexTriangles[p][i], q)) {
                count++;
            }
        }
        return count;
    }

    /**
     * Gets the number of times a vertex has changed: it increases for both ends of a collapsed edge, and for the four
     * vertices of a flipped edge.
     *
     * @param v vertex.
     * @return version of the vertex.
     */
    int version(final int v) {
        return versions[v];
    }

    /**
     * Gets the vertices joined to a vertex by an edge.
     *
     * @param v vertex.
     * @return a new array with the neighbors, without repetitions, in the order of the triangles of the vertex.
     */
    int[] neighbors(final int v) {
        stamp++;
        marks[v] = stamp;
        final var result = new int[2 * valences[v]];
        var count = 0;
        for (var i = 0; i < valences[v]; i++) {
            final var offset = 3 * vertexTriangles[v][i];
            for (var k = 0; k < 3; k++) {
                final var u = corners[offset + k];
                if (marks[u] != stamp) {
                    marks[u] = stamp;
                    result[count++] = u;
                }
            }
        }
        return Arrays.copyOf(result, count);
    }

    /**
     * Checks the link condition of an edge, that is, whether collapsing it keeps the topology of the surface. The edge
     * must have one or two triangles, the common neighbors of its ends must be the opposite vertices of those
     * triangles, an interior edge must not join two boundary vertices, no two triangles can become equal, at least one
     * triangle must remain around the merged vertex, and a triangle whose three edges are on the boundary cannot be
     * removed, because it joins the parts that it touches at its vertices. Fixed and seam vertices are not considered
     * here.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return {@code true} if the edge can be collapsed.
     */
    boolean canCollapse(final int p, final int q) {
        if (p == q) {
            return false;
        }
        var shared = 0;
        var first = -1;
        var second = -1;
        for (var i = 0; i < valences[p]; i++) {
            final var t = vertexTriangles[p][i];
            if (hasVertex(t, q)) {
                if (shared == 0) {
                    first = opposite(t, p, q);
                } else {
                    second = opposite(t, p, q);
                }
                shared++;
            }
        }
        if (shared == 0 || shared > 2 || valences[p] + valences[q] == 2 * shared
                || (shared == 2 && boundary[p] && boundary[q])) {
            return false;
        }
        if (countCommonNeighbors(p, q) != shared) {
            return false;
        }
        if (shared == 1 && edgeTriangleCount(p, first) == 1 && edgeTriangleCount(q, first) == 1) {
            return false;
        }
        // on a tetrahedron, the two triangles opposite to the edge would become the same one
        return shared != 2 || !hasTriangle(p, first, second) || !hasTriangle(q, first, second);
    }

    /**
     * Collapses an edge: its triangles are removed, {@code q} is merged into {@code p}, and {@code p} is moved. The
     * wedges of both ends are paired through the removed triangles, and each pair is interpolated. Fixed, boundary and
     * seam properties of {@code q} are inherited by {@code p}.
     * <p>
     * The edge must satisfy {@link #canCollapse(int, int)}, and the caller must respect these restrictions: a fixed
     * vertex is not moved (the new position is its own, with {@code t} equal to 0 or 1), two fixed vertices are not
     * collapsed, a seam vertex is not moved towards a vertex without seams, and two seam vertices are only collapsed
     * along a seam edge.
     *
     * @param p        end of the edge that remains.
     * @param q        end of the edge that is removed.
     * @param position new position of {@code p}. It is copied.
     * @param t        parameter of the new position along the edge, from 0 (at {@code p}) to 1 (at {@code q}), used to
     *                 interpolate the attributes.
     */
    void collapse(final int p, final int q, final double[] position, final double t) {
        final var shared = new int[2];
        var count = 0;
        for (var i = 0; i < valences[p]; i++) {
            final var triangle = vertexTriangles[p][i];
            if (hasVertex(triangle, q)) {
                shared[count++] = triangle;
            }
        }

        mergeWedges(p, q, shared, count, t);

        removeSeamEdge(p, q);
        while (seamCounts[q] > 0) {
            final var u = seamNeighbors[q][seamCounts[q] - 1];
            removeSeamEdge(q, u);
            if (!isSeamEdge(p, u)) {
                addSeamNeighbor(p, u);
                addSeamNeighbor(u, p);
            }
        }

        for (var i = 0; i < count; i++) {
            final var triangle = shared[i];
            alive[triangle] = false;
            liveTriangles--;
            for (var k = 0; k < 3; k++) {
                removeTriangle(corners[3 * triangle + k], triangle);
            }
        }

        final var merged = valences[p] + valences[q];
        if (merged > vertexTriangles[p].length) {
            vertexTriangles[p] = Arrays.copyOf(vertexTriangles[p], Math.max(merged, 2 * vertexTriangles[p].length));
        }
        for (var i = 0; i < valences[q]; i++) {
            final var triangle = vertexTriangles[q][i];
            replaceCorner(triangle, q, p);
            vertexTriangles[p][valences[p]++] = triangle;
        }
        valences[q] = 0;

        // edges to opposite vertices may have lost all their triangles
        for (var i = 0; i < count; i++) {
            final var u = opposite(shared[i], p, q);
            if (edgeTriangleCount(p, u) == 0) {
                removeSeamEdge(p, u);
            }
        }

        System.arraycopy(position, 0, positions, 3 * p, 3);
        fixed[p] |= fixed[q];
        boundary[p] |= boundary[q];
        versions[p]++;
        versions[q]++;
    }

    /**
     * Indicates whether an edge can be flipped: it must have two triangles with consistent orientation, not be a seam
     * edge, and the edge joining the opposite vertices must not exist yet. The geometry is not checked.
     *
     * @param u one end of the edge.
     * @param r other end of the edge.
     * @return {@code true} if the edge can be flipped.
     */
    boolean canFlip(final int u, final int r) {
        if (u == r || edgeTriangleCount(u, r) != 2 || isSeamEdge(u, r)) {
            return false;
        }
        final var flip = new int[4];
        flipTriangles(u, r, flip);
        return flip[2] != flip[3] && isDirected(flip[0], u, r) != isDirected(flip[1], u, r)
                && edgeTriangleCount(flip[2], flip[3]) == 0;
    }

    /**
     * Gets the triangles and vertices involved in the flip of an edge with two triangles. Flipping the edge replaces
     * {@code r} by {@code b} in triangle {@code t1}, and {@code u} by {@code a} in triangle {@code t2}, where
     * {@code a} and {@code b} are the vertices opposite to the edge in {@code t1} and {@code t2}.
     *
     * @param u      one end of the edge.
     * @param r      other end of the edge.
     * @param result array of length 4 where {@code t1}, {@code t2}, {@code a} and {@code b} are stored.
     */
    void flipTriangles(final int u, final int r, final int[] result) {
        var count = 0;
        for (var i = 0; i < valences[u] && count < 2; i++) {
            final var t = vertexTriangles[u][i];
            if (hasVertex(t, r)) {
                result[count] = t;
                result[count + 2] = opposite(t, u, r);
                count++;
            }
        }
    }

    /**
     * Flips an edge satisfying {@link #canFlip(int, int)}, replacing it by the edge that joins the opposite vertices.
     *
     * @param u one end of the edge.
     * @param r other end of the edge.
     */
    void flip(final int u, final int r) {
        final var flip = new int[4];
        flipTriangles(u, r, flip);
        final var t1 = flip[0];
        final var t2 = flip[1];
        final var a = flip[2];
        final var b = flip[3];
        final var wedgeA = cornerWedges[cornerOf(t1, a)];
        final var wedgeB = cornerWedges[cornerOf(t2, b)];

        final var corner1 = cornerOf(t1, r);
        corners[corner1] = b;
        cornerWedges[corner1] = wedgeB;
        final var corner2 = cornerOf(t2, u);
        corners[corner2] = a;
        cornerWedges[corner2] = wedgeA;

        removeTriangle(r, t1);
        addTriangle(b, t1);
        removeTriangle(u, t2);
        addTriangle(a, t2);
        versions[u]++;
        versions[r]++;
        versions[a]++;
        versions[b]++;
    }

    /**
     * Builds a mesh with the current state. It has one vertex for every wedge in use, in increasing wedge order, and
     * the live triangles in their original order, keeping the order of their corners.
     *
     * @return a new mesh with the same kinds of attributes as the input one.
     */
    TriangleMesh3D toMesh() {
        final var wedgeVertices = new int[numberOfWedges];
        Arrays.fill(wedgeVertices, -1);
        for (var t = 0; t < alive.length; t++) {
            if (alive[t]) {
                for (var k = 0; k < 3; k++) {
                    wedgeVertices[cornerWedges[3 * t + k]] = corners[3 * t + k];
                }
            }
        }

        var vertices = 0;
        final var wedgeIndices = new int[numberOfWedges];
        for (var w = 0; w < numberOfWedges; w++) {
            if (wedgeVertices[w] >= 0) {
                wedgeIndices[w] = vertices++;
            }
        }

        final var indices = new int[3 * liveTriangles];
        final var groups = triangleGroups != null ? new int[liveTriangles] : null;
        var pos = 0;
        for (var t = 0; t < alive.length; t++) {
            if (alive[t]) {
                if (groups != null) {
                    groups[pos / 3] = triangleGroups[t];
                }
                for (var k = 0; k < 3; k++) {
                    indices[pos++] = wedgeIndices[cornerWedges[3 * t + k]];
                }
            }
        }

        final var coordinates = new double[3 * vertices];
        final var normals = hasNormals ? new double[TriangleMesh3D.NORMAL_COMPONENTS * vertices] : null;
        final var colors = colorComponents > 0 ? new float[colorComponents * vertices] : null;
        final var textureCoordinates = hasTextureCoordinates
                ? new float[TriangleMesh3D.TEXTURE_COMPONENTS * vertices] : null;
        final var textureCoordinates2 = hasTextureCoordinates2
                ? new float[TriangleMesh3D.TEXTURE_COMPONENTS * vertices] : null;
        final var extraAttributes = extraAttributeComponents > 0
                ? new float[extraAttributeComponents * vertices] : null;
        for (var w = 0; w < numberOfWedges; w++) {
            if (wedgeVertices[w] < 0) {
                continue;
            }
            final var v = wedgeIndices[w];
            System.arraycopy(positions, 3 * wedgeVertices[w], coordinates, 3 * v, 3);
            var offset = w * stride;
            if (normals != null) {
                System.arraycopy(attributes, offset, normals, TriangleMesh3D.NORMAL_COMPONENTS * v,
                        TriangleMesh3D.NORMAL_COMPONENTS);
                offset += TriangleMesh3D.NORMAL_COMPONENTS;
            }
            offset = writeFloats(offset, colors, v, colorComponents);
            offset = writeFloats(offset, textureCoordinates, v, TriangleMesh3D.TEXTURE_COMPONENTS);
            offset = writeFloats(offset, textureCoordinates2, v, TriangleMesh3D.TEXTURE_COMPONENTS);
            writeFloats(offset, extraAttributes, v, extraAttributeComponents);
        }

        final var result = new TriangleMesh3D(coordinates, indices, normals, colors, colorComponents,
                textureCoordinates, textureCoordinates2);
        result.setTriangleGroups(groups);
        result.setExtraAttributes(extraAttributes, extraAttributeComponents);
        return result;
    }

    /**
     * Computes, for each vertex, the sum of the areas of the kept triangles using it.
     *
     * @param mesh      mesh.
     * @param indices   indices of the mesh.
     * @param kept      triangles taken into account.
     * @param triangles number of values used in {@code kept}.
     * @return the sum of areas of each vertex.
     */
    private static double[] vertexAreas(final TriangleMesh3D mesh, final int[] indices, final int[] kept,
                                        final int triangles) {
        final var result = new double[mesh.getNumberOfVertices()];
        for (var t = 0; t < triangles; t++) {
            final var area = mesh.getTriangleArea(kept[t]);
            for (var k = 0; k < 3; k++) {
                result[indices[3 * kept[t] + k]] += area;
            }
        }
        return result;
    }

    /**
     * Copies the attributes of one input vertex.
     *
     * @param vertex              input vertex.
     * @param normals             input normals, or {@code null}.
     * @param colors              input colors, or {@code null}.
     * @param textureCoordinates  input texture coordinates, or {@code null}.
     * @param textureCoordinates2 input second texture coordinates, or {@code null}.
     * @param extraAttributes     input extra attributes, or {@code null}.
     * @param result              array of length {@link #stride} where the attributes are stored.
     */
    private void readAttributes(final int vertex, final double[] normals, final float[] colors,
                                final float[] textureCoordinates, final float[] textureCoordinates2,
                                final float[] extraAttributes, final double[] result) {
        var offset = 0;
        if (normals != null) {
            System.arraycopy(normals, TriangleMesh3D.NORMAL_COMPONENTS * vertex, result, offset,
                    TriangleMesh3D.NORMAL_COMPONENTS);
            offset += TriangleMesh3D.NORMAL_COMPONENTS;
        }
        offset = readFloats(vertex, colors, colorComponents, result, offset);
        offset = readFloats(vertex, textureCoordinates, TriangleMesh3D.TEXTURE_COMPONENTS, result, offset);
        offset = readFloats(vertex, textureCoordinates2, TriangleMesh3D.TEXTURE_COMPONENTS, result, offset);
        readFloats(vertex, extraAttributes, extraAttributeComponents, result, offset);
    }

    /**
     * Indicates whether a wedge has the given attributes ({@code -0.0} and {@code 0.0} are the same value).
     *
     * @param allAttributes attributes of the wedges.
     * @param wedge         wedge.
     * @param values        attributes to compare with.
     * @return {@code true} if all attributes are equal.
     */
    private boolean sameAttributes(final double[] allAttributes, final int wedge, final double[] values) {
        for (var i = 0; i < stride; i++) {
            if (Double.compare(allAttributes[wedge * stride + i] + 0.0, values[i] + 0.0) != 0) {
                return false;
            }
        }
        return true;
    }

    /**
     * Finds the boundary, seam and fixed vertices.
     *
     * @param lockBoundary whether boundary vertices are fixed.
     * @param lockSeams    whether seam vertices are fixed.
     */
    private void classify(final boolean lockBoundary, final boolean lockSeams) {
        final var vertices = valences.length;
        var maximumValence = 0;
        for (final var valence : valences) {
            maximumValence = Math.max(maximumValence, valence);
        }
        // data of the edges around the current vertex
        final var slots = new int[vertices];
        final var neighbors = new int[2 * maximumValence];
        final var edgeCounts = new int[2 * maximumValence];
        final var firstTriangles = new int[2 * maximumValence];
        final var seams = new boolean[2 * maximumValence];
        // union-find of the triangles around the current vertex
        final var parents = new int[maximumValence];
        final var wedgeMarks = new int[numberOfWedges];

        for (var v = 0; v < vertices; v++) {
            stamp++;
            var edges = 0;
            var wedges = 0;
            var fans = valences[v];
            for (var i = 0; i < valences[v]; i++) {
                parents[i] = i;
                final var t = vertexTriangles[v][i];
                final var wedge = cornerWedges[cornerOf(t, v)];
                if (wedgeMarks[wedge] != stamp) {
                    wedgeMarks[wedge] = stamp;
                    wedges++;
                }
                for (var k = 0; k < 3; k++) {
                    final var u = corners[3 * t + k];
                    if (u == v) {
                        continue;
                    }
                    if (marks[u] != stamp) {
                        marks[u] = stamp;
                        slots[u] = edges;
                        neighbors[edges] = u;
                        edgeCounts[edges] = 1;
                        firstTriangles[edges] = i;
                        seams[edges] = false;
                        edges++;
                    } else {
                        final var edge = slots[u];
                        edgeCounts[edge]++;
                        final var other = vertexTriangles[v][firstTriangles[edge]];
                        seams[edge] |= wedge != cornerWedges[cornerOf(other, v)]
                                || cornerWedges[3 * t + k] != cornerWedges[cornerOf(other, u)];
                        final var root1 = root(parents, i);
                        final var root2 = root(parents, firstTriangles[edge]);
                        if (root1 != root2) {
                            parents[root1] = root2;
                            fans--;
                        }
                    }
                }
            }

            var boundaryEdges = 0;
            var nonManifold = false;
            for (var edge = 0; edge < edges; edge++) {
                if (edgeCounts[edge] == 1) {
                    boundaryEdges++;
                } else if (edgeCounts[edge] > 2) {
                    nonManifold = true;
                } else if (seams[edge]) {
                    addSeamNeighbor(v, neighbors[edge]);
                }
            }

            boundary[v] = boundaryEdges > 0;
            final var seamCount = seamCounts[v];
            final var validSeam = seamCount == 0 ? wedges < 2
                    : seamCount == 2 && wedges == 2 && boundaryEdges == 0;
            fixed[v] = nonManifold || fans > 1 || boundaryEdges > 2 || !validSeam
                    || (lockBoundary && boundary[v]) || (lockSeams && seamCount > 0);
        }
    }

    /**
     * Merges the wedges of the ends of a collapsed edge, paired through the triangles of the edge.
     *
     * @param p      end of the edge that remains.
     * @param q      end of the edge that is removed.
     * @param shared triangles of the edge.
     * @param count  number of triangles of the edge.
     * @param t      interpolation parameter from {@code p} to {@code q}.
     */
    private void mergeWedges(final int p, final int q, final int[] shared, final int count, final double t) {
        final var a0 = cornerWedges[cornerOf(shared[0], p)];
        final var b0 = cornerWedges[cornerOf(shared[0], q)];
        final var a1 = count == 2 ? cornerWedges[cornerOf(shared[1], p)] : a0;
        final var b1 = count == 2 ? cornerWedges[cornerOf(shared[1], q)] : b0;

        interpolate(a0, b0, t);
        replaceWedge(p, q, b0, a0);
        if (a1 == a0) {
            replaceWedge(p, q, b1, a0);
        } else if (b1 == b0) {
            replaceWedge(p, q, a1, a0);
        } else {
            interpolate(a1, b1, t);
            replaceWedge(p, q, b1, a1);
        }
    }

    /**
     * Interpolates the attributes of two wedges into the first one. Interpolated normals are normalized.
     *
     * @param a wedge at parameter 0, where the result is stored.
     * @param b wedge at parameter 1.
     * @param t interpolation parameter.
     */
    private void interpolate(final int a, final int b, final double t) {
        if (t <= 0.0) {
            return;
        }
        final var offsetA = a * stride;
        final var offsetB = b * stride;
        if (t >= 1.0) {
            System.arraycopy(attributes, offsetB, attributes, offsetA, stride);
            return;
        }
        for (var i = 0; i < stride; i++) {
            attributes[offsetA + i] += t * (attributes[offsetB + i] - attributes[offsetA + i]);
        }
        if (hasNormals) {
            final var x = attributes[offsetA];
            final var y = attributes[offsetA + 1];
            final var z = attributes[offsetA + 2];
            final var length = Math.sqrt(x * x + y * y + z * z);
            if (length > 0.0) {
                attributes[offsetA] = x / length;
                attributes[offsetA + 1] = y / length;
                attributes[offsetA + 2] = z / length;
            }
        }
    }

    /**
     * Replaces a wedge in all the triangles around two vertices.
     *
     * @param p    first vertex.
     * @param q    second vertex.
     * @param from wedge to be replaced.
     * @param to   new wedge.
     */
    private void replaceWedge(final int p, final int q, final int from, final int to) {
        if (from == to) {
            return;
        }
        replaceWedge(p, from, to);
        replaceWedge(q, from, to);
    }

    /**
     * Replaces a wedge in all the triangles around one vertex.
     *
     * @param v    vertex.
     * @param from wedge to be replaced.
     * @param to   new wedge.
     */
    private void replaceWedge(final int v, final int from, final int to) {
        for (var i = 0; i < valences[v]; i++) {
            final var offset = 3 * vertexTriangles[v][i];
            for (var k = 0; k < 3; k++) {
                if (cornerWedges[offset + k] == from) {
                    cornerWedges[offset + k] = to;
                }
            }
        }
    }

    /**
     * Counts the vertices that are neighbors of both ends of an edge.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return number of common neighbors.
     */
    private int countCommonNeighbors(final int p, final int q) {
        stamp += 2;
        final var neighborOfP = stamp - 1;
        for (var i = 0; i < valences[p]; i++) {
            final var offset = 3 * vertexTriangles[p][i];
            for (var k = 0; k < 3; k++) {
                marks[corners[offset + k]] = neighborOfP;
            }
        }
        marks[p] = stamp;
        marks[q] = stamp;
        var count = 0;
        for (var i = 0; i < valences[q]; i++) {
            final var offset = 3 * vertexTriangles[q][i];
            for (var k = 0; k < 3; k++) {
                final var u = corners[offset + k];
                if (marks[u] == neighborOfP) {
                    marks[u] = stamp;
                    count++;
                }
            }
        }
        return count;
    }

    /**
     * Indicates whether there is a triangle with the given vertices.
     *
     * @param v first vertex.
     * @param a second vertex.
     * @param b third vertex.
     * @return {@code true} if there is such a triangle.
     */
    private boolean hasTriangle(final int v, final int a, final int b) {
        for (var i = 0; i < valences[v]; i++) {
            final var t = vertexTriangles[v][i];
            if (hasVertex(t, a) && hasVertex(t, b)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Gets the vertex of a triangle that is not an end of an edge.
     *
     * @param t triangle.
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return the opposite vertex.
     */
    private int opposite(final int t, final int p, final int q) {
        for (var k = 0; k < 3; k++) {
            final var v = corners[3 * t + k];
            if (v != p && v != q) {
                return v;
            }
        }
        throw new IllegalStateException("Degenerate triangle");
    }

    /**
     * Indicates whether a triangle goes from one vertex to another one in its winding order.
     *
     * @param t triangle.
     * @param u first vertex.
     * @param r second vertex.
     * @return {@code true} if {@code r} follows {@code u}.
     */
    private boolean isDirected(final int t, final int u, final int r) {
        return corners[3 * t + (cornerOf(t, u) - 3 * t + 1) % 3] == r;
    }

    /**
     * Gets the position in the corner arrays of a vertex of a triangle.
     *
     * @param t triangle.
     * @param v vertex of the triangle.
     * @return index of the corner.
     */
    private int cornerOf(final int t, final int v) {
        final var offset = 3 * t;
        if (corners[offset] == v) {
            return offset;
        }
        return corners[offset + 1] == v ? offset + 1 : offset + 2;
    }

    /**
     * Replaces a vertex of a triangle.
     *
     * @param t    triangle.
     * @param from vertex to be replaced.
     * @param to   new vertex.
     */
    private void replaceCorner(final int t, final int from, final int to) {
        corners[cornerOf(t, from)] = to;
    }

    /**
     * Appends a triangle to the list of a vertex.
     *
     * @param v vertex.
     * @param t triangle.
     */
    private void addTriangle(final int v, final int t) {
        if (valences[v] == vertexTriangles[v].length) {
            vertexTriangles[v] = Arrays.copyOf(vertexTriangles[v], 2 * valences[v] + 1);
        }
        vertexTriangles[v][valences[v]++] = t;
    }

    /**
     * Removes a triangle from the list of a vertex, keeping the order of the other ones.
     *
     * @param v vertex.
     * @param t triangle, which must be in the list.
     */
    private void removeTriangle(final int v, final int t) {
        final var list = vertexTriangles[v];
        var i = 0;
        while (list[i] != t) {
            i++;
        }
        System.arraycopy(list, i + 1, list, i, valences[v] - i - 1);
        valences[v]--;
    }

    /**
     * Appends a vertex to the seam neighbors of another one.
     *
     * @param v vertex whose list is modified.
     * @param u neighbor to be added.
     */
    private void addSeamNeighbor(final int v, final int u) {
        if (seamNeighbors[v] == null) {
            seamNeighbors[v] = new int[INITIAL_SEAM_CAPACITY];
        } else if (seamCounts[v] == seamNeighbors[v].length) {
            seamNeighbors[v] = Arrays.copyOf(seamNeighbors[v], 2 * seamCounts[v]);
        }
        seamNeighbors[v][seamCounts[v]++] = u;
    }

    /**
     * Removes a seam edge, if it exists.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     */
    private void removeSeamEdge(final int p, final int q) {
        removeSeamNeighbor(p, q);
        removeSeamNeighbor(q, p);
    }

    /**
     * Removes a vertex from the seam neighbors of another one, if it is there.
     *
     * @param v vertex whose list is modified.
     * @param u neighbor to be removed.
     */
    private void removeSeamNeighbor(final int v, final int u) {
        for (var i = 0; i < seamCounts[v]; i++) {
            if (seamNeighbors[v][i] == u) {
                System.arraycopy(seamNeighbors[v], i + 1, seamNeighbors[v], i, seamCounts[v] - i - 1);
                seamCounts[v]--;
                return;
            }
        }
    }

    /**
     * Copies float attributes of an input vertex.
     *
     * @param vertex     input vertex.
     * @param values     attribute of all input vertices, or {@code null}.
     * @param components number of components of the attribute.
     * @param result     array where values are stored.
     * @param offset     position of the array where the first value is stored.
     * @return position following the last stored value.
     */
    private static int readFloats(final int vertex, final float[] values, final int components,
                                  final double[] result, final int offset) {
        if (values == null) {
            return offset;
        }
        for (var i = 0; i < components; i++) {
            result[offset + i] = values[vertex * components + i];
        }
        return offset + components;
    }

    /**
     * Writes float attributes of a wedge into an output array.
     *
     * @param offset     position of the first value within the attributes.
     * @param result     output array, or {@code null} when the mesh does not have the attribute.
     * @param vertex     output vertex.
     * @param components number of components of the attribute.
     * @return position following the read values.
     */
    private int writeFloats(final int offset, final float[] result, final int vertex, final int components) {
        if (result == null) {
            return offset;
        }
        for (var i = 0; i < components; i++) {
            result[vertex * components + i] = (float) attributes[offset + i];
        }
        return offset + components;
    }

    /**
     * Finds the representative of an element of a union-find structure, shortening paths on the way.
     *
     * @param parents parent of each element.
     * @param element element.
     * @return representative of the set of the element.
     */
    private static int root(final int[] parents, final int element) {
        var current = element;
        while (parents[current] != current) {
            parents[current] = parents[parents[current]];
            current = parents[current];
        }
        return current;
    }

    /**
     * Key of a vertex position.
     *
     * @param x x coordinate.
     * @param y y coordinate.
     * @param z z coordinate.
     */
    private record PositionKey(double x, double y, double z) {
    }
}
