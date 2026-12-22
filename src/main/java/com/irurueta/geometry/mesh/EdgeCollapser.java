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
import java.util.Comparator;
import java.util.HashSet;
import java.util.PriorityQueue;
import java.util.Queue;
import java.util.Set;

/**
 * One run of {@link QuadricEdgeCollapseMeshSimplifier} over a {@link CollapseMesh}.
 * <p>
 * Edges are kept in a queue ordered by the quadric cost of their best placement, then by squared length, lower vertex,
 * higher vertex and placement rank, so that runs are deterministic. Entries of vertices that changed since they were
 * queued are ignored. When a placement is rejected, the edge is queued again with its next placement. Edges with no
 * placement left are remembered and queued again when their neighborhood changes. When the queue is empty and the
 * target has not been reached, edges of flat areas are flipped to reduce the number of triangles of vertices that are
 * stuck, and collapsing resumes.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be used from a single thread for performance reasons.
 */
final class EdgeCollapser {

    /**
     * Maximum number of placements tried for an edge: optimal position, both ends and middle point.
     */
    private static final int MAXIMUM_PLACEMENTS = 4;

    /**
     * Square of the maximum distance, in edge lengths, from the middle of an edge to its optimal position.
     */
    private static final double MAXIMUM_SQUARED_OPTIMAL_DISTANCE = 4.0;

    /**
     * Tolerance used to compare cosines of angles between normals.
     */
    private static final double ANGLE_TOLERANCE = 1e-12;

    /**
     * Number of triangles of a vertex that does not need flips to be collapsed.
     */
    private static final int UNSTUCK_VALENCE = 3;

    /**
     * Initial capacity of the buffers of triangles around an edge.
     */
    private static final int INITIAL_CAPACITY = 16;

    /**
     * Order of the queue.
     */
    private static final Comparator<Candidate> ORDER = Comparator.comparingDouble(Candidate::cost)
            .thenComparingDouble(Candidate::squaredLength)
            .thenComparingInt(Candidate::p)
            .thenComparingInt(Candidate::q)
            .thenComparingInt(Candidate::rank);

    /**
     * Simplifier being run.
     */
    private final QuadricEdgeCollapseMeshSimplifier simplifier;

    /**
     * Mesh being simplified.
     */
    private final CollapseMesh mesh;

    /**
     * Target number of triangles.
     */
    private final int target;

    /**
     * Number of triangles before simplifying.
     */
    private final int initialTriangles;

    /**
     * Tracker of the original vertices, or {@code null} when there is no maximum error.
     */
    private final CollapseErrorTracker tracker;

    /**
     * Tracker of the original boundary vertices, or {@code null} when there is no maximum error.
     */
    private final BoundaryErrorTracker boundaryTracker;

    /**
     * Quadrics of the vertices.
     */
    private final ErrorQuadrics quadrics;

    /**
     * Length of the diagonal of the bounding box of the mesh.
     */
    private final double diagonal;

    /**
     * Smallest accepted cosine of the angle turned by a normal.
     */
    private final double minimumCosine;

    /**
     * Queue of edges to be collapsed.
     */
    private final Queue<Candidate> queue = new PriorityQueue<>(ORDER);

    /**
     * Edges without any acceptable placement left. It is never iterated.
     */
    private final Set<Long> rejected = new HashSet<>();

    /**
     * Positions of the placements of the last evaluated edge, sorted by cost.
     */
    private final double[] placements = new double[3 * MAXIMUM_PLACEMENTS];

    /**
     * Costs of the placements of the last evaluated edge.
     */
    private final double[] costs = new double[MAXIMUM_PLACEMENTS];

    /**
     * Interpolation parameters of the placements of the last evaluated edge.
     */
    private final double[] parameters = new double[MAXIMUM_PLACEMENTS];

    /**
     * Number of placements of the last evaluated edge.
     */
    private int placementCount;

    /**
     * Position of one end of the last evaluated edge.
     */
    private final double[] start = new double[3];

    /**
     * Position of the other end of the last evaluated edge.
     */
    private final double[] end = new double[3];

    /**
     * Position of the placement being tried.
     */
    private final double[] position = new double[3];

    /**
     * Scratch normal before a change.
     */
    private final double[] previousNormal = new double[3];

    /**
     * Scratch normal after a change.
     */
    private final double[] newNormal = new double[3];

    /**
     * Triangles affected by the change being tried.
     */
    private int[] triangles = new int[INITIAL_CAPACITY];

    /**
     * Number of affected triangles.
     */
    private int triangleCount;

    /**
     * Triangles remaining after the change being tried.
     */
    private int[] survivors = new int[INITIAL_CAPACITY];

    /**
     * Number of remaining triangles.
     */
    private int survivorCount;

    /**
     * Corners of the remaining triangles after the change being tried.
     */
    private double[] corners = new double[INITIAL_CAPACITY * TriangleDistance.VALUES_PER_TRIANGLE];

    /**
     * Scratch corners of one triangle.
     */
    private final double[] triangleCorners = new double[TriangleDistance.VALUES_PER_TRIANGLE];

    /**
     * Constructor. Computes the quadrics and queues all edges.
     *
     * @param simplifier   simplifier being run, providing the options and receiving the progress.
     * @param mesh         mesh to be simplified.
     * @param target       target number of triangles.
     * @param maximumError maximum error, or {@code null} when there is none.
     * @throws MeshSimplifierCancelledException if the run is cancelled.
     */
    EdgeCollapser(final QuadricEdgeCollapseMeshSimplifier simplifier, final CollapseMesh mesh, final int target,
                  final Double maximumError) throws MeshSimplifierCancelledException {
        this.simplifier = simplifier;
        this.mesh = mesh;
        this.target = target;
        initialTriangles = mesh.liveTriangleCount();
        minimumCosine = Math.cos(simplifier.getMaximumNormalDeviation()) - ANGLE_TOLERANCE;
        tracker = maximumError != null ? new CollapseErrorTracker(mesh, maximumError) : null;
        boundaryTracker = maximumError != null ? new BoundaryErrorTracker(mesh, maximumError) : null;

        final var minimum = new double[3];
        final var maximum = new double[3];
        Arrays.fill(minimum, Double.POSITIVE_INFINITY);
        Arrays.fill(maximum, Double.NEGATIVE_INFINITY);
        for (var v = 0; v < mesh.vertexCount(); v++) {
            if (mesh.valence(v) > 0) {
                mesh.position(v, position);
                for (var axis = 0; axis < 3; axis++) {
                    minimum[axis] = Math.min(minimum[axis], position[axis]);
                    maximum[axis] = Math.max(maximum[axis], position[axis]);
                }
            }
        }
        final var used = initialTriangles > 0;
        diagonal = used ? Math.hypot(Math.hypot(maximum[0] - minimum[0], maximum[1] - minimum[1]),
                maximum[2] - minimum[2]) : 0.0;
        quadrics = new ErrorQuadrics(mesh.vertexCount(),
                used ? 0.5 * (minimum[0] + maximum[0]) : 0.0,
                used ? 0.5 * (minimum[1] + maximum[1]) : 0.0,
                used ? 0.5 * (minimum[2] + maximum[2]) : 0.0);
        addQuadrics(simplifier.getBoundaryWeight());
        reportProgress();

        for (var v = 0; v < mesh.vertexCount(); v++) {
            for (final var u : mesh.neighbors(v)) {
                if (u > v) {
                    push(v, u, 0);
                }
            }
            reportProgress();
        }
    }

    /**
     * Collapses edges until the target is reached or no more triangles can be removed.
     *
     * @throws MeshSimplifierCancelledException if the run is cancelled.
     */
    void run() throws MeshSimplifierCancelledException {
        collapseQueued();
        while (mesh.liveTriangleCount() > target) {
            final var previous = mesh.liveTriangleCount();
            if (!flipStuckVertices()) {
                return;
            }
            collapseQueued();
            if (mesh.liveTriangleCount() == previous) {
                return;
            }
        }
    }

    /**
     * Collapses queued edges until the target is reached or the queue is empty.
     *
     * @throws MeshSimplifierCancelledException if the run is cancelled.
     */
    private void collapseQueued() throws MeshSimplifierCancelledException {
        while (mesh.liveTriangleCount() > target && !queue.isEmpty()) {
            reportProgress();
            final var candidate = queue.poll();
            if (mesh.version(candidate.p()) == candidate.versionP()
                    && mesh.version(candidate.q()) == candidate.versionQ()) {
                tryCollapse(candidate);
            }
        }
    }

    /**
     * Collapses the edge of a candidate if its placement is accepted. Otherwise, queues its next placement or
     * remembers the edge as rejected.
     *
     * @param candidate queued edge.
     */
    private void tryCollapse(final Candidate candidate) {
        final var p = candidate.p();
        final var q = candidate.q();
        if (!mesh.canCollapse(p, q) || (simplifier.isSeamsLocked() && removesSeamSide(p, q))) {
            rejected.add(key(p, q));
            return;
        }
        computePlacements(p, q);
        final var rank = candidate.rank();
        if (rank >= placementCount) {
            rejected.add(key(p, q));
            return;
        }
        System.arraycopy(placements, 3 * rank, position, 0, 3);
        final var parameter = parameters[rank];

        if (!keepsNormals(p, q) || !keepsMaximumError(p, q)) {
            push(p, q, rank + 1);
            return;
        }

        mesh.collapse(p, q, position, parameter);
        quadrics.add(p, q);
        if (tracker != null) {
            tracker.commit();
            boundaryTracker.commit(p, q);
        }
        requeueAfterCollapse(p);
    }

    /**
     * Checks that moving both ends of an edge to {@link #position} keeps the original vertices within the maximum error
     * of the surface, and the original boundary vertices within the maximum error of the boundary.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return {@code true} if there is no maximum error or it is not exceeded.
     */
    private boolean keepsMaximumError(final int p, final int q) {
        return tracker == null || (boundaryTracker.test(p, q, position)
                && tracker.test(triangles, triangleCount, survivors, corners, survivorCount));
    }

    /**
     * Indicates whether collapsing an edge would leave a seam edge with the triangles of only one of its sides. This
     * happens when the edge next to the seam edge, within a removed triangle, is on a boundary, so that no other
     * triangle takes the place of the removed one.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return {@code true} if a side of a seam edge would be lost.
     */
    private boolean removesSeamSide(final int p, final int q) {
        for (var i = 0; i < mesh.valence(p); i++) {
            final var t = mesh.vertexTriangle(p, i);
            if (!mesh.hasVertex(t, q)) {
                continue;
            }
            final var opposite = mesh.vertex(t, 0) + mesh.vertex(t, 1) + mesh.vertex(t, 2) - p - q;
            if (mesh.isSeamEdge(p, opposite) && mesh.edgeTriangleCount(q, opposite) == 1
                    || mesh.isSeamEdge(q, opposite) && mesh.edgeTriangleCount(p, opposite) == 1) {
                return true;
            }
        }
        return false;
    }

    /**
     * Gathers the triangles affected by moving both ends of an edge to {@link #position}, and checks that the
     * surviving ones neither become degenerate nor turn too much.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return {@code true} if all surviving triangles are acceptable.
     */
    private boolean keepsNormals(final int p, final int q) {
        final var size = mesh.valence(p) + mesh.valence(q);
        ensureCapacity(size);
        triangleCount = 0;
        survivorCount = 0;
        for (var i = 0; i < mesh.valence(p); i++) {
            final var t = mesh.vertexTriangle(p, i);
            triangles[triangleCount++] = t;
            if (!mesh.hasVertex(t, q) && !addSurvivor(t, p)) {
                return false;
            }
        }
        for (var i = 0; i < mesh.valence(q); i++) {
            final var t = mesh.vertexTriangle(q, i);
            if (!mesh.hasVertex(t, p)) {
                triangles[triangleCount++] = t;
                if (!addSurvivor(t, q)) {
                    return false;
                }
            }
        }
        return true;
    }

    /**
     * Adds a surviving triangle whose given vertex moves to {@link #position}. A triangle which is already degenerate
     * must remain so, because it has no normal to tell which side it should face.
     *
     * @param t           triangle.
     * @param movedVertex vertex of the triangle that moves.
     * @return {@code false} if the triangle would become degenerate, stop being so or turn too much.
     */
    private boolean addSurvivor(final int t, final int movedVertex) {
        final var previousArea = mesh.normal(t, -1, null, previousNormal);
        final var area = mesh.normal(t, movedVertex, position, newNormal);
        if (previousArea > 0.0 ? area <= 0.0 || cosine() < minimumCosine : area > 0.0) {
            return false;
        }
        store(t, movedVertex, position);
        return true;
    }

    /**
     * Stores a surviving triangle and its new corners.
     *
     * @param t           triangle.
     * @param movedVertex vertex of the triangle that is replaced.
     * @param newPosition new position of that corner.
     */
    private void store(final int t, final int movedVertex, final double[] newPosition) {
        mesh.triangleCoordinates(t, movedVertex, newPosition, triangleCorners);
        System.arraycopy(triangleCorners, 0, corners, survivorCount * TriangleDistance.VALUES_PER_TRIANGLE,
                TriangleDistance.VALUES_PER_TRIANGLE);
        survivors[survivorCount++] = t;
    }

    /**
     * Makes room in the buffers of affected triangles.
     *
     * @param size number of triangles.
     */
    private void ensureCapacity(final int size) {
        if (size > triangles.length) {
            triangles = new int[2 * size];
            survivors = new int[2 * size];
            corners = new double[2 * size * TriangleDistance.VALUES_PER_TRIANGLE];
        }
    }

    /**
     * Gets the cosine of the angle between the previous and the new normal.
     *
     * @return dot product of both normals.
     */
    private double cosine() {
        return previousNormal[0] * newNormal[0] + previousNormal[1] * newNormal[1]
                + previousNormal[2] * newNormal[2];
    }

    /**
     * Queues the edges of the vertex resulting from a collapse, and the rejected edges of its neighbors.
     *
     * @param p vertex resulting from the collapse.
     */
    private void requeueAfterCollapse(final int p) {
        final var ring = mesh.neighbors(p);
        for (final var u : ring) {
            rejected.remove(key(p, u));
            push(p, u, 0);
        }
        for (final var u : ring) {
            requeueRejected(u);
        }
    }

    /**
     * Queues again the rejected edges of a vertex.
     *
     * @param v vertex.
     */
    private void requeueRejected(final int v) {
        if (rejected.isEmpty()) {
            return;
        }
        for (final var u : mesh.neighbors(v)) {
            if (rejected.remove(key(v, u))) {
                push(v, u, 0);
            }
        }
    }

    /**
     * Queues an edge with one of its placements.
     *
     * @param first  one end of the edge.
     * @param second other end of the edge.
     * @param rank   placement, from the one with the lowest cost.
     */
    private void push(final int first, final int second, final int rank) {
        final var p = Math.min(first, second);
        final var q = Math.max(first, second);
        computePlacements(p, q);
        if (rank >= placementCount) {
            rejected.add(key(p, q));
            return;
        }
        final var x = end[0] - start[0];
        final var y = end[1] - start[1];
        final var z = end[2] - start[2];
        queue.add(new Candidate(costs[rank], x * x + y * y + z * z, p, q, mesh.version(p), mesh.version(q), rank));
    }

    /**
     * Computes the placements of an edge, sorted by cost. There are none when the edge must not be collapsed.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     */
    private void computePlacements(final int p, final int q) {
        placementCount = 0;
        mesh.position(p, start);
        mesh.position(q, end);
        final var seamP = mesh.isSeam(p);
        final var seamQ = mesh.isSeam(q);
        if (seamP && seamQ && !mesh.isSeamEdge(p, q)) {
            return;
        }
        final var fixedP = mesh.isFixed(p) || (seamP && !seamQ);
        final var fixedQ = mesh.isFixed(q) || (seamQ && !seamP);
        if (fixedP && fixedQ) {
            return;
        }

        final var noise = quadrics.noiseThreshold(p, q, diagonal);
        if (fixedP) {
            addPlacement(p, q, noise, start[0], start[1], start[2], 0.0);
        } else if (fixedQ) {
            addPlacement(p, q, noise, end[0], end[1], end[2], 1.0);
        } else {
            addOptimalPlacement(p, q, noise);
            addPlacement(p, q, noise, start[0], start[1], start[2], 0.0);
            addPlacement(p, q, noise, end[0], end[1], end[2], 1.0);
            addPlacement(p, q, noise, 0.5 * (start[0] + end[0]), 0.5 * (start[1] + end[1]),
                    0.5 * (start[2] + end[2]), 0.5);
        }
    }

    /**
     * Adds the optimal position of an edge, when it is defined and close enough to the edge.
     *
     * @param p     one end of the edge.
     * @param q     other end of the edge.
     * @param noise cost below which a cost is zero.
     */
    private void addOptimalPlacement(final int p, final int q, final double noise) {
        final var optimal = new double[3];
        if (!quadrics.optimalPosition(p, q, optimal)) {
            return;
        }
        var squaredLength = 0.0;
        var squaredDistance = 0.0;
        var projection = 0.0;
        for (var axis = 0; axis < 3; axis++) {
            final var edge = end[axis] - start[axis];
            final var offset = optimal[axis] - 0.5 * (start[axis] + end[axis]);
            squaredLength += edge * edge;
            squaredDistance += offset * offset;
            projection += (optimal[axis] - start[axis]) * edge;
        }
        if (squaredDistance <= MAXIMUM_SQUARED_OPTIMAL_DISTANCE * squaredLength) {
            addPlacement(p, q, noise, optimal[0], optimal[1], optimal[2],
                    Math.max(0.0, Math.min(1.0, projection / squaredLength)));
        }
    }

    /**
     * Inserts a placement after those with a lower or equal cost.
     *
     * @param p         one end of the edge.
     * @param q         other end of the edge.
     * @param noise     cost below which a cost is zero.
     * @param x         x coordinate of the placement.
     * @param y         y coordinate of the placement.
     * @param z         z coordinate of the placement.
     * @param parameter interpolation parameter of the placement along the edge.
     */
    private void addPlacement(final int p, final int q, final double noise, final double x, final double y,
                              final double z, final double parameter) {
        var cost = quadrics.cost(p, q, x, y, z);
        if (cost <= noise) {
            cost = 0.0;
        }
        var i = placementCount;
        while (i > 0 && costs[i - 1] > cost) {
            costs[i] = costs[i - 1];
            parameters[i] = parameters[i - 1];
            System.arraycopy(placements, 3 * (i - 1), placements, 3 * i, 3);
            i--;
        }
        costs[i] = cost;
        parameters[i] = parameter;
        placements[3 * i] = x;
        placements[3 * i + 1] = y;
        placements[3 * i + 2] = z;
        placementCount++;
    }

    /**
     * Adds to the quadrics the planes of the triangles, weighted by their area, and the penalty planes of boundary and
     * seam edges.
     *
     * @param boundaryWeight weight of the penalty planes.
     */
    private void addQuadrics(final double boundaryWeight) {
        final var normal = new double[3];
        final var corner = new double[TriangleDistance.VALUES_PER_TRIANGLE];
        for (var t = 0; t < mesh.triangleCount(); t++) {
            final var area = 0.5 * mesh.normal(t, -1, null, normal);
            if (area <= 0.0) {
                continue;
            }
            mesh.triangleCoordinates(t, -1, null, corner);
            for (var k = 0; k < 3; k++) {
                final var v = mesh.vertex(t, k);
                quadrics.addPlane(v, normal[0], normal[1], normal[2], corner[0], corner[1], corner[2], area);
            }
            for (var k = 0; k < 3; k++) {
                final var p = mesh.vertex(t, k);
                final var q = mesh.vertex(t, (k + 1) % 3);
                if (mesh.edgeTriangleCount(p, q) == 1 || mesh.isSeamEdge(p, q)) {
                    addPenalty(p, q, normal, boundaryWeight);
                }
            }
        }
    }

    /**
     * Adds to both ends of an edge the plane containing it which is perpendicular to one of its triangles, weighted by
     * the squared length of the edge.
     *
     * @param p      one end of the edge.
     * @param q      other end of the edge.
     * @param normal unit normal of the triangle.
     * @param weight weight of the penalty.
     */
    private void addPenalty(final int p, final int q, final double[] normal, final double weight) {
        mesh.position(p, start);
        mesh.position(q, end);
        final var ex = end[0] - start[0];
        final var ey = end[1] - start[1];
        final var ez = end[2] - start[2];
        final var x = ey * normal[2] - ez * normal[1];
        final var y = ez * normal[0] - ex * normal[2];
        final var z = ex * normal[1] - ey * normal[0];
        final var length = Math.sqrt(x * x + y * y + z * z);
        final var penalty = weight * (ex * ex + ey * ey + ez * ez);
        quadrics.addPlane(p, x / length, y / length, z / length, start[0], start[1], start[2], penalty);
        quadrics.addPlane(q, x / length, y / length, z / length, start[0], start[1], start[2], penalty);
    }

    /**
     * Flips edges of the vertices that are inside flat areas and have many triangles, and queues the affected edges.
     *
     * @return {@code true} if any edge has been flipped.
     * @throws MeshSimplifierCancelledException if the run is cancelled.
     */
    private boolean flipStuckVertices() throws MeshSimplifierCancelledException {
        final var changed = new boolean[mesh.vertexCount()];
        var result = false;
        for (var u = 0; u < mesh.vertexCount(); u++) {
            reportProgress();
            if (isStuck(u)) {
                result |= flipEdges(u, changed);
            }
        }

        for (var v = 0; v < changed.length; v++) {
            if (changed[v]) {
                requeueAfterFlips(v, changed);
            }
        }
        return result;
    }

    /**
     * Indicates whether a vertex can be helped by flipping its edges.
     *
     * @param u vertex.
     * @return {@code true} if the vertex is free, inside a flat area and has more than three triangles.
     */
    private boolean isStuck(final int u) {
        if (mesh.valence(u) <= UNSTUCK_VALENCE || mesh.isFixed(u) || mesh.isBoundary(u) || mesh.isSeam(u)) {
            return false;
        }
        mesh.normal(mesh.vertexTriangle(u, 0), -1, null, previousNormal);
        for (var i = 1; i < mesh.valence(u); i++) {
            mesh.normal(mesh.vertexTriangle(u, i), -1, null, newNormal);
            if (cosine() < 1.0 - ANGLE_TOLERANCE) {
                return false;
            }
        }
        return true;
    }

    /**
     * Flips edges of a vertex while it has more than three triangles and any flip is acceptable.
     *
     * @param u       vertex.
     * @param changed where the vertices of the flipped edges are marked.
     * @return {@code true} if any edge has been flipped.
     */
    private boolean flipEdges(final int u, final boolean[] changed) {
        var result = false;
        var flipped = true;
        while (flipped && mesh.valence(u) > UNSTUCK_VALENCE) {
            flipped = false;
            for (final var r : mesh.neighbors(u)) {
                if (mesh.valence(u) > UNSTUCK_VALENCE && tryFlip(u, r, changed)) {
                    flipped = true;
                    result = true;
                }
            }
        }
        return result;
    }

    /**
     * Flips an edge if it keeps a valid surface within the maximum error.
     *
     * @param u       one end of the edge.
     * @param r       other end of the edge.
     * @param changed where the vertices of a flipped edge are marked.
     * @return {@code true} if the edge has been flipped.
     */
    private boolean tryFlip(final int u, final int r, final boolean[] changed) {
        if (!mesh.canFlip(u, r)) {
            return false;
        }
        final var flip = new int[4];
        mesh.flipTriangles(u, r, flip);
        final var a = flip[2];
        final var b = flip[3];
        survivorCount = 0;
        mesh.position(b, position);
        if (!addFlipped(flip[0], r)) {
            return false;
        }
        mesh.position(a, position);
        if (!addFlipped(flip[1], u)) {
            return false;
        }
        triangles[0] = flip[0];
        triangles[1] = flip[1];
        triangleCount = 2;
        if (tracker != null && !tracker.test(triangles, triangleCount, survivors, corners, survivorCount)) {
            return false;
        }

        mesh.flip(u, r);
        if (tracker != null) {
            tracker.commit();
        }
        changed[u] = true;
        changed[r] = true;
        changed[a] = true;
        changed[b] = true;
        return true;
    }

    /**
     * Adds one of the triangles resulting from a flip, whose replaced vertex goes to {@link #position}.
     *
     * @param t        triangle.
     * @param replaced vertex of the triangle that is replaced.
     * @return {@code false} if the new triangle would be degenerate or turned.
     */
    private boolean addFlipped(final int t, final int replaced) {
        mesh.normal(t, -1, null, previousNormal);
        final var area = mesh.normal(t, replaced, position, newNormal);
        if (area <= 0.0 || cosine() <= 0.0 || cosine() < minimumCosine) {
            return false;
        }
        store(t, replaced, position);
        return true;
    }

    /**
     * Queues the edges of a vertex changed by flips, and the rejected edges of its neighbors.
     *
     * @param v       changed vertex.
     * @param changed changed vertices, whose common edges are queued only once.
     */
    private void requeueAfterFlips(final int v, final boolean[] changed) {
        final var ring = mesh.neighbors(v);
        for (final var u : ring) {
            if (!changed[u] || v < u) {
                rejected.remove(key(v, u));
                push(v, u, 0);
            }
        }
        for (final var u : ring) {
            if (!changed[u]) {
                requeueRejected(u);
            }
        }
    }

    /**
     * Notifies the fraction of triangles removed towards the target, and stops the run if it has been cancelled.
     *
     * @throws MeshSimplifierCancelledException if the run has been cancelled.
     */
    private void reportProgress() throws MeshSimplifierCancelledException {
        final var removable = initialTriangles - target;
        simplifier.notifyProgress(removable > 0
                ? (double) (initialTriangles - mesh.liveTriangleCount()) / removable : 0.0);
    }

    /**
     * Gets the key of an edge.
     *
     * @param p one end of the edge.
     * @param q other end of the edge.
     * @return a value identifying the edge regardless of the order of its ends.
     */
    private static long key(final int p, final int q) {
        return ((long) Math.min(p, q) << Integer.SIZE) | Math.max(p, q);
    }

    /**
     * A queued edge.
     *
     * @param cost          cost of the placement.
     * @param squaredLength squared length of the edge.
     * @param p             lower vertex of the edge.
     * @param q             higher vertex of the edge.
     * @param versionP      version of {@code p} when queued.
     * @param versionQ      version of {@code q} when queued.
     * @param rank          rank of the placement.
     */
    private record Candidate(double cost, double squaredLength, int p, int q, int versionP, int versionQ,
                             int rank) {
    }
}
