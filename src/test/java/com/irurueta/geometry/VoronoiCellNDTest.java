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
package com.irurueta.geometry;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link VoronoiCellND}.
 */
class VoronoiCellNDTest {

    private static final long SEED = 123456789L;

    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(1e-9, VoronoiCellND.DEFAULT_THRESHOLD);
    }

    @Test
    void getters_whenCellOfCentreSite_returnExpectedValues() throws Exception {
        final var diagram = diagram();
        final var cell = diagram.getCell(4);

        assertEquals(4, cell.getSiteIndex());
        assertSame(diagram.getSites().get(4), cell.getSite());
        assertTrue(cell.isBounded());
        assertEquals(List.of(0, 1, 2, 3), cell.getNeighbors());
        assertEquals(4, cell.getNeighborSites().size());
        assertSame(diagram.getSites().get(0), cell.getNeighborSites().getFirst());
        assertEquals(cell.getVertexIndices().size(), cell.getVertices().size());
        for (var k = 0; k < cell.getVertexIndices().size(); k++) {
            assertArrayEquals(diagram.getVertices().get(cell.getVertexIndices().get(k)), cell.getVertices().get(k));
        }
        // the cell of the centre is the diamond with vertices (0.5, 0), (1, 0.5), (0.5, 1) and (0, 0.5)
        assertEquals(4, cell.getVertices().size());
    }

    @Test
    void getters_whenListsAreModified_cellIsNotAffected() throws Exception {
        final var cell = diagram().getCell(4);

        assertThrows(UnsupportedOperationException.class, () -> cell.getNeighbors().clear());
        assertThrows(UnsupportedOperationException.class, () -> cell.getVertexIndices().clear());
        cell.getNeighborSites().clear();
        assertEquals(4, cell.getNeighborSites().size());
        final var vertices = cell.getVertices();
        final var value = vertices.getFirst()[0];
        vertices.getFirst()[0] = value + 100.0;
        assertEquals(value, cell.getVertices().getFirst()[0]);
        assertNotSame(vertices, cell.getVertices());
    }

    @Test
    void isBounded_whenCornerSite_returnsFalse() throws Exception {
        assertFalse(diagram().getCell(0).isBounded());
    }

    @Test
    void isInside_whenPointsAreInsideOutsideOrOnBoundary_returnsExpectedResult() throws Exception {
        final var cell = diagram().getCell(4);

        assertTrue(cell.isInside(point(0.5, 0.5)));
        assertTrue(cell.isInside(point(0.6, 0.55)));
        // on the boundary (bisector between centre and (0, 0))
        assertTrue(cell.isInside(point(0.25, 0.25)));
        assertFalse(cell.isInside(point(0.2, 0.2)));
        assertTrue(cell.isInside(point(0.2, 0.2), 0.2));
        assertFalse(cell.isInside(point(5, 5)));
    }

    @Test
    void isInside_whenCellIsUnbounded_acceptsFarPointsInItsRegion() throws Exception {
        final var cell = diagram().getCell(0);

        assertTrue(cell.isInside(point(-10, -10)));
        assertFalse(cell.isInside(point(10, 10)));
    }

    @Test
    void isInside_whenInvalidArguments_throwsIllegalArgumentException() throws Exception {
        final var cell = diagram().getCell(4);
        final var origin = point(0, 0);

        assertThrows(IllegalArgumentException.class, () -> cell.isInside(origin, -1.0));
        assertThrows(IllegalArgumentException.class, () -> cell.isInside(null));
        assertThrows(IllegalArgumentException.class, () -> cell.isInside(point(0, 0, 0)));
        assertThrows(IllegalArgumentException.class, () -> cell.isInside(point(Double.NaN, 0)));
    }

    @Test
    void constants_whenAccessed_haveClipLimit() {
        assertEquals(5_000_000, VoronoiCellND.MAX_CLIP_SUBSETS);
    }

    @Test
    void getVolume_whenCellIsUnbounded_returnsInfinity() throws Exception {
        assertEquals(Double.POSITIVE_INFINITY, diagram().getCell(0).getVolume());
    }

    @Test
    void getVolume_whenCentreCellOfSquare_returnsHalf() throws Exception {
        assertEquals(0.5, diagram().getCell(4).getVolume(), 1e-9);
    }

    @Test
    void getVolume_when2DRandomSites_matchesVoronoiCell2DArea() throws Exception {
        final var random = new Random(SEED);
        final var sites2D = new ArrayList<Point2D>();
        final var sitesND = new ArrayList<PointND>();
        for (var i = 0; i < 40; i++) {
            final var x = random.nextDouble();
            final var y = random.nextDouble();
            sites2D.add(new InhomogeneousPoint2D(x, y));
            sitesND.add(point(x, y));
        }
        final var expected = new VoronoiDiagram2D(sites2D);
        final var diagram = new VoronoiDiagramND<>(sitesND);

        var bounded = 0;
        for (var i = 0; i < sitesND.size(); i++) {
            final var cell = diagram.getCell(i);
            assertEquals(expected.getCell(i).isBounded(), cell.isBounded());
            if (cell.isBounded()) {
                bounded++;
                assertEquals(expected.getCell(i).getArea(), cell.getVolume(), 1e-9);
            }
        }
        assertTrue(bounded > 0);
    }

    @Test
    void getVolume_when3DRandomSites_matchesVoronoiCell3DVolume() throws Exception {
        final var random = new Random(SEED);
        final var sites3D = new ArrayList<Point3D>();
        final var sitesND = new ArrayList<PointND>();
        for (var i = 0; i < 60; i++) {
            final var x = random.nextDouble();
            final var y = random.nextDouble();
            final var z = random.nextDouble();
            sites3D.add(new InhomogeneousPoint3D(x, y, z));
            sitesND.add(point(x, y, z));
        }
        final var expected = new VoronoiDiagram3D(sites3D);
        final var diagram = new VoronoiDiagramND<>(sitesND);

        var bounded = 0;
        for (var i = 0; i < sitesND.size(); i++) {
            final var cell = diagram.getCell(i);
            if (cell.isBounded()) {
                bounded++;
                assertEquals(expected.getCell(i).getVolume(), cell.getVolume(), 1e-9);
            }
        }
        assertTrue(bounded > 0);
    }

    @Test
    void getVolume_when4DGrid_returnsOneForCentreCell() throws Exception {
        final var sites = grid(3, 4);
        final var diagram = new VoronoiDiagramND<>(sites);

        // centre site (1, 1, 1, 1) has index 1 + 3 + 9 + 27 = 40
        final var cell = diagram.getCell(40);
        assertTrue(cell.isBounded());
        assertEquals(1.0, cell.getVolume(), 1e-9);
    }

    @Test
    void clip_whenBoxIsNull_throwsIllegalArgumentException() throws Exception {
        final var cell = diagram().getCell(4);

        assertThrows(IllegalArgumentException.class, () -> cell.clip(null));
    }

    @Test
    void clip_whenBoxIsInvalid_throwsIllegalArgumentException() throws Exception {
        final var cell = diagram().getCell(4);
        final var wrongDimensions = new BoxND(new double[]{0, 0, 0}, new double[]{1, 1, 1});
        final var inverted = new BoxND(new double[]{1, 0}, new double[]{0, 1});
        final var notFinite = new BoxND(new double[]{0, 0}, new double[]{Double.NaN, 1});

        assertThrows(IllegalArgumentException.class, () -> cell.clip(wrongDimensions));
        assertThrows(IllegalArgumentException.class, () -> cell.clip(inverted));
        assertThrows(IllegalArgumentException.class, () -> cell.clip(notFinite));
    }

    @Test
    void clip_whenTooManySubsets_throwsIllegalArgumentException() throws Exception {
        final var random = new Random(SEED);
        final var sites = new ArrayList<PointND>();
        for (var i = 0; i < 20; i++) {
            final var coordinates = new double[8];
            for (var j = 0; j < 8; j++) {
                coordinates[j] = random.nextDouble();
            }
            sites.add(point(coordinates));
        }
        final var diagram = new VoronoiDiagramND<>(sites);
        final var box = new BoxND(new double[8], new double[]{1, 1, 1, 1, 1, 1, 1, 1});

        final var cell = diagram.getCell(0);
        assertTrue(cell.getNeighbors().size() + 16 >= 33);
        assertThrows(IllegalArgumentException.class, () -> cell.clip(box));
    }

    @Test
    void clip_whenUnboundedCell_returnsBoundedPolytopeInsideBox() throws Exception {
        final var cell = diagram().getCell(0);
        final var clipped = cell.clip(new BoxND(new double[]{-1, -1}, new double[]{2, 2}));

        assertFalse(clipped.isEmpty());
        // cell of the corner (0, 0): x <= 0.5, y <= 0.5, x + y <= 0.5 within [-1, 2]^2
        assertEquals(5, clipped.vertices().size());
        assertEquals(1.5 * 1.5 - 0.5 * 0.5 * 0.5, clipped.getVolume(), 1e-9);
        for (final var vertex : clipped.vertices()) {
            for (final var halfSpace : clipped.halfSpaces()) {
                assertEquals(3, halfSpace.length);
                final var value = halfSpace[0] * vertex[0] + halfSpace[1] * vertex[1] - halfSpace[2];
                assertTrue(value <= 1e-9);
            }
        }
        assertEquals(5, clipped.halfSpaces().size());
    }

    @Test
    void clip_whenBoxDoesNotIntersectCell_returnsEmptyCell() throws Exception {
        final var clipped = diagram().getCell(0).clip(new BoxND(new double[]{5, 5}, new double[]{6, 6}));

        assertTrue(clipped.isEmpty());
        assertTrue(clipped.vertices().isEmpty());
        assertEquals(0.0, clipped.getVolume());
    }

    @Test
    void clip_whenBoxIsDegenerate_returnsEmptyCell() throws Exception {
        final var clipped = diagram().getCell(4).clip(new BoxND(new double[]{0.5, 0}, new double[]{0.5, 1}));

        assertTrue(clipped.isEmpty());
        assertEquals(0.0, clipped.getVolume());
    }

    @Test
    void clip_when2DRandomSites_matchesVoronoiCell2DClip() throws Exception {
        final var random = new Random(SEED);
        final var sites2D = new ArrayList<Point2D>();
        final var sitesND = new ArrayList<PointND>();
        for (var i = 0; i < 30; i++) {
            final var x = random.nextDouble();
            final var y = random.nextDouble();
            sites2D.add(new InhomogeneousPoint2D(x, y));
            sitesND.add(point(x, y));
        }
        final var expected = new VoronoiDiagram2D(sites2D);
        final var diagram = new VoronoiDiagramND<>(sitesND);
        final var box2D = new Box2D(new InhomogeneousPoint2D(0.2, 0.1), new InhomogeneousPoint2D(0.9, 0.8));
        final var boxND = new BoxND(new double[]{0.2, 0.1}, new double[]{0.9, 0.8});

        for (var i = 0; i < sitesND.size(); i++) {
            final var polygon = expected.getCell(i).clip(box2D);
            final var clipped = diagram.getCell(i).clip(boxND);
            if (polygon == null) {
                assertTrue(clipped.isEmpty());
            } else {
                assertFalse(clipped.isEmpty());
                assertEquals(polygon.getArea(), clipped.getVolume(), 1e-9);
                assertEquals(polygon.getVertices().size(), clipped.vertices().size());
            }
        }
    }

    @Test
    void clip_when3DRandomSites_matchesVoronoiCell3DClip() throws Exception {
        final var random = new Random(SEED);
        final var sites3D = new ArrayList<Point3D>();
        final var sitesND = new ArrayList<PointND>();
        for (var i = 0; i < 25; i++) {
            final var x = random.nextDouble();
            final var y = random.nextDouble();
            final var z = random.nextDouble();
            sites3D.add(new InhomogeneousPoint3D(x, y, z));
            sitesND.add(point(x, y, z));
        }
        final var expected = new VoronoiDiagram3D(sites3D);
        final var diagram = new VoronoiDiagramND<>(sitesND);
        final var box3D = new Box3D(new InhomogeneousPoint3D(0.1, 0.2, 0.0), new InhomogeneousPoint3D(0.8, 0.9, 0.7));
        final var boxND = new BoxND(new double[]{0.1, 0.2, 0.0}, new double[]{0.8, 0.9, 0.7});

        for (var i = 0; i < sitesND.size(); i++) {
            final var faces = expected.getCell(i).clip(box3D);
            final var clipped = diagram.getCell(i).clip(boxND);
            if (faces == null) {
                assertTrue(clipped.isEmpty());
            } else {
                assertFalse(clipped.isEmpty());
                assertEquals(polyhedronVolume(faces), clipped.getVolume(), 1e-9);
            }
        }
    }

    @Test
    void clippedCell_whenListsAreModified_cellIsNotAffected() {
        final var vertices = new ArrayList<double[]>();
        vertices.add(new double[]{0, 0});
        vertices.add(new double[]{1, 0});
        vertices.add(new double[]{0, 1});
        final var halfSpaces = new ArrayList<double[]>();
        halfSpaces.add(new double[]{1, 1, 1});
        final var clipped = new VoronoiCellND.ClippedCell(halfSpaces, vertices);

        vertices.getFirst()[0] = 10.0;
        halfSpaces.clear();
        clipped.vertices().getFirst()[1] = 10.0;
        assertEquals(0.0, clipped.vertices().getFirst()[0]);
        assertEquals(0.0, clipped.vertices().getFirst()[1]);
        assertEquals(1, clipped.halfSpaces().size());
        clipped.vertices().clear();
        assertEquals(3, clipped.vertices().size());
        assertFalse(clipped.isEmpty());
        assertEquals(0.5, clipped.getVolume(), 1e-12);
    }

    @Test
    void clippedCell_whenVerticesAreFlatOrFew_isEmpty() {
        final var flat = new VoronoiCellND.ClippedCell(List.of(),
                List.of(new double[]{0, 0}, new double[]{1, 1}, new double[]{2, 2}));
        final var few = new VoronoiCellND.ClippedCell(List.of(), List.of(new double[]{0, 0}, new double[]{1, 1}));
        final var none = new VoronoiCellND.ClippedCell(List.of(), List.of());

        assertTrue(flat.isEmpty());
        assertEquals(0.0, flat.getVolume());
        assertTrue(few.isEmpty());
        assertEquals(0.0, few.getVolume());
        assertTrue(none.isEmpty());
        assertEquals(0.0, none.getVolume());
    }

    @Test
    void clip_whenSitesAndBoxAreSmallScale_matchesScaledClip() throws Exception {
        final var random = new Random(SEED);
        final var scale = 1e-7;
        final var sites = new ArrayList<PointND>();
        final var scaledSites = new ArrayList<PointND>();
        for (var i = 0; i < 30; i++) {
            final var x = random.nextDouble();
            final var y = random.nextDouble();
            sites.add(point(x, y));
            scaledSites.add(point(scale * x, scale * y));
        }
        final var diagram = new VoronoiDiagramND<>(sites);
        final var scaledDiagram = new VoronoiDiagramND<>(scaledSites);
        final var box = new BoxND(new double[]{0.2, 0.1}, new double[]{0.9, 0.8});
        final var scaledBox = new BoxND(new double[]{0.2 * scale, 0.1 * scale}, new double[]{0.9 * scale, 0.8 * scale});

        var total = 0.0;
        for (var i = 0; i < sites.size(); i++) {
            final var clipped = diagram.getCell(i).clip(box);
            final var scaledClipped = scaledDiagram.getCell(i).clip(scaledBox);
            assertEquals(clipped.isEmpty(), scaledClipped.isEmpty());
            assertEquals(clipped.vertices().size(), scaledClipped.vertices().size());
            assertEquals(clipped.getVolume(), scaledClipped.getVolume() / (scale * scale), 1e-9);
            total += scaledClipped.getVolume();
        }
        // clipped cells tile the box
        assertEquals(0.49, total / (scale * scale), 1e-9);
    }

    @Test
    void clip_whenBoxIsReducedToAPoint_returnsEmptyCell() throws Exception {
        final var clipped = diagram().getCell(4).clip(new BoxND(new double[]{0.5, 0.5}, new double[]{0.5, 0.5}));
        assertTrue(clipped.isEmpty());
        assertEquals(0.0, clipped.getVolume());
    }

    private static List<PointND> grid(final int side, final int dimensions) {
        final var result = new ArrayList<PointND>();
        var total = 1;
        for (var j = 0; j < dimensions; j++) {
            total *= side;
        }
        for (var i = 0; i < total; i++) {
            final var coordinates = new double[dimensions];
            var rest = i;
            for (var j = 0; j < dimensions; j++) {
                coordinates[j] = rest % side;
                rest /= side;
            }
            result.add(point(coordinates));
        }
        return result;
    }

    private static double polyhedronVolume(final List<Polygon3D> faces) {
        var volume = 0.0;
        for (final var face : faces) {
            final var vertices = face.getVertices();
            final var p0 = vertices.getFirst();
            for (var k = 1; k < vertices.size() - 1; k++) {
                final var p1 = vertices.get(k);
                final var p2 = vertices.get(k + 1);
                volume += p0.getInhomX() * (p1.getInhomY() * p2.getInhomZ() - p1.getInhomZ() * p2.getInhomY())
                        - p0.getInhomY() * (p1.getInhomX() * p2.getInhomZ() - p1.getInhomZ() * p2.getInhomX())
                        + p0.getInhomZ() * (p1.getInhomX() * p2.getInhomY() - p1.getInhomY() * p2.getInhomX());
            }
        }
        return Math.abs(volume) / 6.0;
    }

    private static VoronoiDiagramND<PointND> diagram() throws VoronoiException {
        return new VoronoiDiagramND<>(List.of(point(0, 0), point(1, 0), point(0, 1), point(1, 1),
                point(0.5, 0.5)));
    }

    private static PointND point(final double... coordinates) {
        return new InhomogeneousPointND(coordinates);
    }
}
