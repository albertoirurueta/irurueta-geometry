/*
 * Copyright (C) 2012 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.NotAvailableException;
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.*;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;

class Line3DTest {

    private static final double MIN_RANDOM_VALUE = -10.0;
    private static final double MAX_RANDOM_VALUE = 10.0;

    private static final int INHOM_COORDS = 3;
    private static final int HOM_COORDS = 4;

    private static final double ABSOLUTE_ERROR = 1e-8;
    private static final double LARGE_ABSOLUTE_ERROR = 1e-6;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(1e-12, Line3D.DEFAULT_LOCUS_THRESHOLD, 0.0);
        assertEquals(0.0, Line3D.MIN_THRESHOLD, 0.0);
    }

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws WrongSizeException, NotReadyException, LockedException, DecomposerException,
            NotAvailableException, CoincidentPlanesException, NoIntersectionException, CoincidentPointsException {

        // Create random homogeneous coordinates for a point
        var m = Matrix.createWithUniformRandomValues(1, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // M is a 1x4 matrix having rank 1, hence its right null-space will have
        // dimension 3. Each vector of the right null-space will follow equation:
        // m * P = 0, hence each of those vectors will be a plane where the point
        // will be locus, and hence the point will be the intersection of those
        // 3 planes, which will be perpendicular among them
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        final var v = decomposer.getV();

        final var point = new HomogeneousPoint3D(m.toArray());

        final var plane1 = new Plane(v.getSubmatrixAsArray(0, 1,
                3, 1));
        final var plane2 = new Plane(v.getSubmatrixAsArray(0, 2,
                3, 2));
        final var plane3 = new Plane(v.getSubmatrixAsArray(0, 3,
                3, 3));

        // ensure that point is the intersection of all 3 points
        assertTrue(plane1.getIntersection(plane2, plane3).equals(point.toInhomogeneous(), ABSOLUTE_ERROR));

        // test constructor from 2 planes
        var line = new Line3D(plane1, plane2);

        assertEquals(plane1, line.getPlane1());
        assertEquals(plane2, line.getPlane2());

        assertTrue(line.isLocus(point));

        // Force CoincidentPlanesException (by using the same plane)
        assertThrows(CoincidentPlanesException.class, () -> new Line3D(plane1, plane1));

        // test constructor from 2 non-coincident points
        do {
            m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        } while (Utils.rank(m) < 2);

        final var point1 = new HomogeneousPoint3D(m.getSubmatrixAsArray(0,
                0, 0, HOM_COORDS - 1));
        final var point2 = new HomogeneousPoint3D(m.getSubmatrixAsArray(1,
                0, 1, HOM_COORDS - 1));

        line = new Line3D(point1, point2);

        // ensure that both point1 and point2 belong to line 3D
        assertTrue(line.isLocus(point1));
        assertTrue(line.isLocus(point2));

        // planes get defined, but we don't know their value, just that point1
        // and point2 belong to those planes too
        assertNotNull(line.getPlane1());
        assertNotNull(line.getPlane2());
        assertTrue(line.getPlane1().isLocus(point1));
        assertTrue(line.getPlane1().isLocus(point2));
        assertTrue(line.getPlane2().isLocus(point1));
        assertTrue(line.getPlane2().isLocus(point2));

        // Force CoincidentPointsException (by using the same point)
        assertThrows(CoincidentPointsException.class, () -> new Line3D(point1, point1));
    }

    @Test
    void areParallelPlanes_whenParallelAndNot_returnsExpectedResult() throws WrongSizeException, NotReadyException, LockedException, DecomposerException,
            NotAvailableException, NoIntersectionException {

        // Create random homogeneous coordinates for a point
        final var m = Matrix.createWithUniformRandomValues(1, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // M is a 1x4 matrix having rank 1, hence its right null-space will have
        // dimension 3. Each vector of the right null-space will follow equation:
        // m * P = 0, hence each of those vectors will be a plane where the point
        // will be locus, and hence the point will be the intersection of those
        // 3 planes, which will be perpendicular among them
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        final var v = decomposer.getV();

        final var point = new HomogeneousPoint3D(m.toArray());

        final var plane1 = new Plane(v.getSubmatrixAsArray(0, 1,
                3, 1));
        final var plane2 = new Plane(v.getSubmatrixAsArray(0, 2,
                3, 2));
        final var plane3 = new Plane(v.getSubmatrixAsArray(0, 3,
                3, 3));

        // ensure that point is the intersection of all 3 points
        assertTrue(plane1.getIntersection(plane2, plane3).equals(point.toInhomogeneous(), ABSOLUTE_ERROR));

        // plane1, plane2 and plane3 are perpendicular
        assertFalse(Line3D.areCoincidentPlanes(plane1, plane2));
        assertFalse(Line3D.areCoincidentPlanes(plane1, plane3));
        assertFalse(Line3D.areCoincidentPlanes(plane2, plane3));

        // but using the same plane...
        assertTrue(Line3D.areCoincidentPlanes(plane1, plane1));
        assertTrue(Line3D.areCoincidentPlanes(plane2, plane2));
        assertTrue(Line3D.areCoincidentPlanes(plane3, plane3));
    }

    @Test
    void setPlanes_whenValid_getPlanesReturnSameValues() throws WrongSizeException, NotReadyException, LockedException, DecomposerException,
            NotAvailableException, CoincidentPlanesException {

        // Create random homogeneous coordinates for a point
        final var m = Matrix.createWithUniformRandomValues(1, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // M is a 1x4 matrix having rank 1, hence its right null-space will have
        // dimension 3. Each vector of the right null-space will follow equation:
        // m * P = 0, hence each of those vectors will be a plane where the point
        // will be locus, and hence the point will be the intersection of those
        // 3 planes, which will be perpendicular among them
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        final var v = decomposer.getV();

        final var plane1 = new Plane(v.getSubmatrixAsArray(0, 1,
                3, 1));
        final var plane2 = new Plane(v.getSubmatrixAsArray(0, 2,
                3, 2));
        final var plane3 = new Plane(v.getSubmatrixAsArray(0, 3,
                3, 3));

        final var line = new Line3D(plane1, plane2);
        assertEquals(plane1, line.getPlane1());
        assertEquals(plane2, line.getPlane2());

        // set new planes
        line.setPlanes(plane2, plane3);
        assertEquals(plane2, line.getPlane1());
        assertEquals(plane3, line.getPlane2());

        // Force CoincidentPlanesException
        assertThrows(CoincidentPlanesException.class, () -> line.setPlanes(plane1, plane1));
    }

    @Test
    void setPlanesFromPoints_whenValidPoints_setsExpectedPlanes() throws WrongSizeException, DecomposerException, CoincidentPointsException {

        // test constructor from 2 non-coincident points
        var m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        while (Utils.rank(m) < 2) {
            m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        }

        final var point1 = new HomogeneousPoint3D(m.getSubmatrixAsArray(0,
                0, 0, HOM_COORDS - 1));
        final var point2 = new HomogeneousPoint3D(m.getSubmatrixAsArray(1,
                0, 1, HOM_COORDS - 1));

        final var line = new Line3D(point1, point2);
        // ensure that both point1 and point2 belong to line 3D
        assertTrue(line.isLocus(point1));
        assertTrue(line.isLocus(point2));

        // planes get defined, but we don't know their value, just that point1
        // and point2 belong to those planes too
        assertNotNull(line.getPlane1());
        assertNotNull(line.getPlane2());
        assertTrue(line.getPlane1().isLocus(point1));
        assertTrue(line.getPlane1().isLocus(point2));
        assertTrue(line.getPlane2().isLocus(point1));
        assertTrue(line.getPlane2().isLocus(point2));

        // now build another set of points
        do {
            m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        } while (Utils.rank(m) < 2);

        final var point3 = new HomogeneousPoint3D(m.getSubmatrixAsArray(0,
                0, 0, HOM_COORDS - 1));
        final var point4 = new HomogeneousPoint3D(m.getSubmatrixAsArray(1,
                0, 1, HOM_COORDS - 1));

        line.setPlanesFromPoints(point3, point4);
        // ensure that both point3 and point4 belong to line 3D
        assertTrue(line.isLocus(point3));
        assertTrue(line.isLocus(point4));

        // planes get defined, but we don't know their value, just that point1
        // and point2 belong to those planes too
        assertNotNull(line.getPlane1());
        assertNotNull(line.getPlane2());
        assertTrue(line.getPlane1().isLocus(point3));
        assertTrue(line.getPlane1().isLocus(point4));
        assertTrue(line.getPlane2().isLocus(point3));
        assertTrue(line.getPlane2().isLocus(point4));
    }

    @Test
    void isLocus_whenPointsAroundLine_distanceAndClosestPointAreConsistent() throws WrongSizeException, NotReadyException, LockedException,
            DecomposerException, NotAvailableException, NoIntersectionException, CoincidentPlanesException {

        // Create random homogeneous coordinates for a point
        var m = Matrix.createWithUniformRandomValues(1, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // M is a 1x4 matrix having rank 1, hence its right null-space will have
        // dimension 3. Each vector of the right null-space will follow equation:
        // m * P = 0, hence each of those vectors will be a plane where the point
        // will be locus, and hence the point will be the intersection of those
        // 3 planes, which will be perpendicular among them
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        var v = decomposer.getV();

        final var point = new HomogeneousPoint3D(m.toArray());

        final var plane1 = new Plane(v.getSubmatrixAsArray(0, 1,
                3, 1));
        final var plane2 = new Plane(v.getSubmatrixAsArray(0, 2,
                3, 2));
        final var plane3 = new Plane(v.getSubmatrixAsArray(0, 3,
                3, 3));

        // ensure that point is the intersection of all 3 points
        assertTrue(plane1.getIntersection(plane2, plane3).equals(point.toInhomogeneous(), ABSOLUTE_ERROR));

        // test constructor from 2 planes
        final var line = new Line3D(plane1, plane2);

        // test point is locus of line
        assertTrue(line.isLocus(point));
        assertTrue(line.isLocus(point, ABSOLUTE_ERROR));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> line.isLocus(point, -ABSOLUTE_ERROR));

        // build another point at a given distance in perpendicular direction of line.
        m = new Matrix(1, INHOM_COORDS);
        m.setSubmatrix(0, 0, 0, INHOM_COORDS - 1,
                line.getDirection());

        decomposer.setInputMatrix(m);
        decomposer.decompose();

        v = decomposer.getV();

        // because m has rank 1, the null space of m has rank 2, which are the
        // last 2 columns of V, which are perpendicular to m
        // pick last column of V
        final var perpendicular = v.getSubmatrix(0, 2, 2, 2);

        // determine amount of distance
        final var randomizer = new UniformRandomizer();
        final var dist = randomizer.nextDouble(ABSOLUTE_ERROR, MAX_RANDOM_VALUE);

        final var distPoint = Point3D.create();
        distPoint.setInhomogeneousCoordinates(
                point.getInhomX() + dist * perpendicular.getElementAtIndex(0),
                point.getInhomY() + dist * perpendicular.getElementAtIndex(1),
                point.getInhomZ() + dist * perpendicular.getElementAtIndex(2));

        // check that distPoint is indeed at distance dist
        assertEquals(line.getDistance(distPoint), dist, ABSOLUTE_ERROR);
        // check that distPoint is no longer locus of line 3D
        assertFalse(line.isLocus(distPoint));
        // but increasing enough the threshold, it becomes locus
        assertTrue(line.isLocus(distPoint, dist));

        // because distPoint has moved in perpendicular direction from point,
        // the closest point will be point
        assertTrue(line.getClosestPoint(distPoint).equals(point.toInhomogeneous(), 2.0 * ABSOLUTE_ERROR));
        assertTrue(line.getClosestPoint(distPoint, ABSOLUTE_ERROR).equals(point.toInhomogeneous(), ABSOLUTE_ERROR));

        final var closestPoint = Point3D.create();
        line.closestPoint(distPoint, closestPoint);
        assertTrue(closestPoint.equals(point.toInhomogeneous(), ABSOLUTE_ERROR));
        line.closestPoint(distPoint, closestPoint, ABSOLUTE_ERROR);
        assertTrue(closestPoint.equals(point.toInhomogeneous(), ABSOLUTE_ERROR));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> line.getClosestPoint(distPoint, -dist));
        assertThrows(IllegalArgumentException.class, () -> line.closestPoint(distPoint, closestPoint, -dist));
    }

    @Test
    void normalize_whenNotNormalized_isNormalizedReturnsTrue() throws WrongSizeException, DecomposerException, CoincidentPointsException {

        // test constructor from 2 non-coincident points
        var m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        while (Utils.rank(m) < 2) {
            m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        }

        final var point1 = new HomogeneousPoint3D(m.getSubmatrixAsArray(0,
                0, 0, HOM_COORDS - 1));
        final var point2 = new HomogeneousPoint3D(m.getSubmatrixAsArray(1,
                0, 1, HOM_COORDS - 1));

        final var line = new Line3D(point1, point2);

        assertFalse(line.getPlane1().isNormalized());
        assertFalse(line.getPlane2().isNormalized());
        assertFalse(line.isNormalized());

        // normalize
        line.normalize();

        // check correctness
        assertTrue(line.getPlane1().isNormalized());
        assertTrue(line.getPlane2().isNormalized());
        assertTrue(line.isNormalized());
    }

    @Test
    void getDirection_whenValid_returnsExpectedDirection() throws WrongSizeException, DecomposerException, CoincidentPointsException {

        // test constructor from 2 non-coincident points
        var m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        while (Utils.rank(m) < 2) {
            m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        }

        final var point1 = new HomogeneousPoint3D(m.getSubmatrixAsArray(0,
                0, 0, HOM_COORDS - 1));
        final var point2 = new HomogeneousPoint3D(m.getSubmatrixAsArray(1,
                0, 1, HOM_COORDS - 1));

        final var line = new Line3D(point1, point2);

        final var expectedDirection = Utils.crossProduct(
                line.getPlane1().getDirectorVector(),
                line.getPlane2().getDirectorVector());

        final var direction = line.getDirection();

        // check that direction is equal up to scale
        final var norm1 = Utils.normF(expectedDirection);
        final var norm2 = Utils.normF(direction);

        ArrayUtils.multiplyByScalar(expectedDirection, 1.0 / norm1, expectedDirection);
        ArrayUtils.multiplyByScalar(direction, 1.0 / norm2, direction);

        final var diff = ArrayUtils.subtractAndReturnNew(direction, expectedDirection);

        final var normDiff = Utils.normF(diff);
        assertTrue(normDiff < LARGE_ABSOLUTE_ERROR);
    }

    @Test
    void getIntersection_whenValid_returnsExpectedResult() throws WrongSizeException, NotReadyException, LockedException, DecomposerException,
            NotAvailableException, NoIntersectionException, CoincidentPlanesException {
        // Create random homogeneous coordinates for a point
        final var m = Matrix.createWithUniformRandomValues(1, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // M is a 1x4 matrix having rank 1, hence its right null-space will have
        // dimension 3. Each vector of the right null-space will follow equation:
        // m * P = 0, hence each of those vectors will be a plane where the point
        // will be locus, and hence the point will be the intersection of those
        // 3 planes, which will be perpendicular among them
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        final var v = decomposer.getV();

        final var point = new HomogeneousPoint3D(m.toArray());

        final var plane1 = new Plane(v.getSubmatrixAsArray(0, 1,
                3, 1));
        final var plane2 = new Plane(v.getSubmatrixAsArray(0, 2,
                3, 2));
        final var plane3 = new Plane(v.getSubmatrixAsArray(0, 3,
                3, 3));

        // ensure that point is the intersection of all 3 points
        assertTrue(plane1.getIntersection(plane2, plane3).equals(point.toInhomogeneous(), ABSOLUTE_ERROR));

        // test constructor from 2 planes
        final var line = new Line3D(plane1, plane2);

        // because line is made of plane1 and plane2, the intersection with
        // plane3 will be point
        assertTrue(line.getIntersection(plane3).equals(point.toInhomogeneous(), ABSOLUTE_ERROR));

        final var intersection = Point3D.create();
        line.intersection(plane3, intersection);
        assertTrue(intersection.equals(point.toInhomogeneous(), ABSOLUTE_ERROR));
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws WrongSizeException, LockedException, NotReadyException, DecomposerException,
            NotAvailableException, CoincidentPlanesException, IOException, ClassNotFoundException {
        // Create random homogeneous coordinates for a point
        var m = Matrix.createWithUniformRandomValues(1, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // M is a 1x4 matrix having rank 1, hence its right null-space will have
        // dimension 3. Each vector of the right null-space will follow equation:
        // m * P = 0, hence each of those vectors will be a plane where the point
        // will be locus, and hence the point will be the intersection of those
        // 3 planes, which will be perpendicular among them
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        final var v = decomposer.getV();

        final var plane1 = new Plane(v.getSubmatrixAsArray(0, 1,
                3, 1));
        final var plane2 = new Plane(v.getSubmatrixAsArray(0, 2,
                3, 2));

        // create line from 2 planes
        final var line1 = new Line3D(plane1, plane2);

        assertEquals(plane1, line1.getPlane1());
        assertEquals(plane2, line1.getPlane2());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(line1);
        final var line2 = SerializationHelper.<Line3D>deserialize(bytes);

        // check
        assertEquals(line1.getPlane1(), line2.getPlane1());
        assertEquals(line1.getPlane2(), line2.getPlane2());
    }

    @Test
    void copy_whenNormalized_returnsEqualIndependentInstance() throws CoincidentPlanesException {
        final var source = new Line3D(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(-2.0, 1.0, 5.0, 0.5));
        source.normalize();

        final var copy = source.copy();

        assertNotSame(source, copy);
        assertSame(Line3D.class, copy.getClass());
        assertPlanesCopied(source, copy);
        assertTrue(copy.isNormalized());

        final var expected = source.copy();
        source.getPlane1().setParameters(9.0, 8.0, 7.0, 6.0);
        assertPlaneEquals(expected.getPlane1(), copy.getPlane1());
        copy.getPlane2().setParameters(1.0, 1.0, 1.0, 1.0);
        assertPlaneEquals(expected.getPlane2(), source.getPlane2());
    }

    @Test
    void constructor_whenCopiedInstanceIsValid_copiesPlanesWithoutValidation() throws CoincidentPlanesException {
        final var source = new Line3D(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(-2.0, 1.0, 5.0, 0.5));

        final var copy = new Line3D(source);

        assertNotSame(source.getPlane1(), copy.getPlane1());
        assertNotSame(source.getPlane2(), copy.getPlane2());
        assertPlanesCopied(source, copy);
    }

    @Test
    void constructor_whenCopiedInstanceIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new Line3D((Line3D) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesStateAndReplacesPlanes() throws CoincidentPlanesException {
        final var source = new Line3D(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(-2.0, 1.0, 5.0, 0.5));
        source.normalize();
        final var destination = new Line3D(new Plane(4.0, 5.0, 6.0, 7.0), new Plane(1.0, 0.0, 0.0, 1.0));
        final var previousPlane1 = destination.getPlane1();
        final var previousPlane2 = destination.getPlane2();
        final var expectedPrevious1 = previousPlane1.copy();
        final var expectedPrevious2 = previousPlane2.copy();

        destination.copyFrom(source);

        assertPlanesCopied(source, destination);
        assertNotSame(previousPlane1, destination.getPlane1());
        assertNotSame(previousPlane2, destination.getPlane2());
        assertPlaneEquals(expectedPrevious1, previousPlane1);
        assertPlaneEquals(expectedPrevious2, previousPlane2);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndLeavesDestinationUnmodified()
            throws CoincidentPlanesException {
        final var destination = new Line3D(new Plane(4.0, 5.0, 6.0, 7.0), new Plane(1.0, 0.0, 0.0, 1.0));
        final var expected = destination.copy();
        final var other = new Line3D(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(-2.0, 1.0, 5.0, 0.5)) {
        };

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(other));

        assertPlanesCopied(expected, destination);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() throws CoincidentPlanesException {
        final var destination = new Line3D(new Plane(4.0, 5.0, 6.0, 7.0), new Plane(1.0, 0.0, 0.0, 1.0));

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() throws CoincidentPlanesException {
        final var instance = new Line3D(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(-2.0, 1.0, 5.0, 0.5));
        final var expected = instance.copy();

        instance.copyFrom(instance);

        assertPlanesCopied(expected, instance);
    }

    @Test
    void copyTo_whenSameClass_copiesState() throws CoincidentPlanesException {
        final var source = new Line3D(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(-2.0, 1.0, 5.0, 0.5));
        final var result = new Line3D(new Plane(4.0, 5.0, 6.0, 7.0), new Plane(1.0, 0.0, 0.0, 1.0));

        source.copyTo(result);

        assertPlanesCopied(source, result);
        assertNotSame(source.getPlane1(), result.getPlane1());
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentException() throws CoincidentPlanesException {
        final var source = new Line3D(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(-2.0, 1.0, 5.0, 0.5));
        final var result = new Line3D(new Plane(4.0, 5.0, 6.0, 7.0), new Plane(1.0, 0.0, 0.0, 1.0)) {
        };

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() throws CoincidentPlanesException {
        final var source = new Line3D(new Plane(1.0, 2.0, 3.0, 4.0), new Plane(-2.0, 1.0, 5.0, 0.5));

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    private static void assertPlanesCopied(final Line3D expected, final Line3D actual) {
        assertPlaneEquals(expected.getPlane1(), actual.getPlane1());
        assertPlaneEquals(expected.getPlane2(), actual.getPlane2());
    }

    private static void assertPlaneEquals(final Plane expected, final Plane actual) {
        assertEquals(expected.getA(), actual.getA(), 0.0);
        assertEquals(expected.getB(), actual.getB(), 0.0);
        assertEquals(expected.getC(), actual.getC(), 0.0);
        assertEquals(expected.getD(), actual.getD(), 0.0);
        assertEquals(expected.isNormalized(), actual.isNormalized());
    }
}
