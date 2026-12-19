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

import com.irurueta.algebra.Utils;
import com.irurueta.algebra.*;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;

class MetricTransformation2DTest {

    private static final double COPY_TOLERANCE = 1e-12;

    private static final int HOM_COORDS = 3;

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;

    private static final double MIN_RANDOM_VALUE = -100.0;
    private static final double MAX_RANDOM_VALUE = 100.0;

    private static final int MIN_POINTS = 3;
    private static final int MAX_POINTS = 50;

    private static final double ABSOLUTE_ERROR = 1e-8;

    private static final double MIN_ANGLE_DEGREES2 = -90.0;
    private static final double MAX_ANGLE_DEGREES2 = 90.0;

    private static final double MIN_TRANSLATION2 = -100.0;
    private static final double MAX_TRANSLATION2 = 100.0;

    private static final double MIN_SCALE2 = 0.5;
    private static final double MAX_SCALE2 = 2.0;

    private static final double LINE_ABSOLUTE_ERROR = 1e-6;

    private static final double NEAR_PI_ANGLE = Math.PI - 1e-3;

    private static final double TRIANGLE_X1 = -50.0;
    private static final double TRIANGLE_Y1 = -30.0;
    private static final double TRIANGLE_X2 = 60.0;
    private static final double TRIANGLE_Y2 = -20.0;
    private static final double TRIANGLE_X3 = 10.0;
    private static final double TRIANGLE_Y3 = 70.0;

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws CoincidentPointsException {

        // Test empty constructor
        var transformation = new MetricTransformation2D();

        // check correctness
        assertEquals(0.0, transformation.getRotation().getTheta(), 0.0);
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(0.0, transformation.getTranslation()[0], 0.0);
        assertEquals(0.0, transformation.getTranslation()[1], 0.0);
        assertEquals(0.0, transformation.getTranslationX(), 0.0);
        assertEquals(0.0, transformation.getTranslationY(), 0.0);
        assertEquals(MetricTransformation2D.DEFAULT_SCALE, transformation.getScale(), 0.0);

        // Test constructor with rotation
        final var randomizer = new UniformRandomizer();
        var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        var rotation = new Rotation2D(theta);

        transformation = new MetricTransformation2D(rotation);

        // check correctness
        assertEquals(theta, transformation.getRotation().getTheta(), 0.0);
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(0.0, transformation.getTranslation()[0], 0.0);
        assertEquals(0.0, transformation.getTranslation()[1], 0.0);
        assertEquals(0.0, transformation.getTranslationX(), 0.0);
        assertEquals(0.0, transformation.getTranslationY(), 0.0);
        assertEquals(MetricTransformation2D.DEFAULT_SCALE, transformation.getScale(), 0.0);

        // Force NullPointerException
        assertThrows(NullPointerException.class, () -> new MetricTransformation2D((Rotation2D) null));

        // Test constructor with translation
        var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        transformation = new MetricTransformation2D(translation);

        // check correctness
        assertEquals(0.0, transformation.getRotation().getTheta(), 0.0);
        assertEquals(translation.length, transformation.getTranslation().length);
        assertEquals(translation[0], transformation.getTranslation()[0], 0.0);
        assertEquals(translation[1], transformation.getTranslation()[1], 0.0);
        assertEquals(translation[0], transformation.getTranslationX(), 0.0);
        assertEquals(translation[1], transformation.getTranslationY(), 0.0);
        assertEquals(MetricTransformation2D.DEFAULT_SCALE, transformation.getScale(), 0.0);

        // Force NullPointerException
        assertThrows(NullPointerException.class, () -> new MetricTransformation2D((double[]) null));

        // Force IllegalArgumentException
        final var badTranslation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS + 1];
        assertThrows(IllegalArgumentException.class, () -> new MetricTransformation2D(badTranslation));

        // Test constructor with scale
        var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        transformation = new MetricTransformation2D(scale);

        // check correctness
        assertEquals(0.0, transformation.getRotation().getTheta(), 0.0);
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(0.0, transformation.getTranslation()[0], 0.0);
        assertEquals(0.0, transformation.getTranslation()[1], 0.0);
        assertEquals(0.0, transformation.getTranslationX(), 0.0);
        assertEquals(0.0, transformation.getTranslationY(), 0.0);
        assertEquals(scale, transformation.getScale(), 0.0);

        // Test constructor with rotation, translation and scale
        transformation = new MetricTransformation2D(rotation, translation, scale);

        // check correctness
        assertEquals(theta, transformation.getRotation().getTheta(), 0.0);
        assertEquals(translation.length, transformation.getTranslation().length);
        assertEquals(translation[0], transformation.getTranslation()[0], 0.0);
        assertEquals(translation[1], transformation.getTranslation()[1], 0.0);
        assertEquals(translation[0], transformation.getTranslationX(), 0.0);
        assertEquals(translation[1], transformation.getTranslationY(), 0.0);
        assertEquals(scale, transformation.getScale(), 0.0);

        // Force NullPointerException
        final var finalTranslation = translation;
        final var finalScale = scale;
        assertThrows(NullPointerException.class,
                () -> new MetricTransformation2D(null, finalTranslation, finalScale));
        final var finalRotation = rotation;
        assertThrows(NullPointerException.class,
                () -> new MetricTransformation2D(finalRotation, null, finalScale));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> new MetricTransformation2D(finalRotation, badTranslation, finalScale));

        // test constructor with corresponding points
        theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES2, MAX_ANGLE_DEGREES2));
        rotation = new Rotation2D(theta);
        translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_TRANSLATION2, MAX_TRANSLATION2);
        scale = randomizer.nextDouble(MIN_SCALE2, MAX_SCALE2);

        final var inputPoint1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var inputPoint2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var inputPoint3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        transformation = new MetricTransformation2D(rotation, translation, scale);

        final var outputPoint1 = transformation.transformAndReturnNew(inputPoint1);
        final var outputPoint2 = transformation.transformAndReturnNew(inputPoint2);
        final var outputPoint3 = transformation.transformAndReturnNew(inputPoint3);

        final var transformation2 = new MetricTransformation2D(inputPoint1, inputPoint2, inputPoint3, outputPoint1,
                outputPoint2, outputPoint3);

        // check correctness
        final var rotation2 = transformation2.getRotation();
        final var translation2 = transformation2.getTranslation();

        assertEquals(rotation.getTheta(), rotation2.getTheta(), ABSOLUTE_ERROR);
        assertArrayEquals(translation, translation2, ABSOLUTE_ERROR);
        assertEquals(scale, transformation2.getScale(), ABSOLUTE_ERROR);
    }

    @Test
    void setRotation_whenValid_getRotationReturnsSameValue() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var rotation = new Rotation2D(theta);

        // test default values
        assertEquals(0.0, transformation.getRotation().getTheta(), 0.0);

        // set new value
        transformation.setRotation(rotation);

        // check correctness
        assertEquals(theta, transformation.getRotation().getTheta(), 0.0);

        // Force NullPointerException
        assertThrows(NullPointerException.class, () -> transformation.setRotation(null));
    }

    @Test
    void addRotation_whenValid_composesRotation() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var theta1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var theta2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var combinedTheta = theta1 + theta2;

        final var rotation1 = new Rotation2D(theta1);
        final var rotation2 = new Rotation2D(theta2);

        // set rotation1
        transformation.setRotation(rotation1);

        // check correctness
        assertEquals(theta1, transformation.getRotation().getTheta(), 0.0);

        // add second rotation
        transformation.addRotation(rotation2);

        // check correctness
        assertEquals(combinedTheta, transformation.getRotation().getTheta(), 0.0);
    }

    @Test
    void setTranslation_whenValid_getTranslationReturnsSameValue() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(0.0, transformation.getTranslation()[0], 0.0);
        assertEquals(0.0, transformation.getTranslation()[1], 0.0);
        assertEquals(0.0, transformation.getTranslationX(), 0.0);
        assertEquals(0.0, transformation.getTranslationY(), 0.0);

        // set new value
        transformation.setTranslation(translation);

        // check correctness
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(translation[0], transformation.getTranslation()[0], 0.0);
        assertEquals(translation[1], transformation.getTranslation()[1], 0.0);
        assertEquals(translation[0], transformation.getTranslationX(), 0.0);
        assertEquals(translation[1], transformation.getTranslationY(), 0.0);

        // Force IllegalArgumentException
        final var badTranslation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS + 1];
        assertThrows(IllegalArgumentException.class, () -> transformation.setTranslation(badTranslation));
    }

    @Test
    void addTranslation_whenArray_addsToCurrentTranslation() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translation1 = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation1, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translation2 = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation2, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(0.0, transformation.getTranslation()[0], 0.0);
        assertEquals(0.0, transformation.getTranslation()[1], 0.0);
        assertEquals(0.0, transformation.getTranslationX(), 0.0);
        assertEquals(0.0, transformation.getTranslationY(), 0.0);

        // set new value
        final var translationCopy = Arrays.copyOf(translation1, MetricTransformation2D.NUM_TRANSLATION_COORDS);
        transformation.setTranslation(translationCopy);

        // check correctness
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(translation1[0], transformation.getTranslation()[0], 0.0);
        assertEquals(translation1[1], transformation.getTranslation()[1], 0.0);
        assertEquals(translation1[0], transformation.getTranslationX(), 0.0);
        assertEquals(translation1[1], transformation.getTranslationY(), 0.0);

        // add translation
        transformation.addTranslation(translation2);

        // check correctness
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(translation1[0] + translation2[0], transformation.getTranslation()[0],  0.0);
        assertEquals(translation1[1] + translation2[1], transformation.getTranslation()[1],  0.0);
        assertEquals(translation1[0] + translation2[0], transformation.getTranslationX(),  0.0);
        assertEquals(translation1[1] + translation2[1], transformation.getTranslationY(),  0.0);

        // Force IllegalArgumentException
        final var badTranslation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS + 1];
        assertThrows(IllegalArgumentException.class, () -> transformation.addTranslation(badTranslation));
    }

    @Test
    void setTranslationX_whenValid_getTranslationXReturnsSameValue() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translationX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(0.0, transformation.getTranslationX(), 0.0);

        // set new value
        transformation.setTranslationX(translationX);

        // check correctness
        assertEquals(transformation.getTranslationX(), translationX, 0.0);
    }

    @Test
    void setTranslationY_whenValid_getTranslationYReturnsSameValue() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translationY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(0.0, transformation.getTranslationY(), 0.0);

        // set new value
        transformation.setTranslationY(translationY);

        // check correctness
        assertEquals(translationY, transformation.getTranslationY(), 0.0);
    }

    @Test
    void setTranslation_whenCoordinates_getTranslationReturnsSameValues() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translationX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(0.0, transformation.getTranslation()[0], ABSOLUTE_ERROR);
        assertEquals(0.0, transformation.getTranslation()[1], ABSOLUTE_ERROR);
        assertEquals(0.0, transformation.getTranslationX(), ABSOLUTE_ERROR);
        assertEquals(0.0, transformation.getTranslationY(), ABSOLUTE_ERROR);

        // set new value
        transformation.setTranslation(translationX, translationY);

        // check correctness
        assertEquals(AffineTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(translationX, transformation.getTranslation()[0], ABSOLUTE_ERROR);
        assertEquals(translationY, transformation.getTranslation()[1], ABSOLUTE_ERROR);
        assertEquals(translationX, transformation.getTranslationX(), ABSOLUTE_ERROR);
        assertEquals(translationY, transformation.getTranslationY(), ABSOLUTE_ERROR);
    }

    @Test
    void setTranslation_whenPoint_getTranslationPointReturnsSameValue() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translationX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translation = new InhomogeneousPoint2D(translationX, translationY);

        // check default value
        assertEquals(MetricTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(0.0, transformation.getTranslation()[0], ABSOLUTE_ERROR);
        assertEquals(0.0, transformation.getTranslation()[1], ABSOLUTE_ERROR);
        assertEquals(0.0, transformation.getTranslationX(), ABSOLUTE_ERROR);
        assertEquals(0.0, transformation.getTranslationY(), ABSOLUTE_ERROR);

        // set new value
        transformation.setTranslation(translation);

        // check correctness
        assertEquals(AffineTransformation2D.NUM_TRANSLATION_COORDS, transformation.getTranslation().length);
        assertEquals(translationX, transformation.getTranslation()[0], ABSOLUTE_ERROR);
        assertEquals(translationY, transformation.getTranslation()[1], ABSOLUTE_ERROR);
        assertEquals(translationX, transformation.getTranslationX(), ABSOLUTE_ERROR);
        assertEquals(translationY, transformation.getTranslationY(), ABSOLUTE_ERROR);

        final var translation2 = transformation.getTranslationPoint();
        final var translation3 = Point2D.create();
        transformation.getTranslationPoint(translation3);

        // check correctness
        assertEquals(translation, translation2);
        assertEquals(translation, translation3);
    }

    @Test
    void addTranslationX_whenValid_addsToCurrentTranslationX() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translationX1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationX2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(0.0, transformation.getTranslationX(), 0.0);

        // set value
        transformation.setTranslationX(translationX1);

        // check correctness
        assertEquals(translationX1, transformation.getTranslationX(), 0.0);

        // add translation x
        transformation.addTranslationX(translationX2);

        // check correctness
        assertEquals(translationX1 + translationX2, transformation.getTranslationX(), 0.0);
    }

    @Test
    void addTranslationY_whenValid_addsToCurrentTranslationY() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translationY1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationY2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(0.0, transformation.getTranslationY(), 0.0);

        // set value
        transformation.setTranslationY(translationY1);

        // check correctness
        assertEquals(translationY1, transformation.getTranslationY(), 0.0);

        // add translation y
        transformation.addTranslationY(translationY2);

        // check correctness
        assertEquals(translationY1 + translationY2, transformation.getTranslationY(), 0.0);
    }

    @Test
    void addTranslation_whenCoordinates_addsToCurrentTranslation() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translationX1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationX2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationY1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationY2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(0.0, transformation.getTranslationX(), 0.0);
        assertEquals(0.0, transformation.getTranslationY(), 0.0);

        // set values
        transformation.setTranslation(translationX1, translationY1);

        // add translation
        transformation.addTranslation(translationX2, translationY2);

        // check correctness
        assertEquals(translationX1 + translationX2, transformation.getTranslationX(), 0.0);
        assertEquals(translationY1 + translationY2, transformation.getTranslationY(), 0.0);
    }

    @Test
    void addTranslation_whenPoint_addsToCurrentTranslation() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var translationX1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationX2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationY1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translationY2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(0.0, transformation.getTranslationX(), 0.0);
        assertEquals(0.0, transformation.getTranslationY(), 0.0);

        // set values
        transformation.setTranslation(translationX1, translationY1);

        // add translation
        final var translation2 = new InhomogeneousPoint2D(translationX2, translationY2);
        transformation.addTranslation(translation2);

        // check correctness
        assertEquals(translationX1 + translationX2, transformation.getTranslationX(), 0.0);
        assertEquals(translationY1 + translationY2, transformation.getTranslationY(), 0.0);
    }

    @Test
    void setScale_whenValid_getScaleReturnsSameValue() {
        final var transformation = new MetricTransformation2D();

        final var randomizer = new UniformRandomizer();
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        // check default value
        assertEquals(MetricTransformation2D.DEFAULT_SCALE, transformation.getScale(), 0.0);

        // set value
        transformation.setScale(scale);

        // check correctness
        assertEquals(scale, transformation.getScale(), 0.0);
    }

    @Test
    void asMatrix_whenValid_returnsExpectedMatrix() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var rotation = new Rotation2D(theta);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var m = Matrix.identity(3, 3);
        m.setSubmatrix(0, 0, 1, 1,
                rotation.asInhomogeneousMatrix().multiplyByScalarAndReturnNew(scale));
        m.setSubmatrix(0, 2, 1, 2, translation);

        final var transMatrix1 = transformation.asMatrix();
        final var transMatrix2 = new Matrix(MetricTransformation2D.HOM_COORDS, MetricTransformation2D.HOM_COORDS);
        transformation.asMatrix(transMatrix2);

        assertTrue(transMatrix1.equals(m, ABSOLUTE_ERROR));
        assertTrue(transMatrix2.equals(m, ABSOLUTE_ERROR));

        final var t = new Matrix(MetricTransformation2D.HOM_COORDS + 1,
                MetricTransformation2D.HOM_COORDS + 1);
        assertThrows(IllegalArgumentException.class, () -> transformation.asMatrix(t));
    }

    @Test
    void transformPoint_whenValid_returnsTransformedPoint() {
        final var randomizer = new UniformRandomizer();
        final var coords = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
        randomizer.fill(coords, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var point = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES, coords);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var expectedPoint = Point2D.create();
        transformPoint(point, expectedPoint, rotation, translation, scale);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var outPoint1 = transformation.transformAndReturnNew(point);
        final var outPoint2 = Point2D.create();
        transformation.transform(point, outPoint2);

        // check correctness
        assertTrue(outPoint1.equals(expectedPoint, ABSOLUTE_ERROR));
        assertTrue(outPoint2.equals(expectedPoint, ABSOLUTE_ERROR));

        // update point
        transformation.transform(point);

        // check correctness
        assertTrue(point.equals(expectedPoint, ABSOLUTE_ERROR));
    }

    @Test
    void transformPoints_whenValid_returnsExpectedResult() {
        final var randomizer = new UniformRandomizer();
        final var size = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var inputPoints = new ArrayList<Point2D>(size);
        final var expectedPoints = new ArrayList<Point2D>(size);
        for (var i = 0; i < size; i++) {
            final var coords = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
            randomizer.fill(coords, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var point = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES, coords);
            inputPoints.add(point);

            final var expectedPoint = Point2D.create();
            transformPoint(point, expectedPoint, rotation, translation, scale);

            expectedPoints.add(expectedPoint);
        }

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var outPoints1 = transformation.transformPointsAndReturnNew(inputPoints);
        final var outPoints2 = new ArrayList<Point2D>();
        transformation.transformPoints(inputPoints, outPoints2);

        // check correctness
        assertEquals(outPoints1.size(), inputPoints.size());
        assertEquals(outPoints2.size(), inputPoints.size());
        for (var i = 0; i < size; i++) {
            final var expectedPoint = expectedPoints.get(i);

            final var outPoint1 = outPoints1.get(i);
            final var outPoint2 = outPoints2.get(i);

            assertTrue(outPoint1.equals(expectedPoint, ABSOLUTE_ERROR));
            assertTrue(outPoint2.equals(expectedPoint, ABSOLUTE_ERROR));
        }
    }

    @Test
    void transformAndOverwritePoints_whenValid_returnsExpectedResult() {
        final var randomizer = new UniformRandomizer();
        final var size = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var inputPoints = new ArrayList<Point2D>(size);
        final var expectedPoints = new ArrayList<Point2D>(size);
        for (var i = 0; i < size; i++) {
            final var coords = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
            randomizer.fill(coords, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var point = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES, coords);
            inputPoints.add(point);

            final var expectedPoint = Point2D.create();
            transformPoint(point, expectedPoint, rotation, translation, scale);

            expectedPoints.add(expectedPoint);
        }

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        transformation.transformAndOverwritePoints(inputPoints);

        // check correctness
        assertEquals(inputPoints.size(), size);
        for (var i = 0; i < size; i++) {
            final var expectedPoint = expectedPoints.get(i);

            final var point = inputPoints.get(i);

            assertTrue(point.equals(expectedPoint, ABSOLUTE_ERROR));
        }
    }

    @Test
    void transform_whenConic_returnsExpectedResult() throws AlgebraException, NonSymmetricMatrixException {

        final var randomizer = new UniformRandomizer();

        // create input conic
        // Constructor with params
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var conic = new Conic(a, b, c, d, e, f);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        // compute expected value
        final var expectedConic = new Conic();
        transformConic(conic, expectedConic, transformation);
        expectedConic.normalize();

        // make transformation
        final var outConic1 = transformation.transformAndReturnNew(conic);
        final var outConic2 = new Conic();
        transformation.transform(conic, outConic2);

        // check correctness
        outConic1.normalize();
        outConic2.normalize();

        assertEquals(expectedConic.getA(), outConic1.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getB(), outConic1.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getC(), outConic1.getC(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getD(), outConic1.getD(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getE(), outConic1.getE(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getF(), outConic1.getF(), ABSOLUTE_ERROR);

        assertEquals(expectedConic.getA(), outConic2.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getB(), outConic2.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getC(), outConic2.getC(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getD(), outConic2.getD(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getE(), outConic2.getE(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getF(), outConic2.getF(), ABSOLUTE_ERROR);

        transformation.transform(conic);

        // check correctness
        conic.normalize();

        assertEquals(expectedConic.getA(), conic.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getB(), conic.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getC(), conic.getC(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getD(), conic.getD(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getE(), conic.getE(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getF(), conic.getF(), ABSOLUTE_ERROR);
    }

    @Test
    void transform_whenConicAndPoints_returnsExpectedResult() throws AlgebraException, GeometryException {

        // create Conic from 5 points
        Conic conic = null;
        Point2D point1;
        Point2D point2;
        Point2D point3;
        Point2D point4;
        Point2D point5;
        do {
            final var m = Matrix.createWithUniformRandomValues(5, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            point1 = new HomogeneousPoint2D(m.getElementAt(0, 0),
                    m.getElementAt(0, 1), 1.0);
            point2 = new HomogeneousPoint2D(m.getElementAt(1, 0),
                    m.getElementAt(1, 1), 1.0);
            point3 = new HomogeneousPoint2D(m.getElementAt(2, 0),
                    m.getElementAt(2, 1), 1.0);
            point4 = new HomogeneousPoint2D(m.getElementAt(3, 0),
                    m.getElementAt(3, 1), 1.0);
            point5 = new HomogeneousPoint2D(m.getElementAt(4, 0),
                    m.getElementAt(4, 1), 1.0);

            try {
                conic = new Conic(point1, point2, point3, point4, point5);
            } catch (final GeometryException ignore) {
                // if points are not valid, repeat
            }
        } while (conic == null);

        // check that points belong to conic
        assertTrue(conic.isLocus(point1, ABSOLUTE_ERROR));
        assertTrue(conic.isLocus(point2, ABSOLUTE_ERROR));
        assertTrue(conic.isLocus(point3, ABSOLUTE_ERROR));
        assertTrue(conic.isLocus(point4, ABSOLUTE_ERROR));
        assertTrue(conic.isLocus(point5, ABSOLUTE_ERROR));

        // create transformation
        final var randomizer = new UniformRandomizer();

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        // compute expected value
        final var expectedConic = new Conic();
        transformConic(conic, expectedConic, transformation);
        expectedConic.normalize();

        // transform conic and points
        final var outConic = transformation.transformAndReturnNew(conic);
        final var outPoint1 = transformation.transformAndReturnNew(point1);
        final var outPoint2 = transformation.transformAndReturnNew(point2);
        final var outPoint3 = transformation.transformAndReturnNew(point3);
        final var outPoint4 = transformation.transformAndReturnNew(point4);
        final var outPoint5 = transformation.transformAndReturnNew(point5);

        // check that transformed points still belong to transformed conic
        assertTrue(outConic.isLocus(outPoint1, ABSOLUTE_ERROR));
        assertTrue(outConic.isLocus(outPoint2, ABSOLUTE_ERROR));
        assertTrue(outConic.isLocus(outPoint3, ABSOLUTE_ERROR));
        assertTrue(outConic.isLocus(outPoint4, ABSOLUTE_ERROR));
        assertTrue(outConic.isLocus(outPoint5, ABSOLUTE_ERROR));

        // check conic correctness
        outConic.normalize();

        assertEquals(expectedConic.getA(), outConic.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getB(), outConic.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getC(), outConic.getC(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getD(), outConic.getD(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getE(), outConic.getE(), ABSOLUTE_ERROR);
        assertEquals(expectedConic.getF(), outConic.getF(), ABSOLUTE_ERROR);
    }

    @Test
    void transform_whenDualConic_returnsExpectedResult() throws NonSymmetricMatrixException, AlgebraException {

        final var randomizer = new UniformRandomizer();

        // create input conic
        // Constructor with params
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var dualConic = new DualConic(a, b, c, d, e, f);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        // compute expected value
        final var expectedDualConic = new DualConic();
        transformDualConic(dualConic, expectedDualConic, transformation);
        expectedDualConic.normalize();

        // make transformation
        final var outDualConic1 = transformation.transformAndReturnNew(dualConic);
        final var outDualConic2 = new DualConic();
        transformation.transform(dualConic, outDualConic2);

        // check correctness
        outDualConic1.normalize();
        outDualConic2.normalize();

        assertEquals(expectedDualConic.getA(), outDualConic1.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getB(), outDualConic1.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getC(), outDualConic1.getC(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getD(), outDualConic1.getD(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getE(), outDualConic1.getE(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getF(), outDualConic1.getF(), ABSOLUTE_ERROR);

        assertEquals(expectedDualConic.getA(), outDualConic2.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getB(), outDualConic2.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getC(), outDualConic2.getC(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getD(), outDualConic2.getD(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getE(), outDualConic2.getE(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getF(), outDualConic2.getF(), ABSOLUTE_ERROR);

        transformation.transform(dualConic);

        // check correctness
        dualConic.normalize();

        assertEquals(expectedDualConic.getA(), dualConic.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getB(), dualConic.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getC(), dualConic.getC(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getD(), dualConic.getD(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getE(), dualConic.getE(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getF(), dualConic.getF(), ABSOLUTE_ERROR);
    }

    @Test
    void transform_whenDualConicAndLines_returnsExpectedResult() throws AlgebraException, GeometryException {

        // create dual conic from 5 lines
        DualConic dualConic = null;
        Line2D line1;
        Line2D line2;
        Line2D line3;
        Line2D line4;
        Line2D line5;
        do {
            final var m = Matrix.createWithUniformRandomValues(5, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            line1 = new Line2D(m.getElementAt(0, 0), m.getElementAt(0, 1),
                    m.getElementAt(0, 2));
            line2 = new Line2D(m.getElementAt(1, 0), m.getElementAt(1, 1),
                    m.getElementAt(1, 2));
            line3 = new Line2D(m.getElementAt(2, 0), m.getElementAt(2, 1),
                    m.getElementAt(2, 2));
            line4 = new Line2D(m.getElementAt(3, 0), m.getElementAt(3, 1),
                    m.getElementAt(3, 2));
            line5 = new Line2D(m.getElementAt(4, 0), m.getElementAt(4, 1),
                    m.getElementAt(4, 2));

            line1.normalize();
            line2.normalize();
            line3.normalize();
            line4.normalize();
            line5.normalize();

            try {
                dualConic = new DualConic(line1, line2, line3, line4, line5);
            } catch (final GeometryException ignore) {
                // if lines are not valid, repeat
            }
        } while (dualConic == null);

        // check that lines belong to dual conic
        assertTrue(dualConic.isLocus(line1, ABSOLUTE_ERROR));
        assertTrue(dualConic.isLocus(line2, ABSOLUTE_ERROR));
        assertTrue(dualConic.isLocus(line3, ABSOLUTE_ERROR));
        assertTrue(dualConic.isLocus(line4, ABSOLUTE_ERROR));
        assertTrue(dualConic.isLocus(line5, ABSOLUTE_ERROR));

        // create transformation
        final var randomizer = new UniformRandomizer();

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        // compute expected value
        final var expectedDualConic = new DualConic();
        transformDualConic(dualConic, expectedDualConic, transformation);
        expectedDualConic.normalize();

        // transform dual conic and lines
        final var outDualConic = transformation.transformAndReturnNew(dualConic);
        final var outLine1 = transformation.transformAndReturnNew(line1);
        final var outLine2 = transformation.transformAndReturnNew(line2);
        final var outLine3 = transformation.transformAndReturnNew(line3);
        final var outLine4 = transformation.transformAndReturnNew(line4);
        final var outLine5 = transformation.transformAndReturnNew(line5);

        // check that transformed lines still belong to transformed dual conic
        assertTrue(outDualConic.isLocus(outLine1, ABSOLUTE_ERROR));
        assertTrue(outDualConic.isLocus(outLine2, ABSOLUTE_ERROR));
        assertTrue(outDualConic.isLocus(outLine3, ABSOLUTE_ERROR));
        assertTrue(outDualConic.isLocus(outLine4, ABSOLUTE_ERROR));
        assertTrue(outDualConic.isLocus(outLine5, ABSOLUTE_ERROR));

        // check dual conic correctness
        outDualConic.normalize();

        assertEquals(expectedDualConic.getA(), outDualConic.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getB(), outDualConic.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getC(), outDualConic.getC(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getD(), outDualConic.getD(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getE(), outDualConic.getE(), ABSOLUTE_ERROR);
        assertEquals(expectedDualConic.getF(), outDualConic.getF(), ABSOLUTE_ERROR);
    }

    @Test
    void transform_whenLine_returnsExpectedResult() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var params = new double[Line2D.LINE_NUMBER_PARAMS];
        randomizer.fill(params, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var line = new Line2D(params);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var expectedLine = new Line2D();
        transformLine(line, expectedLine, transformation);
        expectedLine.normalize();

        final var outLine1 = transformation.transformAndReturnNew(line);
        final var outLine2 = new Line2D();
        transformation.transform(line, outLine2);

        outLine1.normalize();
        outLine2.normalize();

        // check correctness
        assertEquals(expectedLine.getA(), outLine1.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedLine.getB(), outLine1.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedLine.getC(), outLine1.getC(), ABSOLUTE_ERROR);

        assertEquals(expectedLine.getA(), outLine2.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedLine.getB(), outLine2.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedLine.getC(), outLine2.getC(), ABSOLUTE_ERROR);

        transformation.transform(line);

        line.normalize();

        // check correctness
        assertEquals(expectedLine.getA(), line.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedLine.getB(), line.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedLine.getC(), line.getC(), ABSOLUTE_ERROR);
    }

    @Test
    void transform_whenLineAndPoints_returnsExpectedResult() throws AlgebraException {
        // create line from 2 points
        var m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();

        // ensure we create a matrix with 2 non-linear dependent rows
        while (decomposer.getRank() < 2) {
            m = Matrix.createWithUniformRandomValues(2, HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            decomposer.setInputMatrix(m);
            decomposer.decompose();
        }

        final var point1 = new HomogeneousPoint2D(m.getElementAt(0, 0),
                m.getElementAt(0, 1),
                m.getElementAt(0, 2));
        final Point2D point2 = new HomogeneousPoint2D(m.getElementAt(1, 0),
                m.getElementAt(1, 1),
                m.getElementAt(1, 2));

        point1.normalize();
        point2.normalize();

        final var line = new Line2D(point1, point2);

        // check that points belong to the line
        assertTrue(line.isLocus(point1));
        assertTrue(line.isLocus(point2));

        // create transformation
        final var randomizer = new UniformRandomizer();

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var expectedLine = new Line2D();
        transformLine(line, expectedLine, transformation);
        expectedLine.normalize();

        // transform line and points
        final var outLine = transformation.transformAndReturnNew(line);
        final var outPoint1 = transformation.transformAndReturnNew(point1);
        final var outPoint2 = transformation.transformAndReturnNew(point2);

        // check that transformed points still belong to transformed line
        assertTrue(outLine.isLocus(outPoint1));
        assertTrue(outLine.isLocus(outPoint2));

        // check line correctness
        outLine.normalize();

        assertEquals(expectedLine.getA(), outLine.getA(), ABSOLUTE_ERROR);
        assertEquals(expectedLine.getB(), outLine.getB(), ABSOLUTE_ERROR);
        assertEquals(expectedLine.getC(), outLine.getC(), ABSOLUTE_ERROR);
    }

    @Test
    void transformLines_whenValid_returnsExpectedResult() throws AlgebraException {

        final var randomizer = new UniformRandomizer();
        final var size = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var inputLines = new ArrayList<Line2D>(size);
        final var expectedLines = new ArrayList<Line2D>(size);
        for (var i = 0; i < size; i++) {
            final var params = new double[Line2D.LINE_NUMBER_PARAMS];
            randomizer.fill(params, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var line = new Line2D(params);
            inputLines.add(line);

            final var expectedLine = new Line2D();
            transformLine(line, expectedLine, transformation);

            expectedLines.add(expectedLine);
        }

        final var outLines1 = transformation.transformLinesAndReturnNew(inputLines);
        final var outLines2 = new ArrayList<Line2D>();
        transformation.transformLines(inputLines, outLines2);

        // check correctness
        assertEquals(outLines1.size(), inputLines.size());
        assertEquals(outLines2.size(), inputLines.size());
        for (var i = 0; i < size; i++) {
            final var expectedLine = expectedLines.get(i);

            final var outLine1 = outLines1.get(i);
            final var outLine2 = outLines2.get(i);

            expectedLine.normalize();
            outLine1.normalize();
            outLine2.normalize();

            // check correctness
            assertEquals(expectedLine.getA(), outLine1.getA(), ABSOLUTE_ERROR);
            assertEquals(expectedLine.getB(), outLine1.getB(), ABSOLUTE_ERROR);
            assertEquals(expectedLine.getC(), outLine1.getC(), ABSOLUTE_ERROR);

            assertEquals(expectedLine.getA(), outLine2.getA(), ABSOLUTE_ERROR);
            assertEquals(expectedLine.getB(), outLine2.getB(), ABSOLUTE_ERROR);
            assertEquals(expectedLine.getC(), outLine2.getC(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void transformAndOverwriteLines_whenValid_returnsExpectedResult() throws AlgebraException {

        final var randomizer = new UniformRandomizer();
        final var size = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var inputLines = new ArrayList<Line2D>(size);
        final var expectedLines = new ArrayList<Line2D>(size);
        for (var i = 0; i < size; i++) {
            final var params = new double[Line2D.LINE_NUMBER_PARAMS];
            randomizer.fill(params, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var line = new Line2D(params);
            inputLines.add(line);

            final var expectedLine = new Line2D();
            transformLine(line, expectedLine, transformation);

            expectedLines.add(expectedLine);
        }

        transformation.transformAndOverwriteLines(inputLines);

        // check correctness
        assertEquals(inputLines.size(), size);
        for (var i = 0; i < size; i++) {
            final var expectedLine = expectedLines.get(i);

            final var line = inputLines.get(i);

            expectedLine.normalize();
            line.normalize();

            // check correctness
            assertEquals(expectedLine.getA(), line.getA(), ABSOLUTE_ERROR);
            assertEquals(expectedLine.getB(), line.getB(), ABSOLUTE_ERROR);
            assertEquals(expectedLine.getC(), line.getC(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void transform_whenPolygon_returnsExpectedResult() throws NotEnoughVerticesException {
        final var randomizer = new UniformRandomizer();
        final var size = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var inputPoints = new ArrayList<Point2D>(size);
        final var expectedPoints = new ArrayList<Point2D>(size);
        for (var i = 0; i < size; i++) {
            final var coords = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
            randomizer.fill(coords, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var point = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES, coords);
            inputPoints.add(point);

            final var expectedPoint = Point2D.create();
            transformPoint(point, expectedPoint, rotation, translation, scale);

            expectedPoints.add(expectedPoint);
        }

        final var inputPolygon = new Polygon2D(inputPoints);
        final var expectedPolygon = new Polygon2D(expectedPoints);


        final var outPolygon1 = transformation.transformAndReturnNew(inputPolygon);
        final var outPolygon2 = new Polygon2D(inputPoints);
        transformation.transform(inputPolygon, outPolygon2);

        // check correctness
        assertEquals(outPolygon1.getVertices().size(), inputPolygon.getVertices().size());
        assertEquals(outPolygon2.getVertices().size(), inputPolygon.getVertices().size());
        for (var i = 0; i < size; i++) {
            final var expectedPoint = expectedPolygon.getVertices().get(i);

            final var outPoint1 = outPolygon1.getVertices().get(i);
            final var outPoint2 = outPolygon2.getVertices().get(i);

            assertTrue(outPoint1.equals(expectedPoint, ABSOLUTE_ERROR));
            assertTrue(outPoint2.equals(expectedPoint, ABSOLUTE_ERROR));
        }

        transformation.transform(inputPolygon);

        // check correctness
        assertEquals(expectedPolygon.getVertices().size(), inputPolygon.getVertices().size());
        for (var i = 0; i < size; i++) {
            final var expectedPoint = expectedPolygon.getVertices().get(i);

            final var outPoint = outPolygon1.getVertices().get(i);

            assertTrue(outPoint.equals(expectedPoint, ABSOLUTE_ERROR));
        }
    }

    @Test
    void transform_whenTriangle_returnsExpectedResult() {
        final var randomizer = new UniformRandomizer();
        final var size = Triangle2D.NUM_VERTICES;

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var inputPoints = new ArrayList<Point2D>(size);
        final var expectedPoints = new ArrayList<Point2D>(size);
        for (var i = 0; i < size; i++) {
            final var coords = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
            randomizer.fill(coords, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var point = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES, coords);
            inputPoints.add(point);

            final var expectedPoint = Point2D.create();
            transformPoint(point, expectedPoint, rotation, translation, scale);

            expectedPoints.add(expectedPoint);
        }

        final var inputTriangle = new Triangle2D(inputPoints.get(0), inputPoints.get(1), inputPoints.get(2));
        final var expectedTriangle = new Triangle2D(expectedPoints.get(0), expectedPoints.get(1),
                expectedPoints.get(2));

        final var outTriangle1 = transformation.transformAndReturnNew(inputTriangle);
        final var outTriangle2 = new Triangle2D(
                new InhomogeneousPoint2D(inputPoints.get(0)),
                new InhomogeneousPoint2D(inputPoints.get(1)),
                new InhomogeneousPoint2D(inputPoints.get(2)));
        transformation.transform(inputTriangle, outTriangle2);

        // check correctness
        for (var i = 0; i < size; i++) {
            final var expectedPoint = expectedTriangle.getVertices().get(i);

            final var outPoint1 = outTriangle1.getVertices().get(i);
            final var outPoint2 = outTriangle2.getVertices().get(i);

            assertTrue(outPoint1.equals(expectedPoint, ABSOLUTE_ERROR));
            assertTrue(outPoint2.equals(expectedPoint, ABSOLUTE_ERROR));
        }

        transformation.transform(inputTriangle);

        // check correctness
        for (var i = 0; i < size; i++) {
            final var expectedPoint = expectedTriangle.getVertices().get(i);

            final var outPoint = inputTriangle.getVertices().get(i);

            assertTrue(outPoint.equals(expectedPoint, ABSOLUTE_ERROR));
        }
    }

    @Test
    void inverse_whenValid_returnsInverseTransformation() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var invTransformation1 = transformation.inverseAndReturnNew();
        final var invTransformation2 = new MetricTransformation2D();
        transformation.inverse(invTransformation2);

        // check that inverse transformation matrix is the inverse matrix of
        // current transformation
        assertTrue(invTransformation1.asMatrix().multiplyAndReturnNew(
                transformation.asMatrix()).equals(Matrix.identity(MetricTransformation2D.HOM_COORDS,
                MetricTransformation2D.HOM_COORDS), ABSOLUTE_ERROR));

        assertTrue(invTransformation2.asMatrix().multiplyAndReturnNew(
                transformation.asMatrix()).equals(Matrix.identity(MetricTransformation2D.HOM_COORDS,
                MetricTransformation2D.HOM_COORDS), ABSOLUTE_ERROR));

        // test transforming a random point by transformation and then by its
        // inverse to ensure it remains the same
        final var params = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
        randomizer.fill(params, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var inputPoint = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES, params);

        final var transfPoint = transformation.transformAndReturnNew(inputPoint);

        final var invTransfPoint1 = invTransformation1.transformAndReturnNew(transfPoint);
        final var invTransfPoint2 = invTransformation2.transformAndReturnNew(transfPoint);

        // check correctness
        assertTrue(inputPoint.equals(invTransfPoint1, ABSOLUTE_ERROR));
        assertTrue(inputPoint.equals(invTransfPoint2, ABSOLUTE_ERROR));

        // try inverting original transformation
        transformation.inverse();
        final var outPoint = transformation.transformAndReturnNew(transfPoint);

        assertTrue(inputPoint.equals(outPoint, ABSOLUTE_ERROR));
    }

    @Test
    void toMetric_whenValid_returnsEquivalentMetricTransformation() {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var rotation = new Rotation2D(theta);

        final var translation = new double[EuclideanTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var expectedMatrix = transformation.asMatrix();

        final var metricMatrix = transformation.toMetric().asMatrix();

        // check correctness
        assertTrue(expectedMatrix.equals(metricMatrix, ABSOLUTE_ERROR));
    }

    @Test
    void toAffine_whenValid_returnsEquivalentAffineTransformation() {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var rotation = new Rotation2D(theta);

        final var translation = new double[EuclideanTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var expectedMatrix = transformation.asMatrix();

        final var metricMatrix = transformation.toAffine().asMatrix();

        // check correctness
        assertTrue(expectedMatrix.equals(metricMatrix, ABSOLUTE_ERROR));
    }

    @Test
    void combine_whenValid_returnsComposedTransformation() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        final var theta1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var theta2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var rotation1 = new Rotation2D(theta1);
        final var rotation2 = new Rotation2D(theta2);

        final var translation1 = new double[EuclideanTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation1, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var translation2 = new double[EuclideanTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation2, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var scale1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scale2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        var transformation1 = new MetricTransformation2D(rotation1, translation1, scale1);
        final var transformation2 = new MetricTransformation2D(rotation2, translation2, scale2);

        var expectedMatrix = transformation1.asMatrix().multiplyAndReturnNew(transformation2.asMatrix());

        var expectedRotation = rotation1.combineAndReturnNew(rotation2);
        var rotM1 = rotation1.asInhomogeneousMatrix();
        var t2 = Matrix.newFromArray(translation2, true);
        rotM1.multiply(t2);
        rotM1.multiplyByScalar(scale1);
        var expectedTranslation = rotM1.toArray();
        ArrayUtils.sum(expectedTranslation, translation1, expectedTranslation);
        var expectedScale = scale1 * scale2;

        // combine and return result as a new transformation
        var transformation3 = transformation1.combineAndReturnNew(transformation2);
        // combine into transformation1
        transformation1.combine(transformation2);

        // both matrices m1 and m3 need to be equal
        var m3 = transformation3.asMatrix();
        var m1 = transformation1.asMatrix();

        // check correctness
        assertTrue(m1.equals(m3, ABSOLUTE_ERROR));

        // besides, resulting transformation matrices need to be equal to
        // expected matrix
        assertTrue(m1.equals(expectedMatrix, ABSOLUTE_ERROR));
        assertTrue(m3.equals(expectedMatrix, ABSOLUTE_ERROR));

        // check also correctness of rotation and translation
        assertEquals(expectedRotation.getTheta(), transformation1.getRotation().getTheta(), ABSOLUTE_ERROR);
        assertEquals(expectedRotation.getTheta(), transformation3.getRotation().getTheta(), ABSOLUTE_ERROR);

        assertArrayEquals(expectedTranslation, transformation1.getTranslation(), ABSOLUTE_ERROR);
        assertArrayEquals(expectedTranslation, transformation3.getTranslation(), ABSOLUTE_ERROR);

        assertEquals(expectedScale, transformation1.getScale(), ABSOLUTE_ERROR);
        assertEquals(expectedScale, transformation3.getScale(), ABSOLUTE_ERROR);

        // now try combining with Euclidean transformations
        transformation1 = new MetricTransformation2D(rotation1, translation1, scale1);
        var euclideanTransformation = new EuclideanTransformation2D(rotation2, translation2);

        expectedMatrix = transformation1.asMatrix().multiplyAndReturnNew(euclideanTransformation.asMatrix());
        expectedRotation = rotation1.combineAndReturnNew(rotation2);
        rotM1 = rotation1.asInhomogeneousMatrix();
        t2 = Matrix.newFromArray(translation2, true);
        rotM1.multiply(t2);
        rotM1.multiplyByScalar(scale1);
        expectedTranslation = rotM1.toArray();
        ArrayUtils.sum(expectedTranslation, translation1, expectedTranslation);
        // scale2 is assumed to be 1 because
        // transformation is Euclidean
        expectedScale = scale1;

        // combine and return result as a new transformation
        transformation3 = transformation1.combineAndReturnNew(euclideanTransformation);
        // combine into transformation1
        transformation1.combine(euclideanTransformation);

        // both matrices m1 and m3 need to be equal
        m3 = transformation3.asMatrix();
        m1 = transformation1.asMatrix();

        // check correctness
        assertTrue(m1.equals(m3, ABSOLUTE_ERROR));

        // besides, resulting transformation matrices need to be equal to
        // expected matrix
        assertTrue(m1.equals(expectedMatrix, ABSOLUTE_ERROR));
        assertTrue(m3.equals(expectedMatrix, ABSOLUTE_ERROR));

        // check also correctness of rotation and translation
        assertEquals(expectedRotation.getTheta(), transformation1.getRotation().getTheta(), ABSOLUTE_ERROR);
        assertEquals(expectedRotation.getTheta(), transformation3.getRotation().getTheta(), ABSOLUTE_ERROR);

        assertArrayEquals(expectedTranslation, transformation1.getTranslation(), ABSOLUTE_ERROR);
        assertArrayEquals(expectedTranslation, transformation3.getTranslation(), ABSOLUTE_ERROR);

        assertEquals(expectedScale, transformation1.getScale(), ABSOLUTE_ERROR);
        assertEquals(expectedScale, transformation3.getScale(), ABSOLUTE_ERROR);
    }

    @Test
    void setTransformationFromPoints_whenValidPoints_setsExpectedTransformation() throws CoincidentPointsException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES2, MAX_ANGLE_DEGREES2));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[EuclideanTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_TRANSLATION2, MAX_TRANSLATION2);
        final var scale = randomizer.nextDouble(MIN_SCALE2, MAX_SCALE2);

        final var transformation = new MetricTransformation2D(rotation, translation, scale);

        final var inputPoint1 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var inputPoint2 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var inputPoint3 = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var outputPoint1 = transformation.transformAndReturnNew(inputPoint1);
        final var outputPoint2 = transformation.transformAndReturnNew(inputPoint2);
        final var outputPoint3 = transformation.transformAndReturnNew(inputPoint3);

        final var transformation2 = new MetricTransformation2D();
        transformation2.setTransformationFromPoints(inputPoint1, inputPoint2, inputPoint3, outputPoint1, outputPoint2,
                outputPoint3);

        // check correctness
        final var rotation2 = transformation2.getRotation();
        final var translation2 = transformation2.getTranslation();

        assertEquals(rotation.getTheta(), rotation2.getTheta(), ABSOLUTE_ERROR);
        assertArrayEquals(translation, translation2, ABSOLUTE_ERROR);
        assertEquals(scale, transformation2.getScale(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the transformation is recovered from 3 corresponding lines
     * and that provided lines are not modified.
     *
     * @throws AlgebraException         never thrown.
     * @throws CoincidentLinesException never thrown.
     */
    @Test
    void setTransformationFromLines_whenValidLines_setsExpectedTransformation() throws AlgebraException,
            CoincidentLinesException {
        final var transformation = createRandomTransformation();
        final var inputLines = createTriangleLines();
        final var outputLines = transformLines(transformation, inputLines);

        final var inputCopies = copyLines(inputLines);
        final var outputCopies = copyLines(outputLines);

        final var transformation2 = new MetricTransformation2D();
        transformation2.setTransformationFromLines(inputLines[0], inputLines[1], inputLines[2], outputLines[0],
                outputLines[1], outputLines[2]);

        // check correctness
        assertEquals(transformation.getRotation().getTheta(), transformation2.getRotation().getTheta(),
                LINE_ABSOLUTE_ERROR);
        assertArrayEquals(transformation.getTranslation(), transformation2.getTranslation(), LINE_ABSOLUTE_ERROR);
        assertEquals(transformation.getScale(), transformation2.getScale(), LINE_ABSOLUTE_ERROR);

        // check that provided lines have not been modified
        assertLinesUnchanged(inputCopies, inputLines);
        assertLinesUnchanged(outputCopies, outputLines);
    }

    /**
     * Checks that the constructor from lines recovers the same transformation
     * as the setter and does not modify provided lines.
     *
     * @throws AlgebraException         never thrown.
     * @throws CoincidentLinesException never thrown.
     */
    @Test
    void constructor_whenValidLines_matchesSetTransformationFromLines() throws AlgebraException,
            CoincidentLinesException {
        final var transformation = createRandomTransformation();
        final var inputLines = createTriangleLines();
        final var outputLines = transformLines(transformation, inputLines);

        final var inputCopies = copyLines(inputLines);
        final var outputCopies = copyLines(outputLines);

        final var transformation2 = new MetricTransformation2D(inputLines[0], inputLines[1], inputLines[2],
                outputLines[0], outputLines[1], outputLines[2]);

        final var transformation3 = new MetricTransformation2D();
        transformation3.setTransformationFromLines(inputLines[0], inputLines[1], inputLines[2], outputLines[0],
                outputLines[1], outputLines[2]);

        // check correctness
        assertEquals(transformation.getRotation().getTheta(), transformation2.getRotation().getTheta(),
                LINE_ABSOLUTE_ERROR);
        assertArrayEquals(transformation.getTranslation(), transformation2.getTranslation(), LINE_ABSOLUTE_ERROR);
        assertEquals(transformation.getScale(), transformation2.getScale(), LINE_ABSOLUTE_ERROR);

        // check that constructor and setter agree
        assertEquals(transformation3.getRotation().getTheta(), transformation2.getRotation().getTheta(),
                ABSOLUTE_ERROR);
        assertArrayEquals(transformation3.getTranslation(), transformation2.getTranslation(), ABSOLUTE_ERROR);
        assertEquals(transformation3.getScale(), transformation2.getScale(), ABSOLUTE_ERROR);

        // check that provided lines have not been modified
        assertLinesUnchanged(inputCopies, inputLines);
        assertLinesUnchanged(outputCopies, outputLines);
    }

    /**
     * Checks that the transformation is recovered when output lines have
     * flipped signs and the rotation is close to pi.
     *
     * @throws AlgebraException         never thrown.
     * @throws CoincidentLinesException never thrown.
     */
    @Test
    void setTransformationFromLines_whenFlippedOutputLinesAndRotationNearPi_setsExpectedTransformation()
            throws AlgebraException, CoincidentLinesException {
        final var randomizer = new UniformRandomizer();
        final var translation = new double[EuclideanTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_TRANSLATION2, MAX_TRANSLATION2);
        final var scale = randomizer.nextDouble(MIN_SCALE2, MAX_SCALE2);
        final var transformation = new MetricTransformation2D(new Rotation2D(NEAR_PI_ANGLE), translation, scale);

        final var inputLines = createTriangleLines();
        final var outputLines = transformLines(transformation, inputLines);
        for (final var line : outputLines) {
            line.setParameters(-line.getA(), -line.getB(), -line.getC());
        }

        final var transformation2 = new MetricTransformation2D();
        transformation2.setTransformationFromLines(inputLines[0], inputLines[1], inputLines[2], outputLines[0],
                outputLines[1], outputLines[2]);

        // check correctness (angles compared modulo 2*pi)
        final var angleDiff = transformation2.getRotation().getTheta() - NEAR_PI_ANGLE;
        assertEquals(0.0, Math.sin(angleDiff), LINE_ABSOLUTE_ERROR);
        assertEquals(1.0, Math.cos(angleDiff), LINE_ABSOLUTE_ERROR);
        assertArrayEquals(translation, transformation2.getTranslation(), LINE_ABSOLUTE_ERROR);
        assertEquals(scale, transformation2.getScale(), LINE_ABSOLUTE_ERROR);
    }

    /**
     * Checks that parallel lines are rejected as degenerate by the setter.
     */
    @Test
    void setTransformationFromLines_whenParallelLines_throwsCoincidentLinesException() {
        final var transformation = new MetricTransformation2D();
        final var inputLine1 = new Line2D(1.0, 2.0, 3.0);
        final var inputLine2 = new Line2D(2.0, 4.0, -1.0);
        final var inputLine3 = new Line2D(-1.0, -2.0, 7.0);
        final var outputLine1 = new Line2D(2.0, -1.0, 3.0);
        final var outputLine2 = new Line2D(2.0, -1.0, 5.0);
        final var outputLine3 = new Line2D(-2.0, 1.0, 2.0);

        assertThrows(CoincidentLinesException.class, () -> transformation.setTransformationFromLines(inputLine1,
                inputLine2, inputLine3, outputLine1, outputLine2, outputLine3));
    }

    /**
     * Checks that lines concurrent at a single point are rejected as
     * degenerate by the constructor, because the scale cannot be observed.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void constructor_whenConcurrentLines_throwsCoincidentLinesException() throws AlgebraException {
        final var transformation = createRandomTransformation();
        final var point = new InhomogeneousPoint2D(TRIANGLE_X1, TRIANGLE_Y1);
        final var inputLines = new Line2D[]{
                new Line2D(point, new double[]{1.0, 0.0}),
                new Line2D(point, new double[]{0.0, 1.0}),
                new Line2D(point, new double[]{1.0, 1.0})
        };
        final var outputLines = transformLines(transformation, inputLines);

        assertThrows(CoincidentLinesException.class, () -> new MetricTransformation2D(inputLines[0],
                inputLines[1], inputLines[2], outputLines[0], outputLines[1], outputLines[2]));
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[MetricTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var transformation1 = new MetricTransformation2D(rotation, translation, scale);

        // check
        assertSame(rotation, transformation1.getRotation());
        assertSame(translation, transformation1.getTranslation());
        assertEquals(scale, transformation1.getScale(), 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(transformation1);
        final var transformation2 = SerializationHelper.<MetricTransformation2D>deserialize(bytes);

        // check
        assertEquals(transformation1.getRotation(), transformation2.getRotation());
        assertNotSame(transformation1.getRotation(), transformation2.getRotation());
        assertArrayEquals(transformation1.getTranslation(), transformation2.getTranslation(), 0.0);
        assertNotSame(transformation1.getTranslation(), transformation2.getTranslation());
        assertEquals(transformation1.getScale(), transformation2.getScale(), 0.0);
    }

    @Test
    void fromMatrix_whenAsMatrixRoundTrip_restoresScaleRotationAndTranslation()
            throws InvalidTransformationMatrixException {
        final var original = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, 2.5);
        final var m = original.asMatrix();

        final var result = new MetricTransformation2D();
        result.fromMatrix(m);

        assertEquals(2.5, result.getScale(), ABSOLUTE_ERROR);
        assertEquals(0.7, result.getRotation().getTheta(), ABSOLUTE_ERROR);
        assertArrayEquals(original.getTranslation(), result.getTranslation(), ABSOLUTE_ERROR);
        assertTrue(m.equals(result.asMatrix(), ABSOLUTE_ERROR));
        assertTrue(MetricTransformation2D.isValidMatrix(m));
    }

    @Test
    void fromMatrix_whenMatrixIsNotNormalized_restoresTransformation() throws InvalidTransformationMatrixException {
        final var original = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, 0.4);
        final var m = original.asMatrix();
        m.multiplyByScalar(-3.0);

        final var result = new MetricTransformation2D();
        result.fromMatrix(m, MetricTransformation2D.DEFAULT_MATRIX_THRESHOLD);

        assertEquals(0.4, result.getScale(), ABSOLUTE_ERROR);
        assertTrue(original.asMatrix().equals(result.asMatrix(), ABSOLUTE_ERROR));
    }

    @Test
    void fromMatrix_whenScaleIsOne_restoresEuclideanTransformation() throws InvalidTransformationMatrixException {
        final var original = new EuclideanTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0});

        final var result = new MetricTransformation2D();
        result.fromMatrix(original.asMatrix());

        assertEquals(1.0, result.getScale(), ABSOLUTE_ERROR);
        assertTrue(result.isEuclidean());
    }

    @Test
    void fromMatrix_whenNonSimilarity_throwsInvalidTransformationMatrixException() throws WrongSizeException {
        final var m = Matrix.identity(HOM_COORDS, HOM_COORDS);
        m.setElementAt(0, 0, 3.0);

        final var transformation = new MetricTransformation2D();
        assertThrows(InvalidTransformationMatrixException.class, () -> transformation.fromMatrix(m));
        assertFalse(MetricTransformation2D.isValidMatrix(m));
    }

    @Test
    void fromMatrix_whenWrongSize_throwsInvalidTransformationMatrixException() throws WrongSizeException {
        final var m = new Matrix(HOM_COORDS + 1, HOM_COORDS + 1);
        final var transformation = new MetricTransformation2D();
        assertThrows(InvalidTransformationMatrixException.class, () -> transformation.fromMatrix(m));
    }

    @Test
    void fromMatrix_whenBadLastRow_throwsInvalidTransformationMatrixException() throws WrongSizeException {
        final var m = Matrix.identity(HOM_COORDS, HOM_COORDS);
        m.setElementAt(HOM_COORDS - 1, 0, 0.5);
        final var transformation = new MetricTransformation2D();
        assertThrows(InvalidTransformationMatrixException.class, () -> transformation.fromMatrix(m));
    }

    @Test
    void fromMatrix_whenSingular_throwsInvalidTransformationMatrixException() throws WrongSizeException {
        final var m = new Matrix(HOM_COORDS, HOM_COORDS);
        m.setElementAt(HOM_COORDS - 1, HOM_COORDS - 1, 1.0);
        final var transformation = new MetricTransformation2D();
        assertThrows(InvalidTransformationMatrixException.class, () -> transformation.fromMatrix(m));
    }

    @Test
    void fromMatrix_whenNegativeThreshold_throwsIllegalArgumentException() throws WrongSizeException {
        final var m = Matrix.identity(HOM_COORDS, HOM_COORDS);
        final var transformation = new MetricTransformation2D();
        assertThrows(IllegalArgumentException.class, () -> transformation.fromMatrix(m, -1.0));
        assertThrows(IllegalArgumentException.class, () -> MetricTransformation2D.isValidMatrix(m, -1.0));
    }

    @Test
    void toMetric_whenResultProvided_storesIndependentCopyWithScale() {
        final var original = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, 2.5);

        final var result = new MetricTransformation2D();
        original.toMetric(result);

        assertEquals(2.5, result.getScale(), 0.0);
        assertTrue(original.asMatrix().equals(result.asMatrix(), ABSOLUTE_ERROR));
        assertNotSame(original.getTranslation(), result.getTranslation());
        assertNotSame(original.getRotation(), result.getRotation());
    }

    @Test
    void toAffine_whenResultProvided_usesScaleAndStoresIndependentCopy() {
        final var original = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, 2.5);

        final var result = new AffineTransformation2D();
        original.toAffine(result);

        assertTrue(original.asMatrix().equals(result.asMatrix(), ABSOLUTE_ERROR));
        assertNotSame(original.getTranslation(), result.getTranslation());
        assertTrue(original.asMatrix().equals(original.toAffine().asMatrix(), ABSOLUTE_ERROR));
    }

    @Test
    void toProjective_whenCalled_usesScale() {
        final var original = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, 2.5);

        final var result = new ProjectiveTransformation2D();
        original.toProjective(result);
        final var returned = original.toProjective();

        final var expected = original.asMatrix();
        expected.multiplyByScalar(1.0 / Utils.normF(expected));
        assertTrue(expected.equals(result.getT(), ABSOLUTE_ERROR));
        assertTrue(expected.equals(returned.getT(), ABSOLUTE_ERROR));
    }

    @Test
    void toEuclidean_whenScaleIsOne_returnsEquivalentIndependentTransformation()
            throws InvalidTransformationMatrixException {
        final var original = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, 1.0);
        assertTrue(original.isEuclidean());
        assertTrue(original.isEuclidean(1e-3));

        final var result = original.toEuclidean();
        final var other = new EuclideanTransformation2D();
        original.toEuclidean(other);
        final var third = original.toEuclidean(1e-3);

        assertTrue(original.asMatrix().equals(result.asMatrix(), ABSOLUTE_ERROR));
        assertTrue(original.asMatrix().equals(other.asMatrix(), ABSOLUTE_ERROR));
        assertTrue(original.asMatrix().equals(third.asMatrix(), ABSOLUTE_ERROR));
        assertNotSame(original.getTranslation(), result.getTranslation());
        assertNotSame(original.getRotation(), result.getRotation());
    }

    @Test
    void toEuclidean_whenScaleIsNotOne_throwsInvalidTransformationMatrixException() {
        final var original = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, 2.0);
        final var result = new EuclideanTransformation2D();

        assertFalse(original.isEuclidean());
        assertThrows(InvalidTransformationMatrixException.class, original::toEuclidean);
        assertThrows(InvalidTransformationMatrixException.class, () -> original.toEuclidean(result));
        assertThrows(InvalidTransformationMatrixException.class, () -> original.toEuclidean(1e-3));
        assertTrue(original.isEuclidean(1.5));
    }

    @Test
    void toEuclidean_whenNegativeThreshold_throwsIllegalArgumentException() {
        final var original = new MetricTransformation2D();
        assertThrows(IllegalArgumentException.class, () -> original.isEuclidean(-1.0));
        assertThrows(IllegalArgumentException.class, () -> original.toEuclidean(-1.0));
    }

    @Test
    void fromMatrix_whenReflection_throwsInvalidTransformationMatrixException() throws WrongSizeException {
        final var m = Matrix.identity(HOM_COORDS, HOM_COORDS);
        m.setElementAt(0, 0, -2.0);
        m.setElementAt(1, 1, 2.0);

        final var transformation = new MetricTransformation2D();
        assertThrows(InvalidTransformationMatrixException.class, () -> transformation.fromMatrix(m));
        assertFalse(MetricTransformation2D.isValidMatrix(m));
    }

    @Test
    void isEuclidean_whenScaleIsMinusOne_returnsTrue() {
        final var transformation = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, -1.0);

        assertTrue(transformation.isEuclidean());
        assertTrue(EuclideanTransformation2D.isValidMatrix(transformation.asMatrix()));
    }

    @Test
    void toEuclidean_whenScaleIsMinusOne_returnsEquivalentTransformation()
            throws InvalidTransformationMatrixException {
        final var transformation = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, -1.0);

        final var result = transformation.toEuclidean();

        assertTrue(transformation.asMatrix().equals(result.asMatrix(), ABSOLUTE_ERROR));
    }

    @Test
    void toEuclidean_whenResultIsMetric_setsUnitScale() throws InvalidTransformationMatrixException {
        final var transformation = new MetricTransformation2D(new Rotation2D(0.7), new double[]{1.0, -2.0}, 1.0);
        final var result = new MetricTransformation2D(3.0);

        transformation.toEuclidean(result);

        assertEquals(1.0, result.getScale(), 0.0);
        assertTrue(transformation.asMatrix().equals(result.asMatrix(), ABSOLUTE_ERROR));
    }

    /**
     * Checks that the copy constructor makes an independent deep copy.
     */
    @Test
    void constructor_whenCopying_makesIndependentCopy() {
        final var source = sampleA();
        final var expected = sampleA();

        final var copy = new MetricTransformation2D(source);

        assertSameState(expected, copy);
        mutate(source);
        assertSameState(expected, copy);
        final var expectedSource = sampleA();
        final var source2 = sampleA();
        final var copy2 = new MetricTransformation2D(source2);
        mutate(copy2);
        assertSameState(expectedSource, source2);
        assertNotSame(source, copy);
    }

    /**
     * Checks that the copy constructor rejects a {@code null} argument.
     */
    @Test
    void constructor_whenCopyingNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new MetricTransformation2D((MetricTransformation2D) null));
    }

    /**
     * Checks that {@code copy()} returns an equal and independent instance of the same class, also when it
     * is called through a reference of the base type.
     */
    @Test
    void copy_whenCalled_returnsIndependentInstanceOfSameClass() {
        final var source = sampleA();
        final var expected = sampleA();

        final var copy = source.copy();
        final Transformation2D base = source;
        final var baseCopy = base.copy();

        assertSameState(expected, copy);
        assertEquals(MetricTransformation2D.class, baseCopy.getClass());
        assertSameState(expected, (MetricTransformation2D) baseCopy);
        mutate(source);
        assertSameState(expected, copy);
        assertSameState(expected, (MetricTransformation2D) baseCopy);
        final var source2 = sampleA();
        final var copy2 = source2.copy();
        mutate(copy2);
        assertSameState(expected, source2);
        assertNotSame(source, copy);
    }

    /**
     * Checks that {@code copyFrom} copies the state, keeps both instances independent in both directions and
     * does not modify the objects previously held by the destination.
     */
    @Test
    void copyFrom_whenSameClass_copiesStateAndKeepsInstancesIndependent() {
        final var source = sampleA();
        final var expected = sampleA();
        final var destination = sampleB();
        final var previous = nested(destination);
        final var previousContents = contents(previous);

        destination.copyFrom(source);

        assertSameState(expected, destination);
        assertArrayEquals(previousContents, contents(previous));
        mutate(source);
        assertSameState(expected, destination);
        final var source2 = sampleA();
        final var destination2 = sampleB();
        destination2.copyFrom(source2);
        mutate(destination2);
        assertSameState(expected, source2);
    }

    /**
     * Checks that {@code copyFrom} rejects an instance of a different concrete class and leaves the
     * destination unmodified.
     */
    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsDestination() {
        final var destination = sampleA();
        final var expected = sampleA();
        final var different = new EuclideanTransformation2D();

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(different));

        assertSameState(expected, destination);
    }

    /**
     * Checks that {@code copyFrom} rejects a {@code null} argument.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = sampleA();
        final var expected = sampleA();

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));

        assertSameState(expected, destination);
    }

    /**
     * Checks that copying an instance into itself has no effect.
     */
    @Test
    void copyFrom_whenSelf_hasNoEffect() {
        final var transformation = sampleA();
        final var expected = sampleA();

        transformation.copyFrom(transformation);

        assertSameState(expected, transformation);
    }

    /**
     * Checks that {@code copyTo} copies the state into an independent destination.
     */
    @Test
    void copyTo_whenSameClass_copiesStateIntoIndependentDestination() {
        final var source = sampleA();
        final var expected = sampleA();
        final var destination = sampleB();

        source.copyTo(destination);

        assertSameState(expected, destination);
        mutate(source);
        assertSameState(expected, destination);
    }

    /**
     * Checks that {@code copyTo} rejects a destination of a different concrete class and leaves it unmodified.
     */
    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsDestination() {
        final var source = sampleA();
        final var destination = new EuclideanTransformation2D();
        final var expected = new EuclideanTransformation2D();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(destination));

        assertEquals(expected.getClass(), destination.getClass());
        assertTrue(expected.asMatrix().equals(destination.asMatrix(), COPY_TOLERANCE));
    }

    /**
     * Checks that {@code copyTo} rejects a {@code null} destination.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = sampleA();

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    /**
     * Checks that the copy constructor keeps the scale of the source.
     */
    @Test
    void constructor_whenCopyingMetricTransformation_keepsScale() {
        final var source = sampleA();
        source.setScale(3.25);

        final var copy = new MetricTransformation2D(source);

        assertEquals(3.25, copy.getScale(), 0.0);
        assertEquals(MetricTransformation2D.class, copy.getClass());
    }

    /**
     * Checks that a metric transformation can be copied into an Euclidean one only when both are metric, and
     * that an Euclidean transformation is rejected by a metric one.
     */
    @Test
    void copyFrom_whenSourceIsEuclidean_throwsIllegalArgumentException() {
        final var destination = sampleA();
        final var euclidean = new EuclideanTransformation2D();

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(euclidean));
        assertThrows(IllegalArgumentException.class, () -> euclidean.copyFrom(destination));
        assertEquals(2.5, destination.getScale(), 0.0);
    }

    /**
     * Creates a random metric transformation.
     *
     * @return a random metric transformation.
     */
    private static MetricTransformation2D createRandomTransformation() {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES2, MAX_ANGLE_DEGREES2));
        final var rotation = new Rotation2D(theta);

        final var translation = new double[EuclideanTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_TRANSLATION2, MAX_TRANSLATION2);
        final var scale = randomizer.nextDouble(MIN_SCALE2, MAX_SCALE2);

        return new MetricTransformation2D(rotation, translation, scale);
    }

    /**
     * Creates the 3 lines containing the sides of a well-conditioned triangle.
     *
     * @return the 3 lines.
     */
    private static Line2D[] createTriangleLines() {
        final var point1 = new InhomogeneousPoint2D(TRIANGLE_X1, TRIANGLE_Y1);
        final var point2 = new InhomogeneousPoint2D(TRIANGLE_X2, TRIANGLE_Y2);
        final var point3 = new InhomogeneousPoint2D(TRIANGLE_X3, TRIANGLE_Y3);
        return new Line2D[]{new Line2D(point1, point2), new Line2D(point2, point3), new Line2D(point3, point1)};
    }

    /**
     * Transforms provided lines into new instances, leaving the input lines
     * untouched.
     *
     * @param transformation transformation to apply.
     * @param lines          lines to be transformed.
     * @return transformed lines.
     * @throws AlgebraException if transformation cannot be applied.
     */
    private static Line2D[] transformLines(final MetricTransformation2D transformation, final Line2D[] lines)
            throws AlgebraException {
        final var copies = copyLines(lines);
        final var result = new Line2D[lines.length];
        for (var i = 0; i < lines.length; i++) {
            result[i] = transformation.transformAndReturnNew(copies[i]);
        }
        return result;
    }

    /**
     * Copies provided lines.
     *
     * @param lines lines to be copied.
     * @return copies of provided lines.
     */
    private static Line2D[] copyLines(final Line2D[] lines) {
        final var result = new Line2D[lines.length];
        for (var i = 0; i < lines.length; i++) {
            result[i] = new Line2D(lines[i].getA(), lines[i].getB(), lines[i].getC());
        }
        return result;
    }

    /**
     * Asserts that provided lines have exactly the same parameters as the
     * expected ones.
     *
     * @param expected expected lines.
     * @param actual   lines to be checked.
     */
    private static void assertLinesUnchanged(final Line2D[] expected, final Line2D[] actual) {
        for (var i = 0; i < expected.length; i++) {
            assertEquals(expected[i].getA(), actual[i].getA(), 0.0);
            assertEquals(expected[i].getB(), actual[i].getB(), 0.0);
            assertEquals(expected[i].getC(), actual[i].getC(), 0.0);
        }
    }

    private static void transformPoint(
            final Point2D inputPoint, final Point2D outputPoint, final Rotation2D rotation, final double[] translation,
            final double scale) {
        inputPoint.normalize();
        rotation.rotate(inputPoint, outputPoint);
        outputPoint.setInhomogeneousCoordinates(scale * outputPoint.getInhomX() + translation[0],
                scale * outputPoint.getInhomY() + translation[1]);
    }

    private static void transformLine(
            final Line2D inputLine, final Line2D outputLine, final MetricTransformation2D transformation)
            throws WrongSizeException, RankDeficientMatrixException, DecomposerException {
        inputLine.normalize();
        final var t = transformation.asMatrix();
        var norm = Utils.normF(t);
        t.multiplyByScalar(1.0 / norm);

        final var invT = Utils.inverse(t);
        norm = Utils.normF(invT);
        invT.multiplyByScalar(1.0 / norm);
        final var transInvT = invT.transposeAndReturnNew();
        final var l = Matrix.newFromArray(inputLine.asArray(), true);

        outputLine.setParameters(transInvT.multiplyAndReturnNew(l).toArray());
    }

    private static void transformConic(
            final Conic inputConic, final Conic outputConic, final MetricTransformation2D transformation)
            throws AlgebraException, NonSymmetricMatrixException {

        final var t = transformation.asMatrix();
        final var invT = Utils.inverse(t);
        var norm = Utils.normF(invT);
        invT.multiplyByScalar(1.0 / norm);
        final var transInvT = invT.transposeAndReturnNew();

        inputConic.normalize();
        final var c = inputConic.asMatrix();

        final var transC = transInvT.multiplyAndReturnNew(c.multiplyAndReturnNew(invT));
        // normalize to increase accuracy to ensure that matrix remains symmetric
        norm = Utils.normF(transC);
        transC.multiplyByScalar(1.0 / norm);

        outputConic.setParameters(transC);
    }

    private static void transformDualConic(
            final DualConic inputDualConic, final DualConic outputDualConic,
            final MetricTransformation2D transformation) throws WrongSizeException, NonSymmetricMatrixException {

        final var t = transformation.asMatrix();
        var norm = Utils.normF(t);
        t.multiplyByScalar(1.0 / norm);

        final var transT = t.transposeAndReturnNew();

        inputDualConic.normalize();
        final var dualC = inputDualConic.asMatrix();

        final var transDualC = t.multiplyAndReturnNew(dualC.multiplyAndReturnNew(transT));
        // normalize to increase accuracy to ensure that matrix remains symmetric
        norm = Utils.normF(transDualC);
        transDualC.multiplyByScalar(1.0 / norm);

        outputDualConic.setParameters(transDualC);
    }

    private static MetricTransformation2D sampleA() {
        return new MetricTransformation2D(new Rotation2D(0.7), translation(0.0), 2.5);
    }

    private static MetricTransformation2D sampleB() {
        return new MetricTransformation2D(new Rotation2D(-0.3), translation(5.0), 0.5);
    }

    private static Object[] nested(final MetricTransformation2D x) {
        return new Object[]{x.getRotation(), x.getTranslation()};
    }

    private static void mutate(final MetricTransformation2D x) {
        x.getRotation().setTheta(x.getRotation().getTheta() + 0.1);
        x.getTranslation()[0] += 1.0;
        x.setScale(x.getScale() + 1.0);
    }

    private static void assertSameState(final MetricTransformation2D expected, final MetricTransformation2D actual) {
        assertArrayEquals(contents(expected.getRotation()), contents(actual.getRotation()));
        assertNotSame(expected.getRotation(), actual.getRotation());
        assertArrayEquals(expected.getTranslation(), actual.getTranslation(), COPY_TOLERANCE);
        assertNotSame(expected.getTranslation(), actual.getTranslation());
        assertEquals(expected.getScale(), actual.getScale(), 0.0);
    }

    private static double[][] contents(final Object... references) {
        final var result = new double[references.length][];
        for (var i = 0; i < references.length; i++) {
            final var reference = references[i];
            if (reference instanceof Matrix matrix) {
                result[i] = matrix.getBuffer().clone();
            } else if (reference instanceof double[] array) {
                result[i] = array.clone();
            } else if (reference instanceof Rotation2D rotation) {
                result[i] = rotation.asInhomogeneousMatrix().getBuffer().clone();
            } else if (reference instanceof Rotation3D rotation) {
                result[i] = rotation.asInhomogeneousMatrix().getBuffer().clone();
            }
        }
        return result;
    }

    private static double[] translation(final double seed) {
        final var result = new double[2];
        for (var i = 0; i < result.length; i++) {
            result[i] = seed + i + 1.0;
        }
        return result;
    }
}
