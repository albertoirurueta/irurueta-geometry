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
package com.irurueta.geometry.distortion;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.SerializationHelper;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link DistortedPinholeCamera}.
 */
class DistortedPinholeCameraTest {

    private static final double FX = 800.0;

    private static final double FY = 750.0;

    private static final double CX = 320.0;

    private static final double CY = 240.0;

    private static final double SKEW = 2.0;

    /**
     * Tolerance in pixels.
     */
    private static final double PIXEL_ERROR = 1e-6;

    /**
     * Undistorted points of the Appendix of the plan.
     */
    private static final double[][] UNDISTORTED = {
            {0.1, -0.2}, {0.3, 0.25}, {-0.45, 0.35}, {0.5, -0.5}, {-0.6, -0.4}};

    /**
     * Brown-Conrady parameters of the OpenCV 4.14.0 reference.
     */
    private static final double[] BROWN_CONRADY_PARAMETERS = {-0.28, 0.09, 0.0012, -0.0008, -0.012};

    /**
     * OpenCV 4.14.0 Brown-Conrady distorted points.
     */
    private static final double[][] BROWN_CONRADY_DISTORTED = {
            {0.09851835, -0.1970567}, {0.28771915106875, 0.24005062589062498},
            {-0.414104440625, 0.322269009375}, {0.4391, -0.4389}, {-0.5266452224, -0.3501954816}};

    /**
     * Kannala-Brandt parameters of the OpenCV 4.14.0 and COLMAP 3.13.0 reference.
     */
    private static final double[] KANNALA_BRANDT_PARAMETERS = {-0.035, 0.012, -0.006, 0.001};

    /**
     * OpenCV 4.14.0 fisheye distorted points.
     */
    private static final double[][] KANNALA_BRANDT_DISTORTED = {
            {0.09821767270589422, -0.19643534541178845}, {0.28468337750457867, 0.23723614792048225},
            {-0.40545619562641305, 0.3153548188205435}, {0.430056080254682, -0.430056080254682},
            {-0.5135021640114354, -0.3423347760076237}};

    @Test
    void constructor_whenNullArguments_throwsIllegalArgumentException() throws CameraException {
        final var camera = new PinholeCamera();
        final var distortion = new DivisionDistortion(-0.2);

        assertThrows(IllegalArgumentException.class, () -> new DistortedPinholeCamera(null, distortion));
        assertThrows(IllegalArgumentException.class, () -> new DistortedPinholeCamera(camera, null));
    }

    @Test
    void settersAndGetters_whenValid_storeValues() {
        final var camera = PinholeCamera.createCanonicalCamera();
        final var distortion = new DivisionDistortion(-0.2);
        final var distorted = new DistortedPinholeCamera(camera, distortion);

        assertSame(camera, distorted.getCamera());
        assertSame(distortion, distorted.getDistortion());

        final var camera2 = PinholeCamera.createCanonicalCamera();
        final var distortion2 = new FieldOfViewDistortion(0.9);
        distorted.setCamera(camera2);
        distorted.setDistortion(distortion2);

        assertSame(camera2, distorted.getCamera());
        assertSame(distortion2, distorted.getDistortion());
        assertThrows(IllegalArgumentException.class, () -> distorted.setCamera(null));
        assertThrows(IllegalArgumentException.class, () -> distorted.setDistortion(null));
    }

    @Test
    void project_whenZeroDistortion_equalsPinholeCamera() throws Exception {
        final var camera = createCamera();
        final var distorted = new DistortedPinholeCamera(camera, new BrownConradyDistortion());
        final var point = new InhomogeneousPoint3D(0.3, -0.2, 1.5);

        final var expected = Point2D.create();
        camera.project(point, expected);
        final var result = distorted.project(point);

        assertEquals(expected.getInhomX(), result.getInhomX(), PIXEL_ERROR);
        assertEquals(expected.getInhomY(), result.getInhomY(), PIXEL_ERROR);
    }

    @Test
    void project_whenBrownConrady_matchesReferenceValuesWithKnownIntrinsics() throws Exception {
        assertMatchesReference(new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS), BROWN_CONRADY_DISTORTED);
    }

    @Test
    void project_whenKannalaBrandt_matchesReferenceValuesWithKnownIntrinsics() throws Exception {
        assertMatchesReference(new KannalaBrandtDistortion(KANNALA_BRANDT_PARAMETERS), KANNALA_BRANDT_DISTORTED);
    }

    @Test
    void project_whenPointIsInThePlaneOfTheCameraCenter_throwsDistortionExceptionForAllModels() throws Exception {
        final var point = new InhomogeneousPoint3D(1.0, 0.0, 0.0);
        for (final var kind : DistortionKind.values()) {
            final var numParameters = kind.getNumParameters() == DistortionKind.VARIABLE_NUM_PARAMETERS
                    ? 2 : kind.getNumParameters();
            final var distortion = Distortion.create(kind, new double[numParameters]);
            final var distorted = new DistortedPinholeCamera(createCamera(), distortion);
            final var result = new InhomogeneousPoint2D(1.0, 2.0);

            assertThrows(DistortionException.class, () -> distorted.project(point), kind.name());
            assertThrows(DistortionException.class, () -> distorted.project(point, result), kind.name());

            assertEquals(1.0, result.getInhomX(), 0.0);
            assertEquals(2.0, result.getInhomY(), 0.0);
        }
    }

    @Test
    void backProject_whenDistortedPixel_rayProjectsToSamePixel() throws Exception {
        final var distorted = new DistortedPinholeCamera(createCamera(),
                new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS));

        for (final var p : UNDISTORTED) {
            final var pixel = distorted.project(new InhomogeneousPoint3D(p[0], p[1], 1.0));

            final var ray = distorted.backProject(pixel);
            final var reprojected = distorted.project(ray);

            assertEquals(pixel.getInhomX(), reprojected.getInhomX(), PIXEL_ERROR);
            assertEquals(pixel.getInhomY(), reprojected.getInhomY(), PIXEL_ERROR);

            final var result = new HomogeneousPoint3D();
            distorted.backProject(pixel, result);
            final var reprojected2 = distorted.project(result);
            assertEquals(pixel.getInhomX(), reprojected2.getInhomX(), PIXEL_ERROR);
            assertEquals(pixel.getInhomY(), reprojected2.getInhomY(), PIXEL_ERROR);
        }
    }

    @Test
    void project_whenRotatedAndTranslatedCamera_matchesManualComputation() throws Exception {
        final var rotation = new MatrixRotation3D(0.1, -0.05, 0.2);
        final var center = new InhomogeneousPoint3D(1.0, 2.0, -3.0);
        final var camera = new PinholeCamera(createIntrinsics(), rotation, center);
        final var distortion = new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS);
        final var distorted = new DistortedPinholeCamera(camera, distortion);
        final var rotationMatrix = rotation.asInhomogeneousMatrix();

        final var world = new InhomogeneousPoint3D(1.4, 2.6, -2.0);
        final var diff = new Matrix(3, 1);
        diff.setElementAtIndex(0, 0.4);
        diff.setElementAtIndex(1, 0.6);
        diff.setElementAtIndex(2, 1.0);
        final var cameraPoint = rotationMatrix.multiplyAndReturnNew(diff);
        final var z = cameraPoint.getElementAtIndex(2);
        final var ideal = new InhomogeneousPoint2D(cameraPoint.getElementAtIndex(0) / z,
                cameraPoint.getElementAtIndex(1) / z);
        final var normalized = distortion.distort(ideal);

        final var result = distorted.project(world);

        assertEquals(FX * normalized.getInhomX() + SKEW * normalized.getInhomY() + CX, result.getInhomX(),
                PIXEL_ERROR);
        assertEquals(FY * normalized.getInhomY() + CY, result.getInhomY(), PIXEL_ERROR);

        final var ray = distorted.backProject(result);
        final var reprojected = distorted.project(ray);
        assertEquals(result.getInhomX(), reprojected.getInhomX(), PIXEL_ERROR);
        assertEquals(result.getInhomY(), reprojected.getInhomY(), PIXEL_ERROR);
    }

    @Test
    void project_whenCameraBuiltFromRawMatrix_decomposesCamera() throws Exception {
        final var reference = new DistortedPinholeCamera(createCamera(),
                new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS));
        final var raw = new PinholeCamera(createCamera().getInternalMatrix());
        assertFalse(raw.areIntrinsicParametersAvailable());
        final var distorted = new DistortedPinholeCamera(raw, new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS));
        final var point = new InhomogeneousPoint3D(0.3, 0.25, 1.0);

        final var result = distorted.project(point);
        final var expected = reference.project(point);

        assertTrue(raw.areIntrinsicParametersAvailable());
        assertEquals(expected.getInhomX(), result.getInhomX(), PIXEL_ERROR);
        assertEquals(expected.getInhomY(), result.getInhomY(), PIXEL_ERROR);
    }

    @Test
    void distort_whenRadialDistortionInPixels_isEquivalentToRadialDistortionWithIntrinsics() throws Exception {
        final var k1 = -0.25;
        final var k2 = 0.08;
        final var pixelRadial = new RadialDistortion(k1, k2, new InhomogeneousPoint2D(CX, CY), FX, FY, SKEW);
        final var distorted = new DistortedPinholeCamera(createCamera(), new RadialDistortion(k1, k2));

        for (final var p : UNDISTORTED) {
            final var ideal = new InhomogeneousPoint2D(FX * p[0] + SKEW * p[1] + CX, FY * p[1] + CY);

            final var expected = pixelRadial.distort(ideal);
            final var result = distorted.distort(ideal);

            assertEquals(expected.getInhomX(), result.getInhomX(), PIXEL_ERROR);
            assertEquals(expected.getInhomY(), result.getInhomY(), PIXEL_ERROR);

            final var undistorted = distorted.undistort(result);
            assertEquals(ideal.getInhomX(), undistorted.getInhomX(), 1e-3);
            assertEquals(ideal.getInhomY(), undistorted.getInhomY(), 1e-3);
        }
    }

    @Test
    void distortUndistort_whenSameInstanceAsInputAndOutput_works() throws Exception {
        final var distorted = new DistortedPinholeCamera(createCamera(),
                new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS));
        final var ideal = new InhomogeneousPoint2D(500.0, 300.0);
        final var expected = distorted.distort(ideal);

        distorted.distort(ideal, ideal);
        assertEquals(expected.getInhomX(), ideal.getInhomX(), 0.0);
        assertEquals(expected.getInhomY(), ideal.getInhomY(), 0.0);

        distorted.undistort(ideal, ideal);
        assertEquals(500.0, ideal.getInhomX(), PIXEL_ERROR);
        assertEquals(300.0, ideal.getInhomY(), PIXEL_ERROR);
    }

    @Test
    void project_whenLists_returnsProjectionOfEachPoint() throws Exception {
        final var distorted = new DistortedPinholeCamera(createCamera(),
                new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS));
        final var points = new ArrayList<Point3D>();
        for (final var p : UNDISTORTED) {
            points.add(new InhomogeneousPoint3D(p[0], p[1], 1.0));
        }

        final var result = distorted.project(points);

        assertEquals(points.size(), result.size());
        for (var i = 0; i < points.size(); i++) {
            final var expected = distorted.project(points.get(i));
            assertEquals(expected.getInhomX(), result.get(i).getInhomX(), 0.0);
            assertEquals(expected.getInhomY(), result.get(i).getInhomY(), 0.0);
        }

        final var shorter = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> distorted.project(points, shorter));
        final var empty = distorted.project(List.<Point3D>of());
        assertTrue(empty.isEmpty());
    }

    @Test
    void project_whenNullArguments_throwsNullPointerException() throws CameraException {
        final var distorted = new DistortedPinholeCamera(createCamera(), new DivisionDistortion(-0.2));

        assertThrows(NullPointerException.class, () -> distorted.project((Point3D) null));
        assertThrows(NullPointerException.class, () -> distorted.project((List<Point3D>) null));
        assertThrows(NullPointerException.class, () -> distorted.distort((Point2D) null));
        assertThrows(NullPointerException.class, () -> distorted.undistort((Point2D) null));
        assertThrows(NullPointerException.class, () -> distorted.backProject((Point2D) null));
    }

    @Test
    void serializeDeserialize_whenDistortedCamera_preservesBehavior() throws Exception {
        final var distorted = new DistortedPinholeCamera(createCamera(),
                new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS));

        final var bytes = SerializationHelper.serialize(distorted);
        final var copy = SerializationHelper.<DistortedPinholeCamera>deserialize(bytes);

        assertNotSame(distorted, copy);
        final var point = new InhomogeneousPoint3D(0.3, 0.25, 1.0);
        final var expected = distorted.project(point);
        final var result = copy.project(point);
        assertEquals(expected.getInhomX(), result.getInhomX(), 0.0);
        assertEquals(expected.getInhomY(), result.getInhomY(), 0.0);
    }

    @Test
    void constructor_whenCopy_copiesCameraAndDistortion() throws CameraException, NotSupportedException,
            DistortionException {
        final var source = new DistortedPinholeCamera(createCamera(), new BrownConradyDistortion(BROWN_CONRADY_PARAMETERS));

        final var copy = new DistortedPinholeCamera(source);

        assertSameState(source, copy);
    }

    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new DistortedPinholeCamera((DistortedPinholeCamera) null));
    }

    @Test
    void copy_whenWrappedInverseDistortion_copiesWrappedDistortion() throws CameraException, NotSupportedException,
            DistortionException {
        final var inverse = new InverseDistortion(new DivisionDistortion(-0.2));
        final var source = new DistortedPinholeCamera(createCamera(), inverse);

        final var copy = source.copy();

        assertNotSame(source, copy);
        assertInstanceOf(InverseDistortion.class, copy.getDistortion());
        assertNotSame(inverse, copy.getDistortion());
        assertNotSame(inverse.getDistortion(), ((InverseDistortion) copy.getDistortion()).getDistortion());
        assertSameState(source, copy);
    }

    @Test
    void copy_whenModifiedAfterwards_isIndependent() throws CameraException, WrongSizeException {
        final var source = new DistortedPinholeCamera(createCamera(), new DivisionDistortion(-0.2));
        final var copy = source.copy();
        final var matrix = new Matrix(source.getCamera().getInternalMatrix());

        copy.getCamera().setInternalMatrix(PinholeCamera.createCanonicalCamera().getInternalMatrix());
        ((DivisionDistortion) copy.getDistortion()).setParameters(new double[]{-0.5});

        assertEquals(matrix, source.getCamera().getInternalMatrix());
        assertEquals(-0.2, ((DivisionDistortion) source.getDistortion()).getParameters()[0], 0.0);
        assertNotSame(source.getCamera(), copy.getCamera());
        assertNotSame(source.getDistortion(), copy.getDistortion());
    }

    @Test
    void copyFrom_whenValid_replacesCameraAndDistortion() throws CameraException, NotSupportedException,
            DistortionException {
        final var source = new DistortedPinholeCamera(createCamera(), new FieldOfViewDistortion(0.9));
        final var camera = PinholeCamera.createCanonicalCamera();
        final var distortion = new DivisionDistortion(-0.2);
        final var destination = new DistortedPinholeCamera(camera, distortion);

        destination.copyFrom(source);

        assertSameState(source, destination);
        assertNotSame(camera, destination.getCamera());
        assertNotSame(distortion, destination.getDistortion());
        assertEquals(-0.2, distortion.getParameters()[0], 0.0);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var camera = new DistortedPinholeCamera(PinholeCamera.createCanonicalCamera(),
                new DivisionDistortion(-0.2));

        assertThrows(NullPointerException.class, () -> camera.copyFrom(null));
    }

    @Test
    void copyFrom_whenSubclass_throwsIllegalArgumentException() {
        final var source = new DistortedPinholeCamera(PinholeCamera.createCanonicalCamera(),
                new DivisionDistortion(-0.2));
        final var camera = PinholeCamera.createCanonicalCamera();
        final var distortion = new DivisionDistortion(-0.4);
        final var destination = new DistortedPinholeCamera(camera, distortion) {
        };

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(source));
        assertSame(camera, destination.getCamera());
        assertSame(distortion, destination.getDistortion());
    }

    @Test
    void copy_whenCameraIsSubclass_keepsConcreteCameraClass() {
        final var source = new DistortedPinholeCamera(new CustomPinholeCamera(), new DivisionDistortion(-0.2));

        final var copy = source.copy();

        assertSame(CustomPinholeCamera.class, copy.getCamera().getClass());
        assertNotSame(source.getCamera(), copy.getCamera());
        assertEquals(source.getCamera().getInternalMatrix(), copy.getCamera().getInternalMatrix());
    }

    @Test
    void copyFrom_whenDistortionCopyFails_leavesDestinationUnmodified() {
        final var failing = new DivisionDistortion(-0.2) {
            @Override
            public DivisionDistortion copy() {
                throw new IllegalStateException();
            }
        };
        final var source = new DistortedPinholeCamera(PinholeCamera.createCanonicalCamera(), failing);
        final var camera = PinholeCamera.createCanonicalCamera();
        final var distortion = new DivisionDistortion(-0.4);
        final var destination = new DistortedPinholeCamera(camera, distortion);

        assertThrows(IllegalStateException.class, () -> destination.copyFrom(source));

        assertSame(camera, destination.getCamera());
        assertSame(distortion, destination.getDistortion());
    }

    @Test
    void copyFrom_whenSelf_hasNoEffect() throws CameraException, NotSupportedException, DistortionException {
        final var source = new DistortedPinholeCamera(createCamera(), new DivisionDistortion(-0.2));
        final var reference = source.copy();

        source.copyFrom(source);

        assertSameState(reference, source);
    }

    @Test
    void copyTo_whenValid_copiesState() throws CameraException, NotSupportedException, DistortionException {
        final var source = new DistortedPinholeCamera(createCamera(), new RationalDistortion());
        final var destination = new DistortedPinholeCamera(PinholeCamera.createCanonicalCamera(),
                new DivisionDistortion(-0.2));

        source.copyTo(destination);

        assertSameState(source, destination);
        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    private static void assertSameState(final DistortedPinholeCamera expected, final DistortedPinholeCamera actual)
            throws CameraException, NotSupportedException, DistortionException {
        assertNotSame(expected.getCamera(), actual.getCamera());
        assertNotSame(expected.getDistortion(), actual.getDistortion());
        assertEquals(expected.getDistortion().getClass(), actual.getDistortion().getClass());
        assertEquals(expected.getCamera().getInternalMatrix(), actual.getCamera().getInternalMatrix());
        final var point = new InhomogeneousPoint3D(0.3, 0.25, 1.0);
        final var expectedPixel = expected.project(point);
        final var actualPixel = actual.project(point);
        assertEquals(expectedPixel.getInhomX(), actualPixel.getInhomX(), 0.0);
        assertEquals(expectedPixel.getInhomY(), actualPixel.getInhomY(), 0.0);
    }

    private static void assertMatchesReference(final Distortion distortion, final double[][] distortedPoints)
            throws CameraException, NotSupportedException, DistortionException {
        final var distorted = new DistortedPinholeCamera(createCamera(), distortion);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var result = distorted.project(new InhomogeneousPoint3D(UNDISTORTED[i][0], UNDISTORTED[i][1], 1.0));

            final var xd = distortedPoints[i][0];
            final var yd = distortedPoints[i][1];
            assertEquals(FX * xd + SKEW * yd + CX, result.getInhomX(), PIXEL_ERROR);
            assertEquals(FY * yd + CY, result.getInhomY(), PIXEL_ERROR);
        }
    }

    private static PinholeCameraIntrinsicParameters createIntrinsics() {
        return new PinholeCameraIntrinsicParameters(FX, FY, CX, CY, SKEW);
    }

    private static PinholeCamera createCamera() throws CameraException {
        final var camera = new PinholeCamera(createIntrinsics(), new MatrixRotation3D(),
                new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        camera.decompose(true, false);
        return camera;
    }

    private static final class CustomPinholeCamera extends PinholeCamera {

        private CustomPinholeCamera() {
            super();
        }

        private CustomPinholeCamera(final CustomPinholeCamera other) {
            super();
            copyFrom(other);
        }

        @Override
        public CustomPinholeCamera copy() {
            return new CustomPinholeCamera(this);
        }
    }
}
