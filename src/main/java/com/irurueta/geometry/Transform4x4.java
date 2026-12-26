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

import com.irurueta.algebra.Matrix;

/**
 * Operations on 4x4 transformation matrices stored in {@code double[]} or {@code float[]} arrays, that create no
 * objects, so that they can be called on every drawn frame.
 * <p>
 * Matrices have {@value #MATRIX_LENGTH} values in column-major order (the one expected by
 * {@code glUniformMatrix4fv}): the element at (row, column) is at position {@code offset + 4 * column + row}.
 * Normal matrices have {@value #NORMAL_MATRIX_LENGTH} values, also in column-major order. Points, vectors,
 * translations and scales have {@value #VECTOR_LENGTH} values (x, y, z).
 * <p>
 * Rotations are quaternions (a, b, c, d) with the scalar part first, as returned by {@link Quaternion#getValues()}.
 * Notice that glTF stores the scalar part last, as (x, y, z, w), so those values must be reordered as (w, x, y, z).
 * <p>
 * Every method has a {@code double[]} and a {@code float[]} version. {@code float[]} versions compute in
 * {@code double} precision and round only when values are stored. The exceptions thrown for invalid arguments are
 * the only objects that are created. Operations that cannot be computed (such as inverting a singular matrix) are
 * reported by returning {@code false}.
 * <p>
 * The classes of irurueta-algebra are not used to compute these operations, because {@code Matrix.multiply},
 * {@code Utils.inverse} and {@code Utils.det} require {@link Matrix} instances and create objects.
 * <p>
 * This class keeps no state, hence all its methods can be called from several threads at the same time on
 * different arrays.
 */
public final class Transform4x4 {

    /**
     * Number of values of a 4x4 matrix.
     */
    public static final int MATRIX_LENGTH = 16;

    /**
     * Number of values of a 3x3 normal matrix.
     */
    public static final int NORMAL_MATRIX_LENGTH = 9;

    /**
     * Number of values of a point, vector, translation or scale.
     */
    public static final int VECTOR_LENGTH = 3;

    /**
     * Number of values of a quaternion.
     */
    private static final int QUATERNION_LENGTH = 4;

    /**
     * A matrix of {@code double} values is singular when the absolute value of its determinant is not greater than
     * this value times the product of the lengths of its columns: a small multiple of the rounding unit.
     */
    private static final double DOUBLE_SINGULARITY_TOLERANCE = 16.0 * Math.ulp(1.0);

    /**
     * Same as {@link #DOUBLE_SINGULARITY_TOLERANCE} for matrices of {@code float} values.
     */
    private static final double FLOAT_SINGULARITY_TOLERANCE = 16.0 * Math.ulp(1.0f);

    /**
     * Largest cosine between two columns of a matrix of {@code double} values that is not considered to be shear.
     */
    private static final double DOUBLE_SHEAR_TOLERANCE = AffineTransformation3D.DEFAULT_MATRIX_THRESHOLD;

    /**
     * Largest cosine between two columns of a matrix of {@code float} values that is not considered to be shear.
     */
    private static final double FLOAT_SHEAR_TOLERANCE = 1e-5;

    /**
     * Constructor. Prevents instantiation, since this class only has static methods.
     */
    private Transform4x4() {
    }

    /**
     * Computes the matrix {@code T * R * S} that scales, then rotates and then translates.
     * <p>
     * The rotation is normalised during the computation, without being modified. A quaternion with zero norm
     * produces {@code NaN} values. The result range can be the same as, or overlap, any of the operands.
     *
     * @param translation       array containing the translation (x, y, z).
     * @param translationOffset position of the translation.
     * @param rotation          array containing the rotation quaternion (a, b, c, d), scalar first.
     * @param rotationOffset    position of the quaternion.
     * @param scale             array containing the scale factors (x, y, z).
     * @param scaleOffset       position of the scale factors.
     * @param result            array where the 16 values of the matrix are stored in column-major order.
     * @param resultOffset      position of the result.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static void compose(final double[] translation, final int translationOffset, final double[] rotation,
            final int rotationOffset, final double[] scale, final int scaleOffset, final double[] result,
            final int resultOffset) {
        composeValues(translation, null, translationOffset, rotation, null, rotationOffset, scale, null, scaleOffset,
                result, null, resultOffset);
    }

    /**
     * Computes the matrix {@code T * R * S} that scales, then rotates and then translates.
     * <p>
     * The rotation is normalised during the computation, without being modified. A quaternion with zero norm
     * produces {@code NaN} values. The result range can be the same as, or overlap, any of the operands.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param translation       array containing the translation (x, y, z).
     * @param translationOffset position of the translation.
     * @param rotation          array containing the rotation quaternion (a, b, c, d), scalar first.
     * @param rotationOffset    position of the quaternion.
     * @param scale             array containing the scale factors (x, y, z).
     * @param scaleOffset       position of the scale factors.
     * @param result            array where the 16 values of the matrix are stored in column-major order.
     * @param resultOffset      position of the result.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static void compose(final float[] translation, final int translationOffset, final float[] rotation,
            final int rotationOffset, final float[] scale, final int scaleOffset, final float[] result,
            final int resultOffset) {
        composeValues(null, translation, translationOffset, null, rotation, rotationOffset, null, scale, scaleOffset,
                null, result, resultOffset);
    }

    /**
     * Computes the product {@code result = a * b} of any two 4x4 matrices. All matrices have 16 values in
     * column-major order.
     * <p>
     * The result range can be the same as, or overlap, {@code a}, {@code b} or both.
     *
     * @param a            array containing the left operand.
     * @param aOffset      position of the left operand.
     * @param b            array containing the right operand.
     * @param bOffset      position of the right operand.
     * @param result       array where the product is stored.
     * @param resultOffset position of the result.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static void multiply(final double[] a, final int aOffset, final double[] b, final int bOffset,
            final double[] result, final int resultOffset) {
        multiplyValues(a, null, aOffset, b, null, bOffset, result, null, resultOffset);
    }

    /**
     * Computes the product {@code result = a * b} of any two 4x4 matrices. All matrices have 16 values in
     * column-major order.
     * <p>
     * The result range can be the same as, or overlap, {@code a}, {@code b} or both.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param a            array containing the left operand.
     * @param aOffset      position of the left operand.
     * @param b            array containing the right operand.
     * @param bOffset      position of the right operand.
     * @param result       array where the product is stored.
     * @param resultOffset position of the result.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static void multiply(final float[] a, final int aOffset, final float[] b, final int bOffset,
            final float[] result, final int resultOffset) {
        multiplyValues(null, a, aOffset, null, b, bOffset, null, result, resultOffset);
    }

    /**
     * Inverts an affine matrix.
     * <p>
     * The matrix is considered singular when the absolute value of its determinant is not greater than a small
     * multiple of the rounding unit times the product of the lengths of its columns, hence tiny or very different
     * scales are still inverted. The last row of the result is exactly {@code 0 0 0 1}. The result range can be
     * the same as, or overlap, the matrix.
     *
     * @param matrix       array containing the 16 values of the matrix in column-major order.
     * @param offset       position of the matrix.
     * @param result       array where the 16 values of the inverse are stored in column-major order.
     * @param resultOffset position of the result.
     * @return {@code false}, without writing the result, if the last row of the matrix is not exactly {@code 0 0 0
     *         1}, a value is not finite, the matrix is singular or its inverse is too large to be stored;
     *         {@code true} otherwise.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static boolean invert(final double[] matrix, final int offset, final double[] result,
            final int resultOffset) {
        return invertValues(matrix, null, offset, result, null, resultOffset, false);
    }

    /**
     * Inverts an affine matrix.
     * <p>
     * The matrix is considered singular when the absolute value of its determinant is not greater than a small
     * multiple of the rounding unit times the product of the lengths of its columns, hence tiny or very different
     * scales are still inverted. The last row of the result is exactly {@code 0 0 0 1}. The result range can be
     * the same as, or overlap, the matrix.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored. The singularity
     * tolerance is the one of {@code float} values.
     *
     * @param matrix       array containing the 16 values of the matrix in column-major order.
     * @param offset       position of the matrix.
     * @param result       array where the 16 values of the inverse are stored in column-major order.
     * @param resultOffset position of the result.
     * @return {@code false}, without writing the result, if the last row of the matrix is not exactly {@code 0 0 0
     *         1}, a value is not finite, the matrix is singular or its inverse is too large to be stored;
     *         {@code true} otherwise.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static boolean invert(final float[] matrix, final int offset, final float[] result, final int resultOffset) {
        return invertValues(null, matrix, offset, null, result, resultOffset, false);
    }

    /**
     * Computes the matrix that transforms normals: the inverse transpose of the upper 3x3 part of a matrix,
     * computed from its cofactors divided by its determinant. The result is not normalised, hence transformed
     * normals usually need to be normalised. The last row and the translation of the matrix are ignored.
     * <p>
     * Singularity is checked as in {@code invert}. The result range can be the same as, or overlap, the matrix.
     *
     * @param matrix       array containing the 16 values of the matrix in column-major order.
     * @param offset       position of the matrix.
     * @param result       array where the 9 values of the normal matrix are stored in column-major order.
     * @param resultOffset position of the result.
     * @return {@code false}, without writing the result, if a value of the upper 3x3 part is not finite, such
     *         part is singular or the result is too large to be stored; {@code true} otherwise.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static boolean normalMatrix(final double[] matrix, final int offset, final double[] result,
            final int resultOffset) {
        return invertValues(matrix, null, offset, result, null, resultOffset, true);
    }

    /**
     * Computes the matrix that transforms normals: the inverse transpose of the upper 3x3 part of a matrix,
     * computed from its cofactors divided by its determinant. The result is not normalised, hence transformed
     * normals usually need to be normalised. The last row and the translation of the matrix are ignored.
     * <p>
     * Singularity is checked as in {@code invert}. The result range can be the same as, or overlap, the matrix.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored. The singularity
     * tolerance is the one of {@code float} values.
     *
     * @param matrix       array containing the 16 values of the matrix in column-major order.
     * @param offset       position of the matrix.
     * @param result       array where the 9 values of the normal matrix are stored in column-major order.
     * @param resultOffset position of the result.
     * @return {@code false}, without writing the result, if a value of the upper 3x3 part is not finite, such
     *         part is singular or the result is too large to be stored; {@code true} otherwise.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static boolean normalMatrix(final float[] matrix, final int offset, final float[] result,
            final int resultOffset) {
        return invertValues(null, matrix, offset, null, result, resultOffset, true);
    }

    /**
     * Decomposes an affine matrix without shear into the translation, rotation and scale such that {@code compose}
     * returns the same matrix.
     * <p>
     * The scale of each axis is the length of the corresponding column. When the determinant is negative (the
     * matrix mirrors), the X scale is returned negative and the other two positive, as done by three.js. Hence,
     * the original values are recovered for positive scales and for a scale that is negative only in X. For any
     * other combination of signs a different rotation and scale are returned, whose composition is the same
     * matrix: for instance, two negative scales are equivalent to two positive ones and a rotation of 180 degrees
     * around the remaining axis. The rotation is a unit quaternion, which is recovered up to its sign.
     * <p>
     * The matrix is considered to have shear when the cosine of the angle between two of its columns exceeds a
     * tolerance (1e-9 for {@code double} values, 1e-5 for {@code float} values). Result ranges can overlap the
     * matrix, but must not overlap each other.
     *
     * @param matrix            array containing the 16 values of the matrix in column-major order.
     * @param offset            position of the matrix.
     * @param translation       array where the translation (x, y, z) is stored.
     * @param translationOffset position of the translation.
     * @param rotation          array where the rotation quaternion (a, b, c, d) is stored, scalar first.
     * @param rotationOffset    position of the quaternion.
     * @param scale             array where the scale factors (x, y, z) are stored.
     * @param scaleOffset       position of the scale factors.
     * @return {@code false}, without writing any result, if the last row of the matrix is not exactly {@code 0 0 0
     *         1}, a value is not finite, a column has zero length or the matrix has shear; {@code true} otherwise.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static boolean decompose(final double[] matrix, final int offset, final double[] translation,
            final int translationOffset, final double[] rotation, final int rotationOffset, final double[] scale,
            final int scaleOffset) {
        return decomposeValues(matrix, null, offset, translation, null, translationOffset, rotation, null,
                rotationOffset, scale, null, scaleOffset);
    }

    /**
     * Decomposes an affine matrix without shear into the translation, rotation and scale such that {@code compose}
     * returns the same matrix.
     * <p>
     * The scale of each axis is the length of the corresponding column. When the determinant is negative (the
     * matrix mirrors), the X scale is returned negative and the other two positive, as done by three.js. Hence,
     * the original values are recovered for positive scales and for a scale that is negative only in X. For any
     * other combination of signs a different rotation and scale are returned, whose composition is the same
     * matrix: for instance, two negative scales are equivalent to two positive ones and a rotation of 180 degrees
     * around the remaining axis. The rotation is a unit quaternion, which is recovered up to its sign.
     * <p>
     * The matrix is considered to have shear when the cosine of the angle between two of its columns exceeds a
     * tolerance (1e-9 for {@code double} values, 1e-5 for {@code float} values). Result ranges can overlap the
     * matrix, but must not overlap each other.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param matrix            array containing the 16 values of the matrix in column-major order.
     * @param offset            position of the matrix.
     * @param translation       array where the translation (x, y, z) is stored.
     * @param translationOffset position of the translation.
     * @param rotation          array where the rotation quaternion (a, b, c, d) is stored, scalar first.
     * @param rotationOffset    position of the quaternion.
     * @param scale             array where the scale factors (x, y, z) are stored.
     * @param scaleOffset       position of the scale factors.
     * @return {@code false}, without writing any result, if the last row of the matrix is not exactly {@code 0 0 0
     *         1}, a value is not finite, a column has zero length or the matrix has shear; {@code true} otherwise.
     * @throws IllegalArgumentException if any range does not fit in its array. Nothing is written in that case.
     */
    public static boolean decompose(final float[] matrix, final int offset, final float[] translation,
            final int translationOffset, final float[] rotation, final int rotationOffset, final float[] scale,
            final int scaleOffset) {
        return decomposeValues(null, matrix, offset, null, translation, translationOffset, null, rotation,
                rotationOffset, null, scale, scaleOffset);
    }

    /**
     * Transforms an array of points. Points are divided by {@code w} only when the last row of the matrix is not
     * exactly {@code 0 0 0 1}, hence projection matrices can also be used.
     * <p>
     * Input and output must either be the same range with the same stride, or not overlap. The matrix can overlap
     * the result.
     *
     * @param matrix       array containing the 16 values of the matrix in column-major order.
     * @param matrixOffset position of the matrix.
     * @param points       array containing the (x, y, z) coordinates of the points.
     * @param offset       position of the first element.
     * @param stride       number of values from the start of an element to the start of the next one, at least 3.
     * @param result       array where the transformed (x, y, z) coordinates are stored.
     * @param resultOffset position of the first result.
     * @param resultStride number of values from the start of a result to the start of the next one, at least 3.
     * @param count        number of elements to transform. Nothing is done if it is zero.
     * @throws IllegalArgumentException if count is negative, a stride is less than 3 or any range does not fit in
     *                                  its array. Nothing is written in that case.
     */
    public static void transformPoints(final double[] matrix, final int matrixOffset, final double[] points,
            final int offset, final int stride, final double[] result, final int resultOffset, final int resultStride,
            final int count) {
        transformValues(matrix, null, matrixOffset, points, null, offset, stride, result, null, resultOffset,
                resultStride, count, true);
    }

    /**
     * Transforms an array of points. Points are divided by {@code w} only when the last row of the matrix is not
     * exactly {@code 0 0 0 1}, hence projection matrices can also be used.
     * <p>
     * Input and output must either be the same range with the same stride, or not overlap. The matrix can overlap
     * the result.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param matrix       array containing the 16 values of the matrix in column-major order.
     * @param matrixOffset position of the matrix.
     * @param points       array containing the (x, y, z) coordinates of the points.
     * @param offset       position of the first element.
     * @param stride       number of values from the start of an element to the start of the next one, at least 3.
     * @param result       array where the transformed (x, y, z) coordinates are stored.
     * @param resultOffset position of the first result.
     * @param resultStride number of values from the start of a result to the start of the next one, at least 3.
     * @param count        number of elements to transform. Nothing is done if it is zero.
     * @throws IllegalArgumentException if count is negative, a stride is less than 3 or any range does not fit in
     *                                  its array. Nothing is written in that case.
     */
    public static void transformPoints(final float[] matrix, final int matrixOffset, final float[] points,
            final int offset, final int stride, final float[] result, final int resultOffset, final int resultStride,
            final int count) {
        transformValues(null, matrix, matrixOffset, null, points, offset, stride, null, result, resultOffset,
                resultStride, count, true);
    }

    /**
     * Transforms an array of vectors (directions) using only the upper 3x3 part of the matrix: there is no
     * translation and no division by {@code w}.
     * <p>
     * Input and output must either be the same range with the same stride, or not overlap. The matrix can overlap
     * the result.
     *
     * @param matrix       array containing the 16 values of the matrix in column-major order.
     * @param matrixOffset position of the matrix.
     * @param vectors      array containing the (x, y, z) coordinates of the vectors.
     * @param offset       position of the first element.
     * @param stride       number of values from the start of an element to the start of the next one, at least 3.
     * @param result       array where the transformed (x, y, z) coordinates are stored.
     * @param resultOffset position of the first result.
     * @param resultStride number of values from the start of a result to the start of the next one, at least 3.
     * @param count        number of elements to transform. Nothing is done if it is zero.
     * @throws IllegalArgumentException if count is negative, a stride is less than 3 or any range does not fit in
     *                                  its array. Nothing is written in that case.
     */
    public static void transformVectors(final double[] matrix, final int matrixOffset, final double[] vectors,
            final int offset, final int stride, final double[] result, final int resultOffset, final int resultStride,
            final int count) {
        transformValues(matrix, null, matrixOffset, vectors, null, offset, stride, result, null, resultOffset,
                resultStride, count, false);
    }

    /**
     * Transforms an array of vectors (directions) using only the upper 3x3 part of the matrix: there is no
     * translation and no division by {@code w}.
     * <p>
     * Input and output must either be the same range with the same stride, or not overlap. The matrix can overlap
     * the result.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param matrix       array containing the 16 values of the matrix in column-major order.
     * @param matrixOffset position of the matrix.
     * @param vectors      array containing the (x, y, z) coordinates of the vectors.
     * @param offset       position of the first element.
     * @param stride       number of values from the start of an element to the start of the next one, at least 3.
     * @param result       array where the transformed (x, y, z) coordinates are stored.
     * @param resultOffset position of the first result.
     * @param resultStride number of values from the start of a result to the start of the next one, at least 3.
     * @param count        number of elements to transform. Nothing is done if it is zero.
     * @throws IllegalArgumentException if count is negative, a stride is less than 3 or any range does not fit in
     *                                  its array. Nothing is written in that case.
     */
    public static void transformVectors(final float[] matrix, final int matrixOffset, final float[] vectors,
            final int offset, final int stride, final float[] result, final int resultOffset, final int resultStride,
            final int count) {
        transformValues(null, matrix, matrixOffset, null, vectors, offset, stride, null, result, resultOffset,
                resultStride, count, false);
    }

    /**
     * Builds a right-handed perspective projection matrix looking towards -Z, where points on the near and far
     * planes get depth -1 and 1. It follows section "Projection Matrices" of the <a
     * href="https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#projection-matrices">glTF 2.0
     * specification</a>, including its infinite projection when the far plane is infinite.
     *
     * @param verticalFieldOfView vertical field of view in radians.
     * @param aspectRatio         width divided by height of the viewport.
     * @param near                distance to the near clipping plane.
     * @param far                 distance to the far clipping plane, which can be {@link
     *                            Double#POSITIVE_INFINITY}.
     * @param result              array where the 16 values of the matrix are stored in column-major order.
     * @param resultOffset        position of the result.
     * @throws IllegalArgumentException if the field of view is not in (0, pi), the aspect ratio is not positive
     *                                  and finite, near is not positive, far is not greater than near, any value
     *                                  is {@code NaN}, or the range does not fit in the array. Nothing is written
     *                                  in that case.
     */
    public static void perspective(final double verticalFieldOfView, final double aspectRatio, final double near,
            final double far, final double[] result, final int resultOffset) {
        perspectiveValues(verticalFieldOfView, aspectRatio, near, far, result, null, resultOffset);
    }

    /**
     * Builds a right-handed perspective projection matrix looking towards -Z, where points on the near and far
     * planes get depth -1 and 1. It follows section "Projection Matrices" of the <a
     * href="https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#projection-matrices">glTF 2.0
     * specification</a>, including its infinite projection when the far plane is infinite.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param verticalFieldOfView vertical field of view in radians.
     * @param aspectRatio         width divided by height of the viewport.
     * @param near                distance to the near clipping plane.
     * @param far                 distance to the far clipping plane, which can be {@link
     *                            Double#POSITIVE_INFINITY}.
     * @param result              array where the 16 values of the matrix are stored in column-major order.
     * @param resultOffset        position of the result.
     * @throws IllegalArgumentException if the field of view is not in (0, pi), the aspect ratio is not positive
     *                                  and finite, near is not positive, far is not greater than near, any value
     *                                  is {@code NaN}, or the range does not fit in the array. Nothing is written
     *                                  in that case.
     */
    public static void perspective(final double verticalFieldOfView, final double aspectRatio, final double near,
            final double far, final float[] result, final int resultOffset) {
        perspectiveValues(verticalFieldOfView, aspectRatio, near, far, null, result, resultOffset);
    }

    /**
     * Builds a right-handed orthographic projection matrix looking towards -Z, where points on the near and far
     * planes get depth -1 and 1. It follows section "Projection Matrices" of the <a
     * href="https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#projection-matrices">glTF 2.0
     * specification</a>.
     *
     * @param halfWidth    half of the width of the view volume.
     * @param halfHeight   half of the height of the view volume.
     * @param near         distance to the near clipping plane.
     * @param far          distance to the far clipping plane.
     * @param result       array where the 16 values of the matrix are stored in column-major order.
     * @param resultOffset position of the result.
     * @throws IllegalArgumentException if a half size is not positive and finite, near or far is not finite, far
     *                                  is not greater than near, or the range does not fit in the array. Nothing
     *                                  is written in that case.
     */
    public static void orthographic(final double halfWidth, final double halfHeight, final double near,
            final double far, final double[] result, final int resultOffset) {
        orthographicValues(halfWidth, halfHeight, near, far, result, null, resultOffset);
    }

    /**
     * Builds a right-handed orthographic projection matrix looking towards -Z, where points on the near and far
     * planes get depth -1 and 1. It follows section "Projection Matrices" of the <a
     * href="https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#projection-matrices">glTF 2.0
     * specification</a>.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param halfWidth    half of the width of the view volume.
     * @param halfHeight   half of the height of the view volume.
     * @param near         distance to the near clipping plane.
     * @param far          distance to the far clipping plane.
     * @param result       array where the 16 values of the matrix are stored in column-major order.
     * @param resultOffset position of the result.
     * @throws IllegalArgumentException if a half size is not positive and finite, near or far is not finite, far
     *                                  is not greater than near, or the range does not fit in the array. Nothing
     *                                  is written in that case.
     */
    public static void orthographic(final double halfWidth, final double halfHeight, final double near,
            final double far, final float[] result, final int resultOffset) {
        orthographicValues(halfWidth, halfHeight, near, far, null, result, resultOffset);
    }

    /**
     * Copies a 4x4 {@link Matrix} into an array in column-major order.
     *
     * @param matrix       4x4 matrix to be copied.
     * @param result       array where the 16 values are stored in column-major order.
     * @param resultOffset position of the result.
     * @throws IllegalArgumentException if the matrix is not 4x4 or the range does not fit in the array. Nothing is
     *                                  written in that case.
     */
    public static void fromMatrix(final Matrix matrix, final double[] result, final int resultOffset) {
        copyFromMatrix(matrix, result, null, resultOffset);
    }

    /**
     * Copies a 4x4 {@link Matrix} into an array in column-major order.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param matrix       4x4 matrix to be copied.
     * @param result       array where the 16 values are stored in column-major order.
     * @param resultOffset position of the result.
     * @throws IllegalArgumentException if the matrix is not 4x4 or the range does not fit in the array. Nothing is
     *                                  written in that case.
     */
    public static void fromMatrix(final Matrix matrix, final float[] result, final int resultOffset) {
        copyFromMatrix(matrix, null, result, resultOffset);
    }

    /**
     * Copies a matrix stored in an array in column-major order into a 4x4 {@link Matrix}.
     *
     * @param matrix array containing the 16 values of the matrix in column-major order.
     * @param offset position of the matrix.
     * @param result 4x4 matrix where values are stored.
     * @throws IllegalArgumentException if the result is not 4x4 or the range does not fit in the array. Nothing is
     *                                  written in that case.
     */
    public static void toMatrix(final double[] matrix, final int offset, final Matrix result) {
        copyToMatrix(matrix, null, offset, result);
    }

    /**
     * Copies a matrix stored in an array in column-major order into a 4x4 {@link Matrix}.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param matrix array containing the 16 values of the matrix in column-major order.
     * @param offset position of the matrix.
     * @param result 4x4 matrix where values are stored.
     * @throws IllegalArgumentException if the result is not 4x4 or the range does not fit in the array. Nothing is
     *                                  written in that case.
     */
    public static void toMatrix(final float[] matrix, final int offset, final Matrix result) {
        copyToMatrix(null, matrix, offset, result);
    }

    /**
     * Gets the matrix of a transformation in column-major order, without modifying or normalising the
     * transformation.
     * <p>
     * For a {@link ProjectiveTransformation3D} whose last row is exactly {@code 0 0 0 w}, with a non-zero and
     * finite {@code w} (what a transformation built from affine data stores, also after being normalised), values
     * are divided by {@code w} and the last row is exactly {@code 0 0 0 1}; otherwise values are copied as stored,
     * because dividing them could change the sign of {@code w}. No tolerance is used, hence small projective terms
     * are kept. For {@link AffineTransformation3D}, {@link MetricTransformation3D} and {@link
     * EuclideanTransformation3D} the values are the ones of their {@code asMatrix()} method.
     *
     * @param transformation a projective, affine, metric or Euclidean transformation.
     * @param result         array where the 16 values are stored in column-major order.
     * @param resultOffset   position of the result.
     * @throws IllegalArgumentException if the transformation is {@code null}, its class or the class of its rotation
     *                                  is not supported, or the range does not fit in the array. Nothing is written
     *                                  in that case.
     */
    public static void fromTransformation(final Transformation3D transformation, final double[] result,
            final int resultOffset) {
        copyFromTransformation(transformation, result, null, resultOffset);
    }

    /**
     * Gets the matrix of a transformation in column-major order, without modifying or normalising the
     * transformation.
     * <p>
     * For a {@link ProjectiveTransformation3D} whose last row is exactly {@code 0 0 0 w}, with a non-zero and
     * finite {@code w} (what a transformation built from affine data stores, also after being normalised), values
     * are divided by {@code w} and the last row is exactly {@code 0 0 0 1}; otherwise values are copied as stored,
     * because dividing them could change the sign of {@code w}. No tolerance is used, hence small projective terms
     * are kept. For {@link AffineTransformation3D}, {@link MetricTransformation3D} and {@link
     * EuclideanTransformation3D} the values are the ones of their {@code asMatrix()} method.
     * <p>
     * Values are computed in {@code double} precision and rounded only when they are stored.
     *
     * @param transformation a projective, affine, metric or Euclidean transformation.
     * @param result         array where the 16 values are stored in column-major order.
     * @param resultOffset   position of the result.
     * @throws IllegalArgumentException if the transformation is {@code null}, its class or the class of its rotation
     *                                  is not supported, or the range does not fit in the array. Nothing is written
     *                                  in that case.
     */
    public static void fromTransformation(final Transformation3D transformation, final float[] result,
            final int resultOffset) {
        copyFromTransformation(transformation, null, result, resultOffset);
    }

    /**
     * Sets a projective transformation from a matrix stored in an array in column-major order.
     * <p>
     * The internal state of the transformation is written in place, hence a matrix or array given to its
     * constructor or setters and still shared with it is modified too.
     *
     * @param matrix array containing the 16 values of the matrix in column-major order.
     * @param offset position of the matrix.
     * @param result transformation to be modified.
     * @throws IllegalArgumentException if the range does not fit in the array. Nothing is written in that case.
     */
    public static void toTransformation(final double[] matrix, final int offset,
            final ProjectiveTransformation3D result) {
        copyToProjective(matrix, null, offset, result);
    }

    /**
     * Sets an affine transformation from a matrix stored in an array in column-major order.
     * <p>
     * The internal state of the transformation is written in place, hence a matrix or array given to its
     * constructor or setters and still shared with it is modified too.
     *
     * @param matrix array containing the 16 values of the matrix in column-major order.
     * @param offset position of the matrix.
     * @param result transformation to be modified.
     * @return {@code false}, without modifying the result, if the last row of the matrix is not exactly {@code 0 0
     *         0 1}; {@code true} otherwise.
     * @throws IllegalArgumentException if the range does not fit in the array. Nothing is written in that case.
     */
    public static boolean toTransformation(final double[] matrix, final int offset,
            final AffineTransformation3D result) {
        return copyToAffine(matrix, null, offset, result);
    }

    /**
     * Sets a projective transformation from a matrix stored in an array in column-major order.
     * <p>
     * The internal state of the transformation is written in place, hence a matrix or array given to its
     * constructor or setters and still shared with it is modified too.
     *
     * @param matrix array containing the 16 values of the matrix in column-major order.
     * @param offset position of the matrix.
     * @param result transformation to be modified.
     * @throws IllegalArgumentException if the range does not fit in the array. Nothing is written in that case.
     */
    public static void toTransformation(final float[] matrix, final int offset,
            final ProjectiveTransformation3D result) {
        copyToProjective(null, matrix, offset, result);
    }

    /**
     * Sets an affine transformation from a matrix stored in an array in column-major order.
     * <p>
     * The internal state of the transformation is written in place, hence a matrix or array given to its
     * constructor or setters and still shared with it is modified too.
     *
     * @param matrix array containing the 16 values of the matrix in column-major order.
     * @param offset position of the matrix.
     * @param result transformation to be modified.
     * @return {@code false}, without modifying the result, if the last row of the matrix is not exactly {@code 0 0
     *         0 1}; {@code true} otherwise.
     * @throws IllegalArgumentException if the range does not fit in the array. Nothing is written in that case.
     */
    public static boolean toTransformation(final float[] matrix, final int offset,
            final AffineTransformation3D result) {
        return copyToAffine(null, matrix, offset, result);
    }

    /**
     * Implementation of {@code compose} for both types of arrays. For each pair of arrays only one is not null.
     *
     * @param translationD      translation as {@code double} values.
     * @param translationF      translation as {@code float} values.
     * @param translationOffset position of the translation.
     * @param rotationD         quaternion as {@code double} values.
     * @param rotationF         quaternion as {@code float} values.
     * @param rotationOffset    position of the quaternion.
     * @param scaleD            scale as {@code double} values.
     * @param scaleF            scale as {@code float} values.
     * @param scaleOffset       position of the scale.
     * @param resultD           result as {@code double} values.
     * @param resultF           result as {@code float} values.
     * @param resultOffset      position of the result.
     */
    private static void composeValues(
            final double[] translationD, final float[] translationF, final int translationOffset,
            final double[] rotationD, final float[] rotationF, final int rotationOffset,
            final double[] scaleD, final float[] scaleF, final int scaleOffset,
            final double[] resultD, final float[] resultF, final int resultOffset) {
        checkRange(translationOffset, VECTOR_LENGTH, length(translationD, translationF));
        checkRange(rotationOffset, QUATERNION_LENGTH, length(rotationD, rotationF));
        checkRange(scaleOffset, VECTOR_LENGTH, length(scaleD, scaleF));
        checkRange(resultOffset, MATRIX_LENGTH, length(resultD, resultF));

        var a = get(rotationD, rotationF, rotationOffset);
        var b = get(rotationD, rotationF, rotationOffset + 1);
        var c = get(rotationD, rotationF, rotationOffset + 2);
        var d = get(rotationD, rotationF, rotationOffset + 3);
        final var norm = Math.sqrt(a * a + b * b + c * c + d * d);
        a /= norm;
        b /= norm;
        c /= norm;
        d /= norm;

        final var sx = get(scaleD, scaleF, scaleOffset);
        final var sy = get(scaleD, scaleF, scaleOffset + 1);
        final var sz = get(scaleD, scaleF, scaleOffset + 2);
        final var tx = get(translationD, translationF, translationOffset);
        final var ty = get(translationD, translationF, translationOffset + 1);
        final var tz = get(translationD, translationF, translationOffset + 2);

        final var aa = a * a;
        final var ab = 2.0 * a * b;
        final var ac = 2.0 * a * c;
        final var ad = 2.0 * a * d;
        final var bb = b * b;
        final var bc = 2.0 * b * c;
        final var bd = 2.0 * b * d;
        final var cc = c * c;
        final var cd = 2.0 * c * d;
        final var dd = d * d;

        set(resultD, resultF, resultOffset, (aa + bb - cc - dd) * sx);
        set(resultD, resultF, resultOffset + 1, (bc + ad) * sx);
        set(resultD, resultF, resultOffset + 2, (bd - ac) * sx);
        set(resultD, resultF, resultOffset + 3, 0.0);
        set(resultD, resultF, resultOffset + 4, (bc - ad) * sy);
        set(resultD, resultF, resultOffset + 5, (aa - bb + cc - dd) * sy);
        set(resultD, resultF, resultOffset + 6, (cd + ab) * sy);
        set(resultD, resultF, resultOffset + 7, 0.0);
        set(resultD, resultF, resultOffset + 8, (bd + ac) * sz);
        set(resultD, resultF, resultOffset + 9, (cd - ab) * sz);
        set(resultD, resultF, resultOffset + 10, (aa - bb - cc + dd) * sz);
        set(resultD, resultF, resultOffset + 11, 0.0);
        set(resultD, resultF, resultOffset + 12, tx);
        set(resultD, resultF, resultOffset + 13, ty);
        set(resultD, resultF, resultOffset + 14, tz);
        set(resultD, resultF, resultOffset + 15, 1.0);
    }

    /**
     * Implementation of {@code multiply} for both types of arrays. For each pair of arrays only one is not null.
     *
     * @param ad           left operand as {@code double} values.
     * @param af           left operand as {@code float} values.
     * @param aOffset      position of the left operand.
     * @param bd           right operand as {@code double} values.
     * @param bf           right operand as {@code float} values.
     * @param bOffset      position of the right operand.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the result.
     */
    private static void multiplyValues(
            final double[] ad, final float[] af, final int aOffset,
            final double[] bd, final float[] bf, final int bOffset,
            final double[] resultD, final float[] resultF, final int resultOffset) {
        checkRange(aOffset, MATRIX_LENGTH, length(ad, af));
        checkRange(bOffset, MATRIX_LENGTH, length(bd, bf));
        checkRange(resultOffset, MATRIX_LENGTH, length(resultD, resultF));

        // all values are read before writing the result, whose range can overlap the operands
        final var a0 = get(ad, af, aOffset);
        final var a1 = get(ad, af, aOffset + 1);
        final var a2 = get(ad, af, aOffset + 2);
        final var a3 = get(ad, af, aOffset + 3);
        final var a4 = get(ad, af, aOffset + 4);
        final var a5 = get(ad, af, aOffset + 5);
        final var a6 = get(ad, af, aOffset + 6);
        final var a7 = get(ad, af, aOffset + 7);
        final var a8 = get(ad, af, aOffset + 8);
        final var a9 = get(ad, af, aOffset + 9);
        final var a10 = get(ad, af, aOffset + 10);
        final var a11 = get(ad, af, aOffset + 11);
        final var a12 = get(ad, af, aOffset + 12);
        final var a13 = get(ad, af, aOffset + 13);
        final var a14 = get(ad, af, aOffset + 14);
        final var a15 = get(ad, af, aOffset + 15);
        final var b0 = get(bd, bf, bOffset);
        final var b1 = get(bd, bf, bOffset + 1);
        final var b2 = get(bd, bf, bOffset + 2);
        final var b3 = get(bd, bf, bOffset + 3);
        final var b4 = get(bd, bf, bOffset + 4);
        final var b5 = get(bd, bf, bOffset + 5);
        final var b6 = get(bd, bf, bOffset + 6);
        final var b7 = get(bd, bf, bOffset + 7);
        final var b8 = get(bd, bf, bOffset + 8);
        final var b9 = get(bd, bf, bOffset + 9);
        final var b10 = get(bd, bf, bOffset + 10);
        final var b11 = get(bd, bf, bOffset + 11);
        final var b12 = get(bd, bf, bOffset + 12);
        final var b13 = get(bd, bf, bOffset + 13);
        final var b14 = get(bd, bf, bOffset + 14);
        final var b15 = get(bd, bf, bOffset + 15);

        set(resultD, resultF, resultOffset, a0 * b0 + a4 * b1 + a8 * b2 + a12 * b3);
        set(resultD, resultF, resultOffset + 1, a1 * b0 + a5 * b1 + a9 * b2 + a13 * b3);
        set(resultD, resultF, resultOffset + 2, a2 * b0 + a6 * b1 + a10 * b2 + a14 * b3);
        set(resultD, resultF, resultOffset + 3, a3 * b0 + a7 * b1 + a11 * b2 + a15 * b3);
        set(resultD, resultF, resultOffset + 4, a0 * b4 + a4 * b5 + a8 * b6 + a12 * b7);
        set(resultD, resultF, resultOffset + 5, a1 * b4 + a5 * b5 + a9 * b6 + a13 * b7);
        set(resultD, resultF, resultOffset + 6, a2 * b4 + a6 * b5 + a10 * b6 + a14 * b7);
        set(resultD, resultF, resultOffset + 7, a3 * b4 + a7 * b5 + a11 * b6 + a15 * b7);
        set(resultD, resultF, resultOffset + 8, a0 * b8 + a4 * b9 + a8 * b10 + a12 * b11);
        set(resultD, resultF, resultOffset + 9, a1 * b8 + a5 * b9 + a9 * b10 + a13 * b11);
        set(resultD, resultF, resultOffset + 10, a2 * b8 + a6 * b9 + a10 * b10 + a14 * b11);
        set(resultD, resultF, resultOffset + 11, a3 * b8 + a7 * b9 + a11 * b10 + a15 * b11);
        set(resultD, resultF, resultOffset + 12, a0 * b12 + a4 * b13 + a8 * b14 + a12 * b15);
        set(resultD, resultF, resultOffset + 13, a1 * b12 + a5 * b13 + a9 * b14 + a13 * b15);
        set(resultD, resultF, resultOffset + 14, a2 * b12 + a6 * b13 + a10 * b14 + a14 * b15);
        set(resultD, resultF, resultOffset + 15, a3 * b12 + a7 * b13 + a11 * b14 + a15 * b15);
    }

    /**
     * Implementation of {@code invert} and {@code normalMatrix} for both types of arrays. For each pair of arrays
     * only one is not null.
     * <p>
     * The columns of the upper 3x3 part are first divided by their lengths, so that singularity is evaluated
     * relative to the size of each column, and very large or small scales do not overflow or underflow. Row i of the
     * inverse is the cross product of the other two unit columns divided by the determinant and by length i.
     *
     * @param matrixD      matrix as {@code double} values.
     * @param matrixF      matrix as {@code float} values.
     * @param offset       position of the matrix.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the result.
     * @param normal       true to compute the normal matrix, false to compute the inverse.
     * @return false if the result cannot be computed, true otherwise.
     */
    private static boolean invertValues(
            final double[] matrixD, final float[] matrixF, final int offset,
            final double[] resultD, final float[] resultF, final int resultOffset, final boolean normal) {
        checkRange(offset, MATRIX_LENGTH, length(matrixD, matrixF));
        checkRange(resultOffset, normal ? NORMAL_MATRIX_LENGTH : MATRIX_LENGTH, length(resultD, resultF));

        final var m0 = get(matrixD, matrixF, offset);
        final var m1 = get(matrixD, matrixF, offset + 1);
        final var m2 = get(matrixD, matrixF, offset + 2);
        final var m3 = get(matrixD, matrixF, offset + 3);
        final var m4 = get(matrixD, matrixF, offset + 4);
        final var m5 = get(matrixD, matrixF, offset + 5);
        final var m6 = get(matrixD, matrixF, offset + 6);
        final var m7 = get(matrixD, matrixF, offset + 7);
        final var m8 = get(matrixD, matrixF, offset + 8);
        final var m9 = get(matrixD, matrixF, offset + 9);
        final var m10 = get(matrixD, matrixF, offset + 10);
        final var m11 = get(matrixD, matrixF, offset + 11);
        final var m12 = get(matrixD, matrixF, offset + 12);
        final var m13 = get(matrixD, matrixF, offset + 13);
        final var m14 = get(matrixD, matrixF, offset + 14);
        final var m15 = get(matrixD, matrixF, offset + 15);

        if (!normal && !(isAffineLastRow(m3, m7, m11, m15) && areFinite(m12, m13, m14))) {
            return false;
        }

        // lengths of the columns. Non-finite values produce non-finite lengths
        final var lx = norm(m0, m1, m2);
        final var ly = norm(m4, m5, m6);
        final var lz = norm(m8, m9, m10);
        if (!arePositiveAndFinite(lx, ly, lz)) {
            return false;
        }

        final var ux = m0 / lx;
        final var uy = m1 / lx;
        final var uz = m2 / lx;
        final var vx = m4 / ly;
        final var vy = m5 / ly;
        final var vz = m6 / ly;
        final var wx = m8 / lz;
        final var wy = m9 / lz;
        final var wz = m10 / lz;

        // v x w
        final var c0x = vy * wz - vz * wy;
        final var c0y = vz * wx - vx * wz;
        final var c0z = vx * wy - vy * wx;
        final var det = ux * c0x + uy * c0y + uz * c0z;
        final var tolerance = matrixF != null ? FLOAT_SINGULARITY_TOLERANCE : DOUBLE_SINGULARITY_TOLERANCE;
        if (Math.abs(det) <= tolerance) {
            return false;
        }

        // rows of the inverse
        final var dx = det * lx;
        final var dy = det * ly;
        final var dz = det * lz;
        final var r00 = c0x / dx;
        final var r01 = c0y / dx;
        final var r02 = c0z / dx;
        // w x u
        final var r10 = (wy * uz - wz * uy) / dy;
        final var r11 = (wz * ux - wx * uz) / dy;
        final var r12 = (wx * uy - wy * ux) / dy;
        // u x v
        final var r20 = (uy * vz - uz * vy) / dz;
        final var r21 = (uz * vx - ux * vz) / dz;
        final var r22 = (ux * vy - uy * vx) / dz;

        // with extreme scales the inverse can overflow the type of the result even if the matrix is not singular
        final var isFloat = resultF != null;
        if (!(areStorable(isFloat, r00, r01, r02) && areStorable(isFloat, r10, r11, r12)
                && areStorable(isFloat, r20, r21, r22))) {
            return false;
        }

        if (normal) {
            // columns of the inverse transpose are the rows of the inverse
            set(resultD, resultF, resultOffset, r00);
            set(resultD, resultF, resultOffset + 1, r01);
            set(resultD, resultF, resultOffset + 2, r02);
            set(resultD, resultF, resultOffset + 3, r10);
            set(resultD, resultF, resultOffset + 4, r11);
            set(resultD, resultF, resultOffset + 5, r12);
            set(resultD, resultF, resultOffset + 6, r20);
            set(resultD, resultF, resultOffset + 7, r21);
            set(resultD, resultF, resultOffset + 8, r22);
        } else {
            final var tx = -(r00 * m12 + r01 * m13 + r02 * m14);
            final var ty = -(r10 * m12 + r11 * m13 + r12 * m14);
            final var tz = -(r20 * m12 + r21 * m13 + r22 * m14);
            if (!areStorable(isFloat, tx, ty, tz)) {
                return false;
            }

            set(resultD, resultF, resultOffset, r00);
            set(resultD, resultF, resultOffset + 1, r10);
            set(resultD, resultF, resultOffset + 2, r20);
            set(resultD, resultF, resultOffset + 3, 0.0);
            set(resultD, resultF, resultOffset + 4, r01);
            set(resultD, resultF, resultOffset + 5, r11);
            set(resultD, resultF, resultOffset + 6, r21);
            set(resultD, resultF, resultOffset + 7, 0.0);
            set(resultD, resultF, resultOffset + 8, r02);
            set(resultD, resultF, resultOffset + 9, r12);
            set(resultD, resultF, resultOffset + 10, r22);
            set(resultD, resultF, resultOffset + 11, 0.0);
            set(resultD, resultF, resultOffset + 12, tx);
            set(resultD, resultF, resultOffset + 13, ty);
            set(resultD, resultF, resultOffset + 14, tz);
            set(resultD, resultF, resultOffset + 15, 1.0);
        }
        return true;
    }

    /**
     * Implementation of {@code decompose} for both types of arrays. For each pair of arrays only one is not null.
     *
     * @param matrixD           matrix as {@code double} values.
     * @param matrixF           matrix as {@code float} values.
     * @param offset            position of the matrix.
     * @param translationD      translation as {@code double} values.
     * @param translationF      translation as {@code float} values.
     * @param translationOffset position of the translation.
     * @param rotationD         quaternion as {@code double} values.
     * @param rotationF         quaternion as {@code float} values.
     * @param rotationOffset    position of the quaternion.
     * @param scaleD            scale as {@code double} values.
     * @param scaleF            scale as {@code float} values.
     * @param scaleOffset       position of the scale.
     * @return false if the matrix cannot be decomposed, true otherwise.
     */
    private static boolean decomposeValues(
            final double[] matrixD, final float[] matrixF, final int offset,
            final double[] translationD, final float[] translationF, final int translationOffset,
            final double[] rotationD, final float[] rotationF, final int rotationOffset,
            final double[] scaleD, final float[] scaleF, final int scaleOffset) {
        checkRange(offset, MATRIX_LENGTH, length(matrixD, matrixF));
        checkRange(translationOffset, VECTOR_LENGTH, length(translationD, translationF));
        checkRange(rotationOffset, QUATERNION_LENGTH, length(rotationD, rotationF));
        checkRange(scaleOffset, VECTOR_LENGTH, length(scaleD, scaleF));

        final var m0 = get(matrixD, matrixF, offset);
        final var m1 = get(matrixD, matrixF, offset + 1);
        final var m2 = get(matrixD, matrixF, offset + 2);
        final var m3 = get(matrixD, matrixF, offset + 3);
        final var m4 = get(matrixD, matrixF, offset + 4);
        final var m5 = get(matrixD, matrixF, offset + 5);
        final var m6 = get(matrixD, matrixF, offset + 6);
        final var m7 = get(matrixD, matrixF, offset + 7);
        final var m8 = get(matrixD, matrixF, offset + 8);
        final var m9 = get(matrixD, matrixF, offset + 9);
        final var m10 = get(matrixD, matrixF, offset + 10);
        final var m11 = get(matrixD, matrixF, offset + 11);
        final var m12 = get(matrixD, matrixF, offset + 12);
        final var m13 = get(matrixD, matrixF, offset + 13);
        final var m14 = get(matrixD, matrixF, offset + 14);
        final var m15 = get(matrixD, matrixF, offset + 15);

        final var sx = norm(m0, m1, m2);
        final var sy = norm(m4, m5, m6);
        final var sz = norm(m8, m9, m10);
        if (!isAffineLastRow(m3, m7, m11, m15) || !areFinite(m12, m13, m14) || !arePositiveAndFinite(sx, sy, sz)) {
            return false;
        }

        var ux = m0 / sx;
        var uy = m1 / sx;
        var uz = m2 / sx;
        final var vx = m4 / sy;
        final var vy = m5 / sy;
        final var vz = m6 / sy;
        final var wx = m8 / sz;
        final var wy = m9 / sz;
        final var wz = m10 / sz;

        final var tolerance = matrixF != null ? FLOAT_SHEAR_TOLERANCE : DOUBLE_SHEAR_TOLERANCE;
        if (Math.abs(ux * vx + uy * vy + uz * vz) > tolerance
                || Math.abs(ux * wx + uy * wy + uz * wz) > tolerance
                || Math.abs(vx * wx + vy * wy + vz * wz) > tolerance) {
            return false;
        }

        var scaleX = sx;
        if (ux * (vy * wz - vz * wy) + uy * (vz * wx - vx * wz) + uz * (vx * wy - vy * wx) < 0.0) {
            // mirrored matrix: the sign is assigned to the X axis, so that the remaining basis is a rotation
            scaleX = -sx;
            ux = -ux;
            uy = -uy;
            uz = -uz;
        }

        // Quaternion.matrixRotationToQuaternion is not used because it needs Matrix and Quaternion instances, and
        // it loses precision when the trace is close to -1 (rotations close to 180 degrees). Instead, the largest
        // of the four components is computed first and used as a pivot to obtain the other ones
        final var trace = ux + vy + wz;
        final double a;
        final double b;
        final double c;
        final double d;
        if (trace >= ux && trace >= vy && trace >= wz) {
            final var s = 2.0 * Math.sqrt(1.0 + trace);
            a = 0.25 * s;
            b = (vz - wy) / s;
            c = (wx - uz) / s;
            d = (uy - vx) / s;
        } else if (ux >= vy && ux >= wz) {
            final var s = 2.0 * Math.sqrt(1.0 + ux - vy - wz);
            a = (vz - wy) / s;
            b = 0.25 * s;
            c = (vx + uy) / s;
            d = (wx + uz) / s;
        } else if (vy >= wz) {
            final var s = 2.0 * Math.sqrt(1.0 - ux + vy - wz);
            a = (wx - uz) / s;
            b = (vx + uy) / s;
            c = 0.25 * s;
            d = (wy + vz) / s;
        } else {
            final var s = 2.0 * Math.sqrt(1.0 - ux - vy + wz);
            a = (uy - vx) / s;
            b = (wx + uz) / s;
            c = (wy + vz) / s;
            d = 0.25 * s;
        }
        final var norm = Math.sqrt(a * a + b * b + c * c + d * d);

        set(translationD, translationF, translationOffset, m12);
        set(translationD, translationF, translationOffset + 1, m13);
        set(translationD, translationF, translationOffset + 2, m14);
        set(rotationD, rotationF, rotationOffset, a / norm);
        set(rotationD, rotationF, rotationOffset + 1, b / norm);
        set(rotationD, rotationF, rotationOffset + 2, c / norm);
        set(rotationD, rotationF, rotationOffset + 3, d / norm);
        set(scaleD, scaleF, scaleOffset, scaleX);
        set(scaleD, scaleF, scaleOffset + 1, sy);
        set(scaleD, scaleF, scaleOffset + 2, sz);
        return true;
    }

    /**
     * Implementation of {@code transformPoints} and {@code transformVectors} for both types of arrays. For each pair
     * of arrays only one is not null.
     *
     * @param matrixD      matrix as {@code double} values.
     * @param matrixF      matrix as {@code float} values.
     * @param matrixOffset position of the matrix.
     * @param inputD       input as {@code double} values.
     * @param inputF       input as {@code float} values.
     * @param offset       position of the first input element.
     * @param stride       stride of input elements.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the first result.
     * @param resultStride stride of results.
     * @param count        number of elements.
     * @param points       true to transform points, false to transform vectors.
     */
    private static void transformValues(
            final double[] matrixD, final float[] matrixF, final int matrixOffset,
            final double[] inputD, final float[] inputF, final int offset, final int stride,
            final double[] resultD, final float[] resultF, final int resultOffset, final int resultStride,
            final int count, final boolean points) {
        if (count < 0 || stride < VECTOR_LENGTH || resultStride < VECTOR_LENGTH) {
            throw new IllegalArgumentException();
        }
        checkRange(matrixOffset, MATRIX_LENGTH, length(matrixD, matrixF));
        checkRange(offset, stridedLength(stride, count), length(inputD, inputF));
        checkRange(resultOffset, stridedLength(resultStride, count), length(resultD, resultF));

        final var m0 = get(matrixD, matrixF, matrixOffset);
        final var m1 = get(matrixD, matrixF, matrixOffset + 1);
        final var m2 = get(matrixD, matrixF, matrixOffset + 2);
        final var m3 = get(matrixD, matrixF, matrixOffset + 3);
        final var m4 = get(matrixD, matrixF, matrixOffset + 4);
        final var m5 = get(matrixD, matrixF, matrixOffset + 5);
        final var m6 = get(matrixD, matrixF, matrixOffset + 6);
        final var m7 = get(matrixD, matrixF, matrixOffset + 7);
        final var m8 = get(matrixD, matrixF, matrixOffset + 8);
        final var m9 = get(matrixD, matrixF, matrixOffset + 9);
        final var m10 = get(matrixD, matrixF, matrixOffset + 10);
        final var m11 = get(matrixD, matrixF, matrixOffset + 11);
        final var m12 = get(matrixD, matrixF, matrixOffset + 12);
        final var m13 = get(matrixD, matrixF, matrixOffset + 13);
        final var m14 = get(matrixD, matrixF, matrixOffset + 14);
        final var m15 = get(matrixD, matrixF, matrixOffset + 15);

        final var tx = points ? m12 : 0.0;
        final var ty = points ? m13 : 0.0;
        final var tz = points ? m14 : 0.0;
        final var divide = points && !isAffineLastRow(m3, m7, m11, m15);
        for (var i = 0; i < count; i++) {
            final var in = offset + i * stride;
            final var out = resultOffset + i * resultStride;
            final var x = get(inputD, inputF, in);
            final var y = get(inputD, inputF, in + 1);
            final var z = get(inputD, inputF, in + 2);
            var rx = m0 * x + m4 * y + m8 * z + tx;
            var ry = m1 * x + m5 * y + m9 * z + ty;
            var rz = m2 * x + m6 * y + m10 * z + tz;
            if (divide) {
                final var w = m3 * x + m7 * y + m11 * z + m15;
                rx /= w;
                ry /= w;
                rz /= w;
            }
            set(resultD, resultF, out, rx);
            set(resultD, resultF, out + 1, ry);
            set(resultD, resultF, out + 2, rz);
        }
    }

    /**
     * Implementation of {@code perspective} for both types of arrays. Only one of the arrays is not null.
     *
     * @param verticalFieldOfView vertical field of view in radians.
     * @param aspectRatio         aspect ratio.
     * @param near                near plane distance.
     * @param far                 far plane distance.
     * @param resultD             result as {@code double} values.
     * @param resultF             result as {@code float} values.
     * @param resultOffset        position of the result.
     */
    private static void perspectiveValues(
            final double verticalFieldOfView, final double aspectRatio, final double near, final double far,
            final double[] resultD, final float[] resultF, final int resultOffset) {
        // conditions are written so that NaN values are rejected
        if (!(verticalFieldOfView > 0.0 && verticalFieldOfView < Math.PI && isPositiveAndFinite(aspectRatio)
                && near > 0.0 && far > near)) {
            throw new IllegalArgumentException();
        }
        checkRange(resultOffset, MATRIX_LENGTH, length(resultD, resultF));

        final var tan = Math.tan(0.5 * verticalFieldOfView);
        final var infinite = far == Double.POSITIVE_INFINITY;
        final var depthScale = infinite ? -1.0 : (far + near) / (near - far);
        // far / (near - far) is computed first so that large far planes do not overflow
        final var depthOffset = infinite ? -2.0 * near : 2.0 * near * (far / (near - far));

        set(resultD, resultF, resultOffset, 1.0 / (aspectRatio * tan));
        set(resultD, resultF, resultOffset + 1, 0.0);
        set(resultD, resultF, resultOffset + 2, 0.0);
        set(resultD, resultF, resultOffset + 3, 0.0);
        set(resultD, resultF, resultOffset + 4, 0.0);
        set(resultD, resultF, resultOffset + 5, 1.0 / tan);
        set(resultD, resultF, resultOffset + 6, 0.0);
        set(resultD, resultF, resultOffset + 7, 0.0);
        set(resultD, resultF, resultOffset + 8, 0.0);
        set(resultD, resultF, resultOffset + 9, 0.0);
        set(resultD, resultF, resultOffset + 10, depthScale);
        set(resultD, resultF, resultOffset + 11, -1.0);
        set(resultD, resultF, resultOffset + 12, 0.0);
        set(resultD, resultF, resultOffset + 13, 0.0);
        set(resultD, resultF, resultOffset + 14, depthOffset);
        set(resultD, resultF, resultOffset + 15, 0.0);
    }

    /**
     * Implementation of {@code orthographic} for both types of arrays. Only one of the arrays is not null.
     *
     * @param halfWidth    half width of the view volume.
     * @param halfHeight   half height of the view volume.
     * @param near         near plane distance.
     * @param far          far plane distance.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the result.
     */
    private static void orthographicValues(
            final double halfWidth, final double halfHeight, final double near, final double far,
            final double[] resultD, final float[] resultF, final int resultOffset) {
        if (!(isPositiveAndFinite(halfWidth) && isPositiveAndFinite(halfHeight) && Double.isFinite(near)
                && Double.isFinite(far) && far > near)) {
            throw new IllegalArgumentException();
        }
        checkRange(resultOffset, MATRIX_LENGTH, length(resultD, resultF));

        set(resultD, resultF, resultOffset, 1.0 / halfWidth);
        set(resultD, resultF, resultOffset + 1, 0.0);
        set(resultD, resultF, resultOffset + 2, 0.0);
        set(resultD, resultF, resultOffset + 3, 0.0);
        set(resultD, resultF, resultOffset + 4, 0.0);
        set(resultD, resultF, resultOffset + 5, 1.0 / halfHeight);
        set(resultD, resultF, resultOffset + 6, 0.0);
        set(resultD, resultF, resultOffset + 7, 0.0);
        set(resultD, resultF, resultOffset + 8, 0.0);
        set(resultD, resultF, resultOffset + 9, 0.0);
        set(resultD, resultF, resultOffset + 10, 2.0 / (near - far));
        set(resultD, resultF, resultOffset + 11, 0.0);
        set(resultD, resultF, resultOffset + 12, 0.0);
        set(resultD, resultF, resultOffset + 13, 0.0);
        set(resultD, resultF, resultOffset + 14, (far + near) / (near - far));
        set(resultD, resultF, resultOffset + 15, 1.0);
    }

    /**
     * Implementation of {@code fromMatrix} for both types of arrays. Only one of the arrays is not null.
     *
     * @param matrix       matrix to be copied.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the result.
     */
    private static void copyFromMatrix(
            final Matrix matrix, final double[] resultD, final float[] resultF, final int resultOffset) {
        checkSize(matrix);
        checkRange(resultOffset, MATRIX_LENGTH, length(resultD, resultF));

        for (var i = 0; i < MATRIX_LENGTH; i++) {
            set(resultD, resultF, resultOffset + i, matrix.getElementAt(i % 4, i / 4));
        }
    }

    /**
     * Implementation of {@code toMatrix} for both types of arrays. Only one of the arrays is not null.
     *
     * @param matrixD matrix as {@code double} values.
     * @param matrixF matrix as {@code float} values.
     * @param offset  position of the matrix.
     * @param result  matrix where values are stored.
     */
    private static void copyToMatrix(
            final double[] matrixD, final float[] matrixF, final int offset, final Matrix result) {
        checkSize(result);
        checkRange(offset, MATRIX_LENGTH, length(matrixD, matrixF));

        for (var i = 0; i < MATRIX_LENGTH; i++) {
            result.setElementAt(i % 4, i / 4, get(matrixD, matrixF, offset + i));
        }
    }

    /**
     * Implementation of {@code fromTransformation} for both types of arrays. Only one of the arrays is not null.
     *
     * @param transformation transformation to be read.
     * @param resultD        result as {@code double} values.
     * @param resultF        result as {@code float} values.
     * @param resultOffset   position of the result.
     */
    private static void copyFromTransformation(
            final Transformation3D transformation, final double[] resultD, final float[] resultF,
            final int resultOffset) {
        checkRange(resultOffset, MATRIX_LENGTH, length(resultD, resultF));

        if (transformation instanceof ProjectiveTransformation3D projective) {
            copyFromProjective(projective.getT(), resultD, resultF, resultOffset);
        } else if (transformation instanceof AffineTransformation3D affine) {
            final var a = affine.getA();
            for (var column = 0; column < VECTOR_LENGTH; column++) {
                for (var row = 0; row < VECTOR_LENGTH; row++) {
                    set(resultD, resultF, resultOffset + 4 * column + row, a.getElementAt(row, column));
                }
            }
            writeAffineBorder(affine.getTranslationX(), affine.getTranslationY(), affine.getTranslationZ(),
                    resultD, resultF, resultOffset);
        } else if (transformation instanceof EuclideanTransformation3D euclidean) {
            // metric transformations are Euclidean ones with a scale
            final var scale = euclidean instanceof MetricTransformation3D metric ? metric.getScale() : 1.0;
            writeRotation(euclidean.getRotation(), scale, resultD, resultF, resultOffset);
            writeAffineBorder(euclidean.getTranslationX(), euclidean.getTranslationY(), euclidean.getTranslationZ(),
                    resultD, resultF, resultOffset);
        } else {
            throw new IllegalArgumentException();
        }
    }

    /**
     * Copies the matrix of a projective transformation, dividing it by its last element when its last row is exactly
     * {@code 0 0 0 w}.
     *
     * @param t            matrix of a projective transformation.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the result.
     */
    private static void copyFromProjective(
            final Matrix t, final double[] resultD, final float[] resultF, final int resultOffset) {
        final var m0 = t.getElementAt(0, 0);
        final var m1 = t.getElementAt(1, 0);
        final var m2 = t.getElementAt(2, 0);
        final var m3 = t.getElementAt(3, 0);
        final var m4 = t.getElementAt(0, 1);
        final var m5 = t.getElementAt(1, 1);
        final var m6 = t.getElementAt(2, 1);
        final var m7 = t.getElementAt(3, 1);
        final var m8 = t.getElementAt(0, 2);
        final var m9 = t.getElementAt(1, 2);
        final var m10 = t.getElementAt(2, 2);
        final var m11 = t.getElementAt(3, 2);
        final var m12 = t.getElementAt(0, 3);
        final var m13 = t.getElementAt(1, 3);
        final var m14 = t.getElementAt(2, 3);
        final var m15 = t.getElementAt(3, 3);

        // the last row must be exactly 0 0 0 w, which is what a transformation built from affine data stores, also
        // after being normalised. A tolerance is not used (as ProjectiveTransformation3D.isAffine does), because
        // it is relative to the linear part, and a large linear part would discard small but significant terms
        final var affine = m3 == 0.0 && m7 == 0.0 && m11 == 0.0 && m15 != 0.0 && Double.isFinite(m15);
        final var divisor = affine ? m15 : 1.0;

        set(resultD, resultF, resultOffset, m0 / divisor);
        set(resultD, resultF, resultOffset + 1, m1 / divisor);
        set(resultD, resultF, resultOffset + 2, m2 / divisor);
        set(resultD, resultF, resultOffset + 3, affine ? 0.0 : m3);
        set(resultD, resultF, resultOffset + 4, m4 / divisor);
        set(resultD, resultF, resultOffset + 5, m5 / divisor);
        set(resultD, resultF, resultOffset + 6, m6 / divisor);
        set(resultD, resultF, resultOffset + 7, affine ? 0.0 : m7);
        set(resultD, resultF, resultOffset + 8, m8 / divisor);
        set(resultD, resultF, resultOffset + 9, m9 / divisor);
        set(resultD, resultF, resultOffset + 10, m10 / divisor);
        set(resultD, resultF, resultOffset + 11, affine ? 0.0 : m11);
        set(resultD, resultF, resultOffset + 12, m12 / divisor);
        set(resultD, resultF, resultOffset + 13, m13 / divisor);
        set(resultD, resultF, resultOffset + 14, m14 / divisor);
        set(resultD, resultF, resultOffset + 15, affine ? 1.0 : m15);
    }

    /**
     * Writes the translation and the last row {@code 0 0 0 1} of an affine matrix.
     *
     * @param tx           x translation.
     * @param ty           y translation.
     * @param tz           z translation.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the result.
     */
    private static void writeAffineBorder(
            final double tx, final double ty, final double tz, final double[] resultD, final float[] resultF,
            final int resultOffset) {
        set(resultD, resultF, resultOffset + 3, 0.0);
        set(resultD, resultF, resultOffset + 7, 0.0);
        set(resultD, resultF, resultOffset + 11, 0.0);
        set(resultD, resultF, resultOffset + 12, tx);
        set(resultD, resultF, resultOffset + 13, ty);
        set(resultD, resultF, resultOffset + 14, tz);
        set(resultD, resultF, resultOffset + 15, 1.0);
    }

    /**
     * Writes the upper 3x3 part of a matrix from a rotation, with the same values as
     * {@link Rotation3D#asInhomogeneousMatrix()}, but without creating objects or modifying the rotation.
     *
     * @param rotation     rotation to be read.
     * @param scale        scale applied to the rotation.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the matrix.
     * @throws IllegalArgumentException if the class of the rotation is not supported. Nothing is written.
     */
    private static void writeRotation(
            final Rotation3D rotation, final double scale, final double[] resultD, final float[] resultF,
            final int resultOffset) {
        if (rotation instanceof Quaternion q) {
            writeQuaternionRotation(q, scale, resultD, resultF, resultOffset);
        } else if (rotation instanceof MatrixRotation3D matrixRotation) {
            final var m = matrixRotation.internalMatrix;
            for (var column = 0; column < VECTOR_LENGTH; column++) {
                for (var row = 0; row < VECTOR_LENGTH; row++) {
                    set(resultD, resultF, resultOffset + 4 * column + row, m.getElementAt(row, column) * scale);
                }
            }
        } else if (rotation instanceof AxisRotation3D axisRotation) {
            writeAxisRotation(axisRotation, scale, resultD, resultF, resultOffset);
        } else {
            throw new IllegalArgumentException();
        }
    }

    /**
     * Writes the upper 3x3 part of a matrix from a quaternion, which is not normalised (as
     * {@link Quaternion#toMatrixRotation(Matrix)}).
     *
     * @param q            quaternion to be read.
     * @param scale        scale applied to the rotation.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the matrix.
     */
    private static void writeQuaternionRotation(
            final Quaternion q, final double scale, final double[] resultD, final float[] resultF,
            final int resultOffset) {
        final var a = q.getA();
        final var b = q.getB();
        final var c = q.getC();
        final var d = q.getD();

        final var aa = a * a;
        final var ab = 2.0 * a * b;
        final var ac = 2.0 * a * c;
        final var ad = 2.0 * a * d;
        final var bb = b * b;
        final var bc = 2.0 * b * c;
        final var bd = 2.0 * b * d;
        final var cc = c * c;
        final var cd = 2.0 * c * d;
        final var dd = d * d;

        set(resultD, resultF, resultOffset, (aa + bb - cc - dd) * scale);
        set(resultD, resultF, resultOffset + 1, (bc + ad) * scale);
        set(resultD, resultF, resultOffset + 2, (bd - ac) * scale);
        set(resultD, resultF, resultOffset + 4, (bc - ad) * scale);
        set(resultD, resultF, resultOffset + 5, (aa - bb + cc - dd) * scale);
        set(resultD, resultF, resultOffset + 6, (cd + ab) * scale);
        set(resultD, resultF, resultOffset + 8, (bd + ac) * scale);
        set(resultD, resultF, resultOffset + 9, (cd - ab) * scale);
        set(resultD, resultF, resultOffset + 10, (aa - bb - cc + dd) * scale);
    }

    /**
     * Writes the upper 3x3 part of a matrix from an axis and angle rotation.
     *
     * @param rotation     rotation to be read.
     * @param scale        scale applied to the rotation.
     * @param resultD      result as {@code double} values.
     * @param resultF      result as {@code float} values.
     * @param resultOffset position of the matrix.
     */
    private static void writeAxisRotation(
            final AxisRotation3D rotation, final double scale, final double[] resultD, final float[] resultF,
            final int resultOffset) {
        var x = rotation.getAxisX();
        var y = rotation.getAxisY();
        var z = rotation.getAxisZ();
        final var magnitude = Math.sqrt(x * x + y * y + z * z);
        if (magnitude > AxisRotation3D.EPS) {
            x /= magnitude;
            y /= magnitude;
            z /= magnitude;
        }

        final var theta = rotation.getRotationAngle();
        final var c = Math.cos(theta);
        final var s = Math.sin(theta);
        final var t = 1.0 - c;
        final var xy = x * y * t;
        final var xz = x * z * t;
        final var yz = y * z * t;
        final var xs = x * s;
        final var ys = y * s;
        final var zs = z * s;

        set(resultD, resultF, resultOffset, (c + x * x * t) * scale);
        set(resultD, resultF, resultOffset + 1, (xy + zs) * scale);
        set(resultD, resultF, resultOffset + 2, (xz - ys) * scale);
        set(resultD, resultF, resultOffset + 4, (xy - zs) * scale);
        set(resultD, resultF, resultOffset + 5, (c + y * y * t) * scale);
        set(resultD, resultF, resultOffset + 6, (yz + xs) * scale);
        set(resultD, resultF, resultOffset + 8, (xz + ys) * scale);
        set(resultD, resultF, resultOffset + 9, (yz - xs) * scale);
        set(resultD, resultF, resultOffset + 10, (c + z * z * t) * scale);
    }

    /**
     * Implementation of {@code toTransformation} for projective transformations. Only one of the arrays is not null.
     *
     * @param matrixD matrix as {@code double} values.
     * @param matrixF matrix as {@code float} values.
     * @param offset  position of the matrix.
     * @param result  transformation to be modified.
     */
    private static void copyToProjective(
            final double[] matrixD, final float[] matrixF, final int offset,
            final ProjectiveTransformation3D result) {
        final var t = result.getT();
        copyToMatrix(matrixD, matrixF, offset, t);
        // sets the same instance again so that it is no longer considered to be normalized
        result.setT(t);
    }

    /**
     * Implementation of {@code toTransformation} for affine transformations. Only one of the arrays is not null.
     *
     * @param matrixD matrix as {@code double} values.
     * @param matrixF matrix as {@code float} values.
     * @param offset  position of the matrix.
     * @param result  transformation to be modified.
     * @return false if the matrix is not affine, true otherwise.
     */
    private static boolean copyToAffine(
            final double[] matrixD, final float[] matrixF, final int offset, final AffineTransformation3D result) {
        checkRange(offset, MATRIX_LENGTH, length(matrixD, matrixF));
        if (!isAffineLastRow(get(matrixD, matrixF, offset + 3), get(matrixD, matrixF, offset + 7),
                get(matrixD, matrixF, offset + 11), get(matrixD, matrixF, offset + 15))) {
            return false;
        }

        final var a = result.getA();
        for (var column = 0; column < VECTOR_LENGTH; column++) {
            for (var row = 0; row < VECTOR_LENGTH; row++) {
                a.setElementAt(row, column, get(matrixD, matrixF, offset + 4 * column + row));
            }
        }
        result.setTranslationX(get(matrixD, matrixF, offset + 12));
        result.setTranslationY(get(matrixD, matrixF, offset + 13));
        result.setTranslationZ(get(matrixD, matrixF, offset + 14));
        return true;
    }

    /**
     * Checks that a matrix is 4x4.
     *
     * @param matrix matrix to be checked.
     * @throws IllegalArgumentException if it is not 4x4.
     */
    private static void checkSize(final Matrix matrix) {
        if (matrix.getRows() != 4 || matrix.getColumns() != 4) {
            throw new IllegalArgumentException();
        }
    }

    /**
     * Checks that a range fits in an array.
     *
     * @param offset position of the range.
     * @param count  number of values of the range.
     * @param length length of the array.
     * @throws IllegalArgumentException if offset is negative or there are less than count values after it.
     */
    private static void checkRange(final int offset, final long count, final int length) {
        // length - count cannot overflow, unlike offset + count
        if (offset < 0 || offset > length - count) {
            throw new IllegalArgumentException();
        }
    }

    /**
     * Gets the number of values spanned by strided elements, computed as a long so that it cannot overflow.
     *
     * @param stride stride of the elements.
     * @param count  number of elements.
     * @return number of values from the start of the first element to the end of the last one.
     */
    private static long stridedLength(final int stride, final int count) {
        return count == 0 ? 0L : (long) (count - 1) * stride + VECTOR_LENGTH;
    }

    /**
     * Gets the length of the array that is not null.
     *
     * @param d array of {@code double} values.
     * @param f array of {@code float} values.
     * @return length of the array.
     */
    private static int length(final double[] d, final float[] f) {
        return d != null ? d.length : f.length;
    }

    /**
     * Reads a value from the array that is not null.
     *
     * @param d     array of {@code double} values.
     * @param f     array of {@code float} values.
     * @param index position of the value.
     * @return the value.
     */
    private static double get(final double[] d, final float[] f, final int index) {
        return d != null ? d[index] : f[index];
    }

    /**
     * Stores a value into the array that is not null, rounding it for {@code float} arrays.
     *
     * @param d     array of {@code double} values.
     * @param f     array of {@code float} values.
     * @param index position of the value.
     * @param value value to be stored.
     */
    private static void set(final double[] d, final float[] f, final int index, final double value) {
        if (d != null) {
            d[index] = value;
        } else {
            f[index] = (float) value;
        }
    }

    /**
     * Gets the euclidean norm of three values without intermediate overflow or underflow.
     *
     * @param x first value.
     * @param y second value.
     * @param z third value.
     * @return the norm.
     */
    private static double norm(final double x, final double y, final double z) {
        return Math.hypot(Math.hypot(x, y), z);
    }

    /**
     * Indicates whether the last row of a matrix is exactly {@code 0 0 0 1}.
     *
     * @param m3  element (3, 0).
     * @param m7  element (3, 1).
     * @param m11 element (3, 2).
     * @param m15 element (3, 3).
     * @return true if it is, false otherwise.
     */
    private static boolean isAffineLastRow(final double m3, final double m7, final double m11, final double m15) {
        return m3 == 0.0 && m7 == 0.0 && m11 == 0.0 && m15 == 1.0;
    }

    /**
     * Indicates whether three values are finite.
     *
     * @param x first value.
     * @param y second value.
     * @param z third value.
     * @return true if all are finite, false otherwise.
     */
    private static boolean areFinite(final double x, final double y, final double z) {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z);
    }

    /**
     * Indicates whether three values are finite once stored in the type of a result, since a finite {@code double}
     * value can be infinite when rounded to {@code float}.
     *
     * @param isFloat true if values are stored as {@code float}, false if they are stored as {@code double}.
     * @param x       1st value.
     * @param y       2nd value.
     * @param z       3rd value.
     * @return true if the three stored values are finite, false otherwise.
     */
    private static boolean areStorable(final boolean isFloat, final double x, final double y, final double z) {
        return isFloat
                ? Float.isFinite((float) x) && Float.isFinite((float) y) && Float.isFinite((float) z)
                : areFinite(x, y, z);
    }

    /**
     * Indicates whether a value is positive and finite.
     *
     * @param value value to be checked.
     * @return true if it is, false otherwise (also for {@code NaN}).
     */
    private static boolean isPositiveAndFinite(final double value) {
        return value > 0.0 && value < Double.POSITIVE_INFINITY;
    }

    /**
     * Indicates whether three values are positive and finite.
     *
     * @param x first value.
     * @param y second value.
     * @param z third value.
     * @return true if all are, false otherwise.
     */
    private static boolean arePositiveAndFinite(final double x, final double y, final double z) {
        return isPositiveAndFinite(x) && isPositiveAndFinite(y) && isPositiveAndFinite(z);
    }
}
