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
package com.irurueta.geometry.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.geometry.CoincidentPlanesException;
import com.irurueta.geometry.EuclideanTransformation3D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Plane;

import java.util.ArrayList;
import java.util.List;

/**
 * Estimator of a 3D Euclidean (rigid) transformation based on plane correspondences.
 * A Euclidean transformation maps points as {@code x' = R*x + t}, where R is a 3D rotation and t a translation.
 * Hence, a plane with unit normal n and offset d (i.e. {@code n·x + d = 0}) is mapped to a plane having normal
 * {@code n' = ±R*n} and offset {@code d' = ±(d - (R*n)·t)}, where the sign is unknown for each correspondence
 * because planes are expressed in homogeneous coordinates.
 * A minimum of 3 matched 3D input/output planes is required for estimation, and their normals must span the whole
 * 3D space. Unlike the metric case (where the scale must also be observed), three planes meeting at a single point
 * are a valid configuration, since no scale has to be estimated.
 * If more planes are provided an LMSE (Least Mean Squared Error) solution will be found.
 * The estimation is done in closed form and decoupled: first the unknown sign of each output plane is resolved and
 * the rotation is estimated from the oriented plane normals by solving an orthogonal Procrustes (Kabsch) problem
 * using SVD, and then the translation is found by solving a linear least-squares system.
 * To resolve the unknown signs, the two input planes having the least parallel normals are used to compute an
 * initial rotation for each of the 4 possible sign combinations of their output planes, the remaining output
 * planes are oriented with respect to each initial rotation, and the hypothesis having the smallest residual is
 * kept.
 * Symmetric configurations admitting a non-identity rotation that maps every input plane onto itself (e.g. the
 * corner of a box, formed by 3 mutually orthogonal planes) are ambiguous, and any of the valid solutions is
 * returned. All hypotheses having a residual similar to the best one can be obtained (package-private) so that
 * robust estimators can consider them all.
 * Provided planes are never modified.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 */
public class PlaneCorrespondenceEuclideanTransformation3DEstimator {

    /**
     * Minimum required number of matched planes.
     */
    public static final int MINIMUM_SIZE = 3;

    /**
     * Number of components of a plane normal vector.
     */
    private static final int NORMAL_LENGTH = PlaneEstimationHelper.NORMAL_LENGTH;

    /**
     * Minimum reciprocal condition number of the matrix of input normals. Configurations below this value (normals
     * not spanning 3D space) are considered degenerate.
     */
    private static final double MIN_RECIPROCAL_CONDITION_NUMBER = 1e-10;

    /**
     * Relative tolerance with respect to the best residual to consider that a hypothesis is as good as the best one.
     */
    private static final double HYPOTHESIS_RELATIVE_TOLERANCE = 1e-6;

    /**
     * Absolute tolerance (on normalized residuals) to consider that a hypothesis is as good as the best one.
     */
    private static final double HYPOTHESIS_ABSOLUTE_TOLERANCE = 1e-9;

    /**
     * 3D input planes.
     */
    private List<Plane> inputPlanes;

    /**
     * 3D output planes.
     */
    private List<Plane> outputPlanes;

    /**
     * Listener to be notified of events such as when estimation starts or ends.
     */
    private PlaneCorrespondenceEuclideanTransformation3DEstimatorListener listener;

    /**
     * Indicates if this estimator is locked because an estimation is being computed.
     */
    private boolean locked;

    /**
     * Constructor.
     */
    public PlaneCorrespondenceEuclideanTransformation3DEstimator() {
    }

    /**
     * Constructor.
     *
     * @param inputPlanes  3D input planes.
     * @param outputPlanes 3D output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     */
    public PlaneCorrespondenceEuclideanTransformation3DEstimator(
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation starts or ends.
     */
    public PlaneCorrespondenceEuclideanTransformation3DEstimator(
            final PlaneCorrespondenceEuclideanTransformation3DEstimatorListener listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param listener     listener to be notified of events such as when estimation starts or ends.
     * @param inputPlanes  3D input planes.
     * @param outputPlanes 3D output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     */
    public PlaneCorrespondenceEuclideanTransformation3DEstimator(
            final PlaneCorrespondenceEuclideanTransformation3DEstimatorListener listener,
            final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        this.listener = listener;
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Returns list of input planes to be used to estimate a Euclidean 3D transformation.
     * Each plane in the list of input planes must be matched with the corresponding plane in the list of output
     * planes located at the same position. Hence, both lists must have the same size, and their size must be
     * greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @return list of input planes.
     */
    public List<Plane> getInputPlanes() {
        return inputPlanes;
    }

    /**
     * Returns list of output planes to be used to estimate a Euclidean 3D transformation.
     * Each plane in the list of output planes must be matched with the corresponding plane in the list of input
     * planes located at the same position. Hence, both lists must have the same size, and their size must be
     * greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @return list of output planes.
     */
    public List<Plane> getOutputPlanes() {
        return outputPlanes;
    }

    /**
     * Sets lists of planes to be used to estimate a Euclidean 3D transformation.
     * Planes in the lists located at the same position are considered to be matched. Hence, both lists must have
     * the same size, and their size must be greater or equal than {@link #MINIMUM_SIZE}.
     *
     * @param inputPlanes  list of input planes.
     * @param outputPlanes list of output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     * @throws LockedException          if estimator is locked because a computation is already in progress.
     */
    public void setPlanes(final List<Plane> inputPlanes, final List<Plane> outputPlanes) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPlanes(inputPlanes, outputPlanes);
    }

    /**
     * Returns reference to listener to be notified of events such as when estimation starts or ends.
     *
     * @return listener to be notified of events.
     */
    public PlaneCorrespondenceEuclideanTransformation3DEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts or ends.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final PlaneCorrespondenceEuclideanTransformation3DEstimatorListener listener)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Indicates whether listener has been provided and is available for retrieval.
     *
     * @return true if available, false otherwise.
     */
    public boolean isListenerAvailable() {
        return listener != null;
    }

    /**
     * Indicates if this instance is locked because estimation is being computed.
     *
     * @return true if locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Indicates if estimator is ready to start the Euclidean 3D transformation estimation.
     * This is true when input data (i.e. lists of matched planes) are provided and a minimum of
     * {@link #MINIMUM_SIZE} planes are available.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return inputPlanes != null && outputPlanes != null && inputPlanes.size() == outputPlanes.size()
                && inputPlanes.size() >= MINIMUM_SIZE;
    }

    /**
     * Estimates a Euclidean 3D transformation using the list of matched input and output 3D planes.
     * A minimum of 3 matched planes is required. If more planes are provided an LMSE (Least Mean Squared Error)
     * solution will be found.
     *
     * @return estimated Euclidean 3D transformation.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPlanesException raised if transformation cannot be estimated for some reason (plane
     *                                   configuration degeneracy, such as normals not spanning 3D space, or
     *                                   numerical instabilities).
     */
    public EuclideanTransformation3D estimate() throws LockedException, NotReadyException,
            CoincidentPlanesException {
        final var result = new EuclideanTransformation3D();
        estimate(result);
        return result;
    }

    /**
     * Estimates a Euclidean 3D transformation using the list of matched input and output 3D planes.
     * A minimum of 3 matched planes is required. If more planes are provided an LMSE (Least Mean Squared Error)
     * solution will be found.
     *
     * @param result instance where result will be stored.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPlanesException raised if transformation cannot be estimated for some reason (plane
     *                                   configuration degeneracy, such as normals not spanning 3D space, or
     *                                   numerical instabilities).
     */
    public void estimate(final EuclideanTransformation3D result) throws LockedException, NotReadyException,
            CoincidentPlanesException {
        run(result, null);
    }

    /**
     * Estimates the best Euclidean 3D transformation and every other sign hypothesis whose residual is within
     * tolerance of the best one (e.g. because of the symmetric ambiguity of a box corner). The best hypothesis
     * is the first element of the returned list.
     *
     * @return non-empty list of equally plausible transformations.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPlanesException if plane configuration is degenerate.
     */
    List<EuclideanTransformation3D> estimateHypotheses() throws LockedException, NotReadyException,
            CoincidentPlanesException {
        final var hypotheses = new ArrayList<EuclideanTransformation3D>();
        run(new EuclideanTransformation3D(), hypotheses);
        return hypotheses;
    }

    /**
     * Runs the estimation notifying the listener and handling the locked state.
     *
     * @param result     instance where best result will be stored.
     * @param hypotheses list where all hypotheses within tolerance of the best one will be stored (best first), or
     *                   null if not needed.
     * @throws LockedException           if estimator is locked.
     * @throws NotReadyException         if not enough data has been provided.
     * @throws CoincidentPlanesException if plane configuration is degenerate.
     */
    private void run(final EuclideanTransformation3D result, final List<EuclideanTransformation3D> hypotheses)
            throws LockedException, NotReadyException, CoincidentPlanesException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        try {
            locked = true;

            if (listener != null) {
                listener.onEstimateStart(this);
            }

            internalEstimate(result, hypotheses);

            if (listener != null) {
                listener.onEstimateEnd(this);
            }

        } catch (final AlgebraException | InvalidRotationMatrixException e) {
            throw new CoincidentPlanesException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Estimates the Euclidean transformation from the current lists of planes.
     * Provided planes are not modified: their parameters are read and normalized into local copies.
     *
     * @param result     instance where result will be stored.
     * @param hypotheses list where all hypotheses within tolerance of the best one will be stored, or null.
     * @throws AlgebraException               if a numerical decomposition fails.
     * @throws InvalidRotationMatrixException if estimated rotation is not valid.
     * @throws CoincidentPlanesException      if plane configuration is degenerate.
     */
    private void internalEstimate(final EuclideanTransformation3D result,
                                  final List<EuclideanTransformation3D> hypotheses) throws AlgebraException,
            InvalidRotationMatrixException, CoincidentPlanesException {
        final var n = inputPlanes.size();

        final var inNormals = new Matrix(n, NORMAL_LENGTH);
        final var inDistances = new double[n];
        PlaneEstimationHelper.normalizePlanes(inputPlanes, inNormals, inDistances);

        final var outNormals = new Matrix(n, NORMAL_LENGTH);
        final var outDistances = new double[n];
        PlaneEstimationHelper.normalizePlanes(outputPlanes, outNormals, outDistances);

        // root-mean-square of all offsets, used to make the translation residual unitless
        var sqrSum = 0.0;
        for (var k = 0; k < n; k++) {
            sqrSum += inDistances[k] * inDistances[k] + outDistances[k] * outDistances[k];
        }
        var distanceScale = Math.sqrt(sqrSum / (2.0 * n));
        if (distanceScale == 0.0) {
            // all planes pass through the origin in both sets
            distanceScale = 1.0;
        }

        // Each oriented correspondence gives sign*d' - d = -n·(R^T*t), so the system matrix [-n] does not depend
        // on the rotation, and its unknowns are u = R^T*t
        final var a = new Matrix(n, NORMAL_LENGTH);
        for (var k = 0; k < n; k++) {
            for (var c = 0; c < NORMAL_LENGTH; c++) {
                a.setElementAt(k, c, -inNormals.getElementAt(k, c));
            }
        }

        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();
        if (decomposer.getReciprocalConditionNumber() < MIN_RECIPROCAL_CONDITION_NUMBER) {
            // normals do not span 3D space
            throw new CoincidentPlanesException();
        }

        final var reference = PlaneEstimationHelper.findLeastParallelNormal(inNormals);

        final var signs = new double[n];
        final var b = new double[n];
        final var rotated = new double[NORMAL_LENGTH];
        final var pairM = new Matrix(NORMAL_LENGTH, NORMAL_LENGTH);
        final var m = new Matrix(NORMAL_LENGTH, NORMAL_LENGTH);

        final var rotations = new ArrayList<Matrix>();
        final var translations = new ArrayList<double[]>();
        final var residuals = new ArrayList<Double>();
        var bestIndex = -1;
        var bestResidual = Double.MAX_VALUE;

        for (final var sign0 : PlaneEstimationHelper.SIGNS) {
            for (final var signRef : PlaneEstimationHelper.SIGNS) {
                final var rotation = PlaneEstimationHelper.orientationHypothesis(inNormals, outNormals, reference,
                        sign0, signRef, signs, rotated, pairM, m);

                for (var k = 0; k < n; k++) {
                    b[k] = signs[k] * outDistances[k] - inDistances[k];
                }
                final var u = new double[NORMAL_LENGTH];
                decomposer.solve(b, u);

                final var residual = computeResidual(rotation, inNormals, outNormals, signs, a, b, u,
                        distanceScale);
                if (!Double.isFinite(residual)) {
                    continue;
                }

                // t = R * (R^T*t)
                final var translation = new double[NORMAL_LENGTH];
                for (var i = 0; i < NORMAL_LENGTH; i++) {
                    var value = 0.0;
                    for (var j = 0; j < NORMAL_LENGTH; j++) {
                        value += rotation.getElementAt(i, j) * u[j];
                    }
                    translation[i] = value;
                }

                rotations.add(rotation);
                translations.add(translation);
                residuals.add(residual);
                if (residual < bestResidual) {
                    bestResidual = residual;
                    bestIndex = residuals.size() - 1;
                }
            }
        }

        if (bestIndex < 0) {
            throw new CoincidentPlanesException();
        }

        result.setRotation(new MatrixRotation3D(rotations.get(bestIndex)));
        result.setTranslation(translations.get(bestIndex));

        if (hypotheses != null) {
            hypotheses.add(result);
            final var limit = bestResidual * (1.0 + HYPOTHESIS_RELATIVE_TOLERANCE) + HYPOTHESIS_ABSOLUTE_TOLERANCE;
            for (var i = 0; i < residuals.size(); i++) {
                if (i != bestIndex && residuals.get(i) <= limit) {
                    final var transformation = new EuclideanTransformation3D();
                    transformation.setRotation(new MatrixRotation3D(rotations.get(i)));
                    transformation.setTranslation(translations.get(i));
                    hypotheses.add(transformation);
                }
            }
        }
    }

    /**
     * Computes the residual of a hypothesis as the sum of the squared differences between oriented output normals
     * and rotated input normals, plus the sum of squared residuals of the linear system for the translation,
     * normalized by the root-mean-square of offsets so that both terms are unitless.
     *
     * @param rotation      estimated rotation.
     * @param inNormals     matrix of input unit normals, one per row.
     * @param outNormals    matrix of output unit normals, one per row.
     * @param signs         signs of output planes.
     * @param a             matrix of linear system for the translation.
     * @param b             oriented output offsets minus input offsets.
     * @param u             solution of linear system.
     * @param distanceScale root-mean-square of offsets.
     * @return residual of the hypothesis.
     */
    private static double computeResidual(
            final Matrix rotation, final Matrix inNormals, final Matrix outNormals, final double[] signs,
            final Matrix a, final double[] b, final double[] u, final double distanceScale) {
        final var rotated = new double[NORMAL_LENGTH];
        var normalResidual = 0.0;
        var distanceResidual = 0.0;
        for (var k = 0; k < signs.length; k++) {
            PlaneEstimationHelper.rotate(rotation, inNormals, k, rotated);
            for (var i = 0; i < NORMAL_LENGTH; i++) {
                final var diff = signs[k] * outNormals.getElementAt(k, i) - rotated[i];
                normalResidual += diff * diff;
            }

            var value = -b[k];
            for (var j = 0; j < NORMAL_LENGTH; j++) {
                value += a.getElementAt(k, j) * u[j];
            }
            distanceResidual += value * value;
        }
        return normalResidual + distanceResidual / (distanceScale * distanceScale);
    }

    /**
     * Internal method to set lists of planes to be used to estimate a Euclidean 3D transformation.
     * This method does not check whether estimator is locked or not.
     *
     * @param inputPlanes  list of input planes.
     * @param outputPlanes list of output planes.
     * @throws IllegalArgumentException if provided lists of planes don't have the same size or their size is
     *                                  smaller than {@link #MINIMUM_SIZE}.
     */
    private void internalSetPlanes(final List<Plane> inputPlanes, final List<Plane> outputPlanes) {
        if (inputPlanes.size() < MINIMUM_SIZE) {
            throw new IllegalArgumentException();
        }
        if (inputPlanes.size() != outputPlanes.size()) {
            throw new IllegalArgumentException();
        }
        this.inputPlanes = inputPlanes;
        this.outputPlanes = outputPlanes;
    }
}
