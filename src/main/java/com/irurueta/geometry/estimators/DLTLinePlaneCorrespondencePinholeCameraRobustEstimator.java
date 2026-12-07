/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Plane;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;

/**
 * Base abstract class for algorithms to robustly find the best pinhole camera
 * for collections of matched planes and lines using DLT algorithm.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 * <p>
 * Robust estimators of this hierarchy search for the best model among minimal samples picking the one with
 * the most support. Subclasses implement RANSAC (Fischler and Bolles, Random sample consensus, Communications
 * of the ACM 24(6), 1981), MSAC (Torr and Zisserman, MLESAC, Computer Vision and Image Understanding 78(1),
 * 2000), PROSAC (Chum and Matas, Matching with PROSAC, CVPR 2005), LMedS (least median of squares) and
 * PROMedS, by delegating to the robust estimators of irurueta-numerical. The mathematical details are
 * explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/estimators.html">Estimators</a>
 * (see also the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-fischler-bolles">bib-fischler-bolles</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-torr-zisserman-mlesac">bib-torr-zisserman-mlesac</a>
 * and
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-chum-matas-prosac">bib-chum-matas-prosac</a>).
 */
public abstract class DLTLinePlaneCorrespondencePinholeCameraRobustEstimator
        extends LinePlaneCorrespondencePinholeCameraRobustEstimator {

    /**
     * Constructor.
     */
    protected DLTLinePlaneCorrespondencePinholeCameraRobustEstimator() {
        super();
    }

    /**
     * Constructor with lists of matched planes and 2D lines to estimate a
     * pinhole camera.
     * Points and lines in the lists located at the same position are considered
     * to be matched. Hence, both lists must have the same size, and their size
     * must be greater or equal than MIN_NUMBER_OF_LINE_PLANE_CORRESPONDENCES
     * (4 matches).
     *
     * @param planes list of planes used to estimate a pinhole camera.
     * @param lines  list of corresponding projected 2D lines used to estimate
     *               a pinhole camera.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size or their size is smaller than required minimum size (4 matches).
     */
    protected DLTLinePlaneCorrespondencePinholeCameraRobustEstimator(
            final List<Plane> planes, final List<Line2D> lines) {
        super(planes, lines);
    }

    /**
     * Constructor with listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected DLTLinePlaneCorrespondencePinholeCameraRobustEstimator(
            final PinholeCameraRobustEstimatorListener listener) {
        super(listener);
    }

    /**
     * Constructor with listener and lists of matched planes and 2D lines to
     * estimate a pinhole camera.
     * Points and lines in the lists located at the same position are considered
     * to be matched. Hence, both lists must have the same size, and their size
     * must be greater or equal than MIN_NUMBER_OF_LINE_PLANE_CORRESPONDENCES
     * (4 matches).
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param planes   list of planes used to estimate a pinhole camera.
     * @param lines    list of corresponding projected 2D lines used to estimate
     *                 a pinhole camera.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size or their size is smaller than required minimum size (4 matches).
     */
    protected DLTLinePlaneCorrespondencePinholeCameraRobustEstimator(
            final PinholeCameraRobustEstimatorListener listener, final List<Plane> planes, final List<Line2D> lines) {
        super(listener, planes, lines);
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided robust estimator method.
     *
     * @param method method of a robust estimator algorithm to estimate the best
     *               pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator();
            case MSAC -> new MSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator();
            case PROSAC -> new PROSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator();
            case PROMEDS -> new PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator();
            default -> new RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator();
        };
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided planes and lines and provided robust
     * estimator method.
     *
     * @param planes list of 3D planes to estimate a pinhole camera.
     * @param lines  list of corresponding projected 2D lines used to estimate a
     *               pinhole camera.
     * @param method method of a robust estimator algorithm to estimate the best
     *               pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided lists of planes and lines
     *                                  don't have the same size or their size is smaller than required minimum
     *                                  size (4 correspondences).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final List<Plane> planes, final List<Line2D> lines, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(planes, lines);
            case MSAC -> new MSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(planes, lines);
            case PROSAC -> new PROSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(planes, lines);
            case PROMEDS -> new PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(planes, lines);
            default -> new RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(planes, lines);
        };
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided listener and robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final PinholeCameraRobustEstimatorListener listener, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener);
            case MSAC -> new MSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener);
            case PROSAC -> new PROSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener);
            case PROMEDS -> new PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener);
            default -> new RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener);
        };
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided listener, planes and lines, and robust
     * estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param planes   list of 3D planes to estimate a pinhole camera.
     * @param lines    list of corresponding projected 2D lines used to estimate a
     *                 pinhole camera.
     * @param method   method of a robust estimator algorithm to estimate the best
     *                 pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided lists of planes and lines
     *                                  don't have the same size or their size is smaller than required minimum
     *                                  size (4 correspondences).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final PinholeCameraRobustEstimatorListener listener, final List<Plane> planes, final List<Line2D> lines,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines);
            case MSAC -> new MSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines);
            case PROSAC -> new PROSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines);
            case PROMEDS -> new PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines);
            default -> new RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines);
        };
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided quality scores and robust estimator
     * method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes/lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than required minimum size (4 samples).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator();
            case MSAC -> new MSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator();
            case PROSAC -> new PROSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(qualityScores);
            case PROMEDS -> new PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(qualityScores);
            default -> new RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator();
        };
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided planes and lines, quality scores and
     * provided robust estimator method.
     *
     * @param planes        list of 3D planes to estimate a pinhole camera.
     * @param lines         list of corresponding projected 2D lines used to estimate a
     *                      pinhole camera.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes/lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided lists of planes and lines or
     *                                  quality scores don't have the same size of their size is smaller than
     *                                  required minimum size ($ correspondences).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final List<Plane> planes, final List<Line2D> lines, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(planes, lines);
            case MSAC -> new MSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(planes, lines);
            case PROSAC -> new PROSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(
                    planes, lines, qualityScores);
            case PROMEDS -> new PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(
                    planes, lines, qualityScores);
            default -> new RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(planes, lines);
        };
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/list
     * correspondences and using provided listener, quality scores and robust
     * estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes/lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided quality scores don't have
     *                                  the required minimum size (4 samples).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final PinholeCameraRobustEstimatorListener listener, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener);
            case MSAC -> new MSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener);
            case PROSAC -> new PROSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, qualityScores);
            case PROMEDS -> new PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, qualityScores);
            default -> new RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener);
        };
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided listener, planes and lines, and robust
     * estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param planes        list of 3D planes to estimate a pinhole camera.
     * @param lines         list of corresponding projected 2D lines used to estimate
     *                      a pinhole camera.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes/lines.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided lists of planes and lines or
     *                                  quality scores don't have the same size or their size is smaller than
     *                                  required minimum size (4 correspondences).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final PinholeCameraRobustEstimatorListener listener, final List<Plane> planes, final List<Line2D> lines,
            final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case LMEDS -> new LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines);
            case MSAC -> new MSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines);
            case PROSAC -> new PROSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines,
                    qualityScores);
            case PROMEDS -> new PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines,
                    qualityScores);
            default -> new RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator(listener, planes, lines);
        };
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using default robust estimator method.
     *
     * @return an instance of a pinhole camera robust estimator.
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided planes and lines and default robust
     * estimator method.
     *
     * @param planes list of 3D planes to estimate a pinhole camera.
     * @param lines  list of corresponding projected 2D lines used to estimate
     *               a pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided lists of planes and lines
     *                                  don't have the same size or their size is smaller than required minimum
     *                                  size (4 correspondences).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final List<Plane> planes, final List<Line2D> lines) {
        return create(planes, lines, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided listener and default estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @return an instance of a pinhole camera robust estimator.
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final PinholeCameraRobustEstimatorListener listener) {
        return create(listener, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided listener, planes and lines, and
     * default robust estimator method.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @param planes   list of 3D planes to estimate a pinhole camera.
     * @param lines    list of corresponding projected 2D lines used to estimate a
     *                 pinhole camera.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided lists of planes and lines
     *                                  don't have the same size or their size is smaller than required minimum
     *                                  size (4 correspondences).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final PinholeCameraRobustEstimatorListener listener, final List<Plane> planes, final List<Line2D> lines) {
        return create(listener, planes, lines, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided quality scores and default robust
     * estimator method.
     *
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes/lines.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than required minimum size (4 samples).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(final double[] qualityScores) {
        return create(qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided planes and lines, quality scores and
     * default robust estimator method.
     *
     * @param planes        list of 3D planes to estimate a pinhole camera.
     * @param lines         list of corresponding projected 2D lines used to estimate
     *                      a pinhole camera.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes/lines.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided lists of planes and lines or
     *                                  quality scores don't have the same size or their size is smaller than
     *                                  required minimum size (4 correspondences).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final List<Plane> planes, final List<Line2D> lines, final double[] qualityScores) {
        return create(planes, lines, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided listener, quality scores and default
     * robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes/lines.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided quality scores don't have
     *                                  the required minimum size (4 samples).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final PinholeCameraRobustEstimatorListener listener, final double[] qualityScores) {
        return create(listener, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a pinhole camera robust estimator based on plane/line
     * correspondences and using provided listener, planes and lines, and
     * default robust estimator method.
     *
     * @param listener      listener to be notified of events such as when estimation
     *                      starts, ends or its progress significantly changes.
     * @param planes        list of 3D planes to estimate a pinhole camera.
     * @param lines         list of corresponding projected 2D lines used to estimate
     *                      a pinhole camera.
     * @param qualityScores quality scores corresponding to each pair of matched
     *                      planes/lines.
     * @return an instance of a pinhole camera robust estimator.
     * @throws IllegalArgumentException if provided lists of planes and lines or
     *                                  quality scores don't have the same size or their size is smaller than
     *                                  required minimum size (4 correspondences).
     */
    public static DLTLinePlaneCorrespondencePinholeCameraRobustEstimator create(
            final PinholeCameraRobustEstimatorListener listener, final List<Plane> planes, final List<Line2D> lines,
            final double[] qualityScores) {
        return create(listener, planes, lines, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Listener shared by all the robust estimator implementations (RANSAC, LMedS, MSAC, PROSAC and PROMedS).
     * Implementations only need to override the thresholds and quality scores they require.
     */
    class RobustListener implements PROMedSRobustEstimatorListener<PinholeCamera>,
            MSACRobustEstimatorListener<PinholeCamera> {

        /**
         * 3D planes for a subset of samples.
         */
        private final List<Plane> subsetPlanes = new ArrayList<>();

        /**
         * 2D lines for a subset of samples.
         */
        private final List<Line2D> subsetLines = new ArrayList<>();

        /**
         * Non robust estimator used to estimate solutions for subsets of samples.
         */
        private final DLTLinePlaneCorrespondencePinholeCameraEstimator nonRobustEstimator;

        /**
         * Constructor.
         *
         * @param nonRobustEstimator non robust estimator used to estimate solutions for subsets of samples.
         */
        RobustListener(final DLTLinePlaneCorrespondencePinholeCameraEstimator nonRobustEstimator) {
            this.nonRobustEstimator = nonRobustEstimator;
        }

        @Override
        public int getTotalSamples() {
            return planes.size();
        }

        @Override
        public int getSubsetSize() {
            return LinePlaneCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_LINE_PLANE_CORRESPONDENCES;
        }

        @Override
        public void estimatePreliminarSolutions(final int[] samplesIndices, final List<PinholeCamera> solutions) {
            subsetPlanes.clear();
            subsetPlanes.add(planes.get(samplesIndices[0]));
            subsetPlanes.add(planes.get(samplesIndices[1]));
            subsetPlanes.add(planes.get(samplesIndices[2]));
            subsetPlanes.add(planes.get(samplesIndices[3]));

            subsetLines.clear();
            subsetLines.add(lines.get(samplesIndices[0]));
            subsetLines.add(lines.get(samplesIndices[1]));
            subsetLines.add(lines.get(samplesIndices[2]));
            subsetLines.add(lines.get(samplesIndices[3]));

            try {
                nonRobustEstimator.setLists(subsetPlanes, subsetLines);

                final var cam = nonRobustEstimator.estimate();
                solutions.add(cam);
            } catch (final GeometryEstimatorException | RuntimeException ignore) {
                // if lines/planes configuration is degenerate, no solution is added
            }
        }

        @Override
        public double computeResidual(final PinholeCamera currentEstimation, final int i) {
            final var inputLine = lines.get(i);
            final var inputPlane = planes.get(i);

            return singleBackprojectionResidual(currentEstimation, inputLine, inputPlane);
        }

        @Override
        public boolean isReady() {
            return DLTLinePlaneCorrespondencePinholeCameraRobustEstimator.this.isReady();
        }

        @Override
        public void onEstimateStart(final RobustEstimator<PinholeCamera> estimator) {
            if (listener != null) {
                listener.onEstimateStart(
                        DLTLinePlaneCorrespondencePinholeCameraRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateEnd(final RobustEstimator<PinholeCamera> estimator) {
            if (listener != null) {
                listener.onEstimateEnd(DLTLinePlaneCorrespondencePinholeCameraRobustEstimator.this);
            }
        }

        @Override
        public void onEstimateNextIteration(final RobustEstimator<PinholeCamera> estimator, final int iteration) {
            if (listener != null) {
                listener.onEstimateNextIteration(
                        DLTLinePlaneCorrespondencePinholeCameraRobustEstimator.this, iteration);
            }
        }

        @Override
        public void onEstimateProgressChange(final RobustEstimator<PinholeCamera> estimator, final float progress) {
            if (listener != null) {
                listener.onEstimateProgressChange(
                        DLTLinePlaneCorrespondencePinholeCameraRobustEstimator.this, progress);
            }
        }

        @Override
        public double getThreshold() {
            return 0.0;
        }

        @Override
        public double[] getQualityScores() {
            return null;
        }
    }
}
