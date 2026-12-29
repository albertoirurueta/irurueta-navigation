/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.lateration;

import com.irurueta.geometry.Circle;
import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.LockedException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.List;

/**
 * This is an abstract class to robustly solve the lateration problem by
 * finding the best pairs of 2D positions and distances among the provided
 * ones.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class RobustLateration2DSolver extends RobustLaterationSolver<Point2D> {

    /**
     * Linear lateration solver internally used by a robust algorithm.
     */
    protected InhomogeneousLinearLeastSquaresLateration2DSolver inhomogeneousLinearSolver;

    /**
     * Homogeneous linear lateration solver internally used by a robust algorithm.
     */
    protected HomogeneousLinearLeastSquaresLateration2DSolver homogeneousLinearSolver;

    /**
     * Non-linear lateration solver internally used to refine solution
     * found by robust algorithm.
     */
    protected NonLinearLeastSquaresLateration2DSolver nonLinearSolver;

    /**
     * Positions for linear inner solver used during robust estimation.
     */
    protected Point2D[] innerPositions;

    /**
     * Distances for linear inner solver used during robust estimation.
     */
    protected double[] innerDistances;

    /**
     * Standard deviations for non-linear inner solver used during robust estimation.
     */
    protected double[] innerDistanceStandardDeviations;

    /**
     * Constructor.
     */
    protected RobustLateration2DSolver() {
        init();
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected RobustLateration2DSolver(final RobustLaterationSolverListener<Point2D> listener) {
        super(listener);
        init();
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node to be
     *                  estimated.
     * @throws IllegalArgumentException if either positions or distances are null,
     *                                  don't have the same length or their length is smaller than required (3 points).
     */
    protected RobustLateration2DSolver(final Point2D[] positions, final double[] distances) {
        super(positions, distances);
        init();
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @param listener  listener to be notified of events such as when estimation starts,
     *                  ends or its progress significantly changes.
     * @throws IllegalArgumentException if either positions or distances are null,
     *                                  don't have the same length or their length is smaller than required (3 points).
     */
    protected RobustLateration2DSolver(final Point2D[] positions, final double[] distances,
                                       final RobustLaterationSolverListener<Point2D> listener) {
        super(positions, distances, listener);
        init();
    }

    /**
     * Gets number of dimensions of provided points.
     *
     * @return always returns 2 dimensions.
     */
    @Override
    public int getNumberOfDimensions() {
        return Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH;
    }

    /**
     * Minimum required number of positions and distances.
     * At least 3 positions will be required.
     *
     * @return minimum required number of positions and distances.
     */
    @Override
    public int getMinRequiredPositionsAndDistances() {
        return Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH + 1;
    }

    /**
     * Sets size of subsets to be checked during robust estimation.
     * This has to be at least {@link #getMinRequiredPositionsAndDistances()}.
     *
     * @param preliminarySubsetSize size of subsets to be checked during robust estimation.
     * @throws LockedException          if instance is busy solving the lateration problem.
     * @throws IllegalArgumentException if provided value is less than {@link #getMinRequiredPositionsAndDistances()}.
     */
    @Override
    public void setPreliminarySubsetSize(final int preliminarySubsetSize) throws LockedException {
        super.setPreliminarySubsetSize(preliminarySubsetSize);

        innerPositions = new Point2D[preliminarySubsetSize];
        innerDistances = new double[preliminarySubsetSize];
        innerDistanceStandardDeviations = new double[preliminarySubsetSize];
    }

    /**
     * Gets circles defined by provided positions and distances.
     *
     * @return circles defined by provided positions and distances.
     */
    public Circle[] getCircles() {
        if (positions == null) {
            return null;
        }

        return LaterationConversions.toCircles(positions, distances);
    }

    /**
     * Sets circles defining positions and euclidean distances.
     *
     * @param circles circles defining positions and distances.
     * @throws IllegalArgumentException if circles is null or length of array of circles
     *                                  is less than 3.
     * @throws LockedException          if instance is busy solving the lateration problem.
     */
    public void setCircles(final Circle[] circles) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetCircles(circles);
    }

    /**
     * Sets circles defining positions and Euclidean distances along with the standard
     * deviations of provided circles radii.
     *
     * @param circles                  circles defining positions and distances.
     * @param radiusStandardDeviations standard deviations of circles radii.
     * @throws IllegalArgumentException if circles is null, length of arrays is less than
     *                                  3 or don't have the same length.
     * @throws LockedException          if instance is busy solving the lateration problem.
     */
    public void setCirclesAndStandardDeviations(
            final Circle[] circles, final double[] radiusStandardDeviations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetCirclesAndStandardDeviations(circles, radiusStandardDeviations);
    }

    /**
     * Creates a builder of a solver using the provided robust method.
     * The same builder is used for all robust methods: settings which are not supported by the method are ignored.
     *
     * @param method robust method of the solver to be built.
     * @return a new builder.
     */
    public static Builder builder(final RobustEstimatorMethod method) {
        return new Builder(method);
    }

    /**
     * Creates a robust 2D lateration solver.
     *
     * @param method robust estimator method.
     * @return a new robust 2D lateration solver.
     */
    public static RobustLateration2DSolver create(final RobustEstimatorMethod method) {
        return switch (method) {
            case RANSAC -> new RANSACRobustLateration2DSolver();
            case LMEDS -> new LMedSRobustLateration2DSolver();
            case MSAC -> new MSACRobustLateration2DSolver();
            case PROSAC -> new PROSACRobustLateration2DSolver();
            default -> new PROMedSRobustLateration2DSolver();
        };
    }

    /**
     * Creates a robust 2D lateration solver using default robust method.
     *
     * @return a new robust 2D lateration solver.
     */
    public static RobustLateration2DSolver create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Attempts to refine estimated position if refinement is requested.
     * This method returns a refined solution or provided input if refinement is not
     * requested or has failed.
     * If refinement is enabled, and it is requested to keep covariance, this method
     * will also keep covariance of refined position.
     *
     * @param position position estimated by a robust estimator without refinement.
     * @return solution after refinement (if requested) or provided non-refined
     * estimated position if not requested or refinement failed.
     */
    protected Point2D attemptRefine(final Point2D position) {
        return refine(position, nonLinearSolver, Point2D[]::new);
    }

    /**
     * Solves a preliminary solution for a subset of samples picked by a robust estimator.
     *
     * @param samplesIndices indices of samples picked by the robust estimator.
     * @param solutions      list where estimated preliminary solution will be stored.
     */
    protected void solvePreliminarySolutions(final int[] samplesIndices, final List<Point2D> solutions) {
        solvePreliminarySolutions(samplesIndices, solutions,
                useHomogeneousLinearSolver ? homogeneousLinearSolver : inhomogeneousLinearSolver, nonLinearSolver,
                innerPositions, innerDistances, innerDistanceStandardDeviations);
    }

    /**
     * Internally sets circles defining positions and Euclidean distances.
     *
     * @param circles circles defining positions and distances.
     * @throws IllegalArgumentException if circles is null or length of array of circles
     *                                  is less than {@link #getMinRequiredPositionsAndDistances}.
     */
    private void internalSetCircles(final Circle[] circles) {
        LaterationConversions.checkShapes(circles, getMinRequiredPositionsAndDistances());

        final var positions = LaterationConversions.centers(circles);
        final var distances = LaterationConversions.radii(circles);

        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Internally sets circles defining positions and Euclidean distances along with the standard
     * deviations of provided circles radii.
     *
     * @param circles                  circles defining positions and distances.
     * @param radiusStandardDeviations standard deviations of circles radii.
     * @throws IllegalArgumentException if circles is null, length of arrays is less than
     *                                  3 or don't have the same length.
     */
    private void internalSetCirclesAndStandardDeviations(
            final Circle[] circles, final double[] radiusStandardDeviations) {
        LaterationConversions.checkShapesAndStandardDeviations(
                circles, radiusStandardDeviations, getMinRequiredPositionsAndDistances());

        final var positions = LaterationConversions.centers(circles);
        final var distances = LaterationConversions.radii(circles);

        internalSetPositionsDistancesAndStandardDeviations(positions, distances, radiusStandardDeviations);
    }

    /**
     * Setup inner positions and distances.
     */
    private void init() {
        final var points = getMinRequiredPositionsAndDistances();
        preliminarySubsetSize = points;
        innerPositions = new Point2D[points];
        innerDistances = new double[points];
        innerDistanceStandardDeviations = new double[points];

        inhomogeneousLinearSolver = new InhomogeneousLinearLeastSquaresLateration2DSolver();
        homogeneousLinearSolver = new HomogeneousLinearLeastSquaresLateration2DSolver();
        nonLinearSolver = new NonLinearLeastSquaresLateration2DSolver();
    }

    /**
     * Builder of {@link RobustLateration2DSolver}.
     */
    public static final class Builder extends
            RobustLaterationSolver.Builder<Point2D, RobustLateration2DSolver, Builder> {

        /**
         * Robust method of the solvers to be built.
         */
        private final RobustEstimatorMethod method;

        /**
         * Constructor.
         *
         * @param method robust method of the solvers to be built.
         */
        private Builder(final RobustEstimatorMethod method) {
            this.method = method;
        }

        /**
         * Sets circles defining positions and Euclidean distances.
         * The last call setting circles or positions and distances wins.
         *
         * @param circles circles defining positions and distances.
         * @return this builder.
         */
        public Builder circles(final Circle[] circles) {
            return samples(
                    solver -> solver.setCircles(circles),
                    deviations -> solver -> solver.setCirclesAndStandardDeviations(circles, deviations));
        }

        /**
         * Gets this builder.
         *
         * @return this builder.
         */
        @Override
        Builder self() {
            return this;
        }

        /**
         * Creates a solver with default settings.
         *
         * @return a new solver.
         */
        @Override
        RobustLateration2DSolver create() {
            return RobustLateration2DSolver.create(method);
        }
    }

    /**
     * Listener shared by the 2D robust estimators, adding the computation of preliminary solutions and residuals.
     */
    abstract class RobustListener2D extends RobustListener {

        /**
         * Computes preliminary solutions for a subset of samples.
         *
         * @param samplesIndices indices of the samples in the subset.
         * @param solutions      list where solutions are added.
         */
        public void estimatePreliminarSolutions(final int[] samplesIndices, final List<Point2D> solutions) {
            solvePreliminarySolutions(samplesIndices, solutions);
        }

        /**
         * Computes the residual of a sample for an estimated position.
         *
         * @param currentEstimation estimated position.
         * @param i                 index of the sample.
         * @return residual.
         */
        public double computeResidual(final Point2D currentEstimation, final int i) {
            return Math.abs(currentEstimation.distanceTo(positions[i]) - distances[i]);
        }
    }
}
