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

import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Sphere;
import com.irurueta.navigation.LockedException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.List;

/**
 * This is an abstract class to robustly solve the lateration problem by
 * finding the best pairs of 3D positions and distances among the provided
 * ones.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class RobustLateration3DSolver extends RobustLaterationSolver<Point3D> {

    /**
     * Inhomogeneous linear lateration solver internally used by a robust algorithm.
     */
    protected InhomogeneousLinearLeastSquaresLateration3DSolver inhomogeneousLinearSolver;

    /**
     * Homogeneous linear lateration solver internally used by a robust algorithm.
     */
    protected HomogeneousLinearLeastSquaresLateration3DSolver homogeneousLinearSolver;

    /**
     * Non-linear lateration solver internally used to refine solution
     * found by robust algorithm.
     */
    protected NonLinearLeastSquaresLateration3DSolver nonLinearSolver;

    /**
     * Positions for linear inner solver used during robust estimation.
     */
    protected Point3D[] innerPositions;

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
    protected RobustLateration3DSolver() {
        init();
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected RobustLateration3DSolver(final RobustLaterationSolverListener<Point3D> listener) {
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
     *                                  don't have the same length or their length is smaller than required (4 points).
     */
    protected RobustLateration3DSolver(final Point3D[] positions, final double[] distances) {
        super(positions, distances);
        init();
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node to be
     *                  estimated.
     * @param listener  listener to be notified of events such as when estimation starts,
     *                  ends or its progress significantly changes.
     * @throws IllegalArgumentException if either positions or distances are null,
     *                                  don't have the same length or their length is smaller than required (4 points).
     */
    protected RobustLateration3DSolver(final Point3D[] positions, final double[] distances,
                                       final RobustLaterationSolverListener<Point3D> listener) {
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
        return Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;
    }

    /**
     * Minimum required number of positions and distances.
     * At least 3 positions will be required.
     *
     * @return minimum required number of positions and distances.
     */
    @Override
    public int getMinRequiredPositionsAndDistances() {
        return Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH + 1;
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

        innerPositions = new Point3D[preliminarySubsetSize];
        innerDistances = new double[preliminarySubsetSize];
        innerDistanceStandardDeviations = new double[preliminarySubsetSize];
    }

    /**
     * Gets spheres defined by provided positions and distances.
     *
     * @return spheres defined by provided positions and distances.
     */
    public Sphere[] getSpheres() {
        if (positions == null) {
            return null;
        }

        return LaterationConversions.toSpheres(positions, distances);
    }

    /**
     * Sets spheres defining positions and Euclidean distances.
     *
     * @param spheres spheres defining positions and distances.
     * @throws IllegalArgumentException if sphere is null or length of array of spheres
     *                                  is less than 4.
     * @throws LockedException          if instance is busy solving the lateration problem.
     */
    public void setSpheres(final Sphere[] spheres) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetSpheres(spheres);
    }

    /**
     * Sets spheres defining positions and Euclidean distances along with the standard
     * deviations of provided spheres radii.
     *
     * @param spheres                  spheres defining positions and distances.
     * @param radiusStandardDeviations standard deviations of spheres radii.
     * @throws IllegalArgumentException if spheres is null, length of arrays is less than
     *                                  4 or don't have the same length.
     * @throws LockedException          if instance is busy solving the lateration problem.
     */
    public void setSpheresAndStandardDeviations(
            final Sphere[] spheres, final double[] radiusStandardDeviations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetSpheresAndStandardDeviations(spheres, radiusStandardDeviations);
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
     * Creates a robust 3D lateration solver.
     *
     * @param method robust estimator method.
     * @return a new robust 3D lateration solver.
     */
    public static RobustLateration3DSolver create(final RobustEstimatorMethod method) {
        return switch (method) {
            case RANSAC -> new RANSACRobustLateration3DSolver();
            case LMEDS -> new LMedSRobustLateration3DSolver();
            case MSAC -> new MSACRobustLateration3DSolver();
            case PROSAC -> new PROSACRobustLateration3DSolver();
            default -> new PROMedSRobustLateration3DSolver();
        };
    }

    /**
     * Creates a robust 3D lateration solver using default robust method.
     *
     * @return a new robust 3D lateration solver.
     */
    public static RobustLateration3DSolver create() {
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
    protected Point3D attemptRefine(final Point3D position) {
        return refine(position, nonLinearSolver, Point3D[]::new);
    }

    /**
     * Solves a preliminary solution for a subset of samples picked by a robust estimator.
     *
     * @param samplesIndices indices of samples picked by the robust estimator.
     * @param solutions      list where estimated preliminary solution will be stored.
     */
    protected void solvePreliminarySolutions(final int[] samplesIndices, final List<Point3D> solutions) {
        solvePreliminarySolutions(samplesIndices, solutions,
                useHomogeneousLinearSolver ? homogeneousLinearSolver : inhomogeneousLinearSolver, nonLinearSolver,
                innerPositions, innerDistances, innerDistanceStandardDeviations);
    }

    /**
     * Internally sets spheres defining positions and Euclidean distances.
     *
     * @param spheres spheres defining positions and distances.
     * @throws IllegalArgumentException if spheres is null or length of array of spheres
     *                                  is less than {@link #getMinRequiredPositionsAndDistances()}
     */
    private void internalSetSpheres(final Sphere[] spheres) {
        LaterationConversions.checkShapes(spheres, getMinRequiredPositionsAndDistances());

        final var positions = LaterationConversions.centers(spheres);
        final var distances = LaterationConversions.radii(spheres);

        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Internally sets spheres defining positions and Euclidean distances along
     * with the standard deviations of provided spheres radii.
     *
     * @param spheres                  spheres defining positions and distances.
     * @param radiusStandardDeviations standard deviations of spheres radii.
     * @throws IllegalArgumentException if spheres is null, length of arrays is less than
     *                                  4 or don't have the same length.
     */
    private void internalSetSpheresAndStandardDeviations(
            final Sphere[] spheres, final double[] radiusStandardDeviations) {
        LaterationConversions.checkShapesAndStandardDeviations(
                spheres, radiusStandardDeviations, getMinRequiredPositionsAndDistances());

        final var positions = LaterationConversions.centers(spheres);
        final var distances = LaterationConversions.radii(spheres);

        internalSetPositionsDistancesAndStandardDeviations(positions, distances, radiusStandardDeviations);
    }

    /**
     * Setup inner positions and distances.
     */
    private void init() {
        final int points = getMinRequiredPositionsAndDistances();
        preliminarySubsetSize = points;
        innerPositions = new Point3D[points];
        innerDistances = new double[points];
        innerDistanceStandardDeviations = new double[points];

        inhomogeneousLinearSolver = new InhomogeneousLinearLeastSquaresLateration3DSolver();
        homogeneousLinearSolver = new HomogeneousLinearLeastSquaresLateration3DSolver();
        nonLinearSolver = new NonLinearLeastSquaresLateration3DSolver();
    }

    /**
     * Builder of {@link RobustLateration3DSolver}.
     */
    public static final class Builder extends
            RobustLaterationSolver.Builder<Point3D, RobustLateration3DSolver, Builder> {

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
         * Sets spheres defining positions and Euclidean distances.
         * The last call setting spheres or positions and distances wins.
         *
         * @param spheres spheres defining positions and distances.
         * @return this builder.
         */
        public Builder spheres(final Sphere[] spheres) {
            return samples(
                    solver -> solver.setSpheres(spheres),
                    deviations -> solver -> solver.setSpheresAndStandardDeviations(spheres, deviations));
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
        RobustLateration3DSolver create() {
            return RobustLateration3DSolver.create(method);
        }
    }

    /**
     * Listener shared by the 3D robust estimators, adding the computation of preliminary solutions and residuals.
     */
    abstract class RobustListener3D extends RobustListener {

        /**
         * Computes preliminary solutions for a subset of samples.
         *
         * @param samplesIndices indices of the samples in the subset.
         * @param solutions      list where solutions are added.
         */
        public void estimatePreliminarSolutions(final int[] samplesIndices, final List<Point3D> solutions) {
            solvePreliminarySolutions(samplesIndices, solutions);
        }

        /**
         * Computes the residual of a sample for an estimated position.
         *
         * @param currentEstimation estimated position.
         * @param i                 index of the sample.
         * @return residual.
         */
        public double computeResidual(final Point3D currentEstimation, final int i) {
            return Math.abs(currentEstimation.distanceTo(positions[i]) - distances[i]);
        }
    }
}
