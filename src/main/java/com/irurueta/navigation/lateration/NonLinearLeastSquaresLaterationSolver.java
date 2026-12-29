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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.Point;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;

import java.util.Arrays;
import java.util.function.Function;

/**
 * Solves a Trilateration problem with an instance of the least squares optimizer.
 * By solving the lateration problem linearly, this class is able to estimate
 * the covariance of estimated position.
 * To achieve better results, it is usually better to provide an initial coarse
 * solution.
 * This class is base on the implementation found at:
 * <a href="https://github.com/lemmingapex/trilateration">https://github.com/lemmingapex/trilateration</a>
 *
 * @param <P> a {@link Point} type.
 */
public abstract class NonLinearLeastSquaresLaterationSolver<P extends Point<?>> extends LaterationSolver<P> {

    /**
     * Default standard deviation assumed for provided distances when none is
     * explicitly provided.
     */
    public static final double DEFAULT_DISTANCE_STANDARD_DEVIATION = 1.0e-3;

    /**
     * Levenberg-Marquardt  fitter to find a non-linear solution.
     */
    private final LevenbergMarquardtMultiDimensionFitter fitter = new LevenbergMarquardtMultiDimensionFitter();

    /**
     * Estimated covariance matrix for estimated position.
     */
    private Matrix covariance;

    /**
     * Estimated chi square value.
     */
    private double chiSq;

    /**
     * Initial position to start lateration solving.
     * If not defined, centroid of provided position points will be used.
     */
    private P initialPosition;

    /**
     * Standard deviations of provided distances.
     */
    private double[] distanceStandardDeviations;

    /**
     * Constructor.
     */
    protected NonLinearLeastSquaresLaterationSolver() {
        super();
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required 2 points.
     */
    protected NonLinearLeastSquaresLaterationSolver(final P[] positions, final double[] distances) {
        super();
        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events raised by this instance.
     */
    protected NonLinearLeastSquaresLaterationSolver(final LaterationSolverListener<P> listener) {
        super(listener);
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @param listener  listener to be notified of events raised by this instance.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required 2 points.
     */
    protected NonLinearLeastSquaresLaterationSolver(
            final P[] positions, final double[] distances, final LaterationSolverListener<P> listener) {
        super(listener);
        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Sets known positions and Euclidean distances.
     * If any distance value is zero or negative, it will be fixed assuming an EPSILON value.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (2 points).
     * @throws LockedException          if instance is busy solving the lateration problem.
     */
    @Override
    public void setPositionsAndDistances(final P[] positions, final double[] distances) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Sets known positions, Euclidean distances and the respective standard deviations of
     * measured distances.
     * If any distance value is zero or negative, it will be fixed assuming an EPSILON value.
     *
     * @param positions                  known positions of static nodes.
     * @param distances                  euclidean distances from static nodes to mobile node.
     * @param distanceStandardDeviations standard deviations of provided measured distances.
     * @throws IllegalArgumentException if either positions, distances or standard deviations
     *                                  are null, don't have the same length of their length is smaller than required
     *                                  (2 points).
     * @throws LockedException          if instance is busy solving the trilateration problem.
     */
    public void setPositionsDistancesAndStandardDeviations(
            final P[] positions, final double[] distances, final double[] distanceStandardDeviations)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPositionsDistancesAndStandardDeviations(positions, distances, distanceStandardDeviations);
    }

    /**
     * Gets standard deviations of provided distances.
     *
     * @return standard deviations of provided distances.
     */
    public double[] getDistanceStandardDeviations() {
        return distanceStandardDeviations;
    }

    /**
     * Gets estimated covariance matrix for estimated position.
     *
     * @return estimated covariance matrix for estimated position.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Gets estimated chi square value.
     * This is the sum of the squared residuals of the squared distances, each divided by its distance standard
     * deviation, evaluated at the estimated position. It is not divided by the degrees of freedom (number of
     * positions minus number of dimensions); divide it by that amount to obtain the reduced chi square.
     *
     * @return estimated chi square value.
     */
    public double getChiSq() {
        return chiSq;
    }

    /**
     * Gets initial position to start lateration solving.
     * If not defined, centroid of provided position points will be used to start lateration.
     *
     * @return initial position to start lateration.
     */
    public P getInitialPosition() {
        return initialPosition;
    }

    /**
     * Sets initial position to start lateration solving.
     * If not defined, centroid of provided position points will be used to start lateration.
     *
     * @param initialPosition initial position to start lateration.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    public void setInitialPosition(final P initialPosition) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.initialPosition = initialPosition;
    }

    /**
     * Solves the lateration problem.
     *
     * @throws LaterationException if lateration fails.
     * @throws NotReadyException   is solver is not ready.
     * @throws LockedException     if instance is busy solving the lateration problem.
     */
    @Override
    public void solve() throws LaterationException, NotReadyException, LockedException {
        if (!isReady()) {
            throw new NotReadyException();
        }
        if (isLocked()) {
            throw new LockedException();
        }

        try {
            locked = true;

            if (listener != null) {
                listener.onSolveStart(this);
            }

            setupFitter();

            fitter.fit();

            // estimated position
            estimatedPositionCoordinates = fitter.getA();
            covariance = fitter.getCovar();
            chiSq = fitter.getChisq();

            if (listener != null) {
                listener.onSolveEnd(this);
            }
        } catch (final NumericalException e) {
            throw new LaterationException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Gets lateration solver type.
     *
     * @return lateration solver type.
     */
    @Override
    public LaterationSolverType getType() {
        return LaterationSolverType.NON_LINEAR_TRILATERATION_SOLVER;
    }

    /**
     * Internally sets known positions and Euclidean distances.
     * If any distance value is zero or negative, it will be fixed assuming an EPSILON value.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (2 points).
     */
    @Override
    protected void internalSetPositionsAndDistances(final P[] positions, final double[] distances) {
        super.internalSetPositionsAndDistances(positions, distances);

        // initialize distances standard deviations to default values
        distanceStandardDeviations = new double[distances.length];
        Arrays.fill(distanceStandardDeviations, DEFAULT_DISTANCE_STANDARD_DEVIATION);
    }

    /**
     * Internally sets known positions, Euclidean distances and the respective standard deviations of
     * measured distances.
     * If any distance value is zero or negative, it will be fixed assuming an EPSILON value.
     *
     * @param positions                  known positions of static nodes.
     * @param distances                  euclidean distances from static nodes to mobile node.
     * @param distanceStandardDeviations standard deviations of provided measured distances.
     * @throws IllegalArgumentException if either positions, distances or standard deviations
     *                                  are null, don't have the same length of their length is smaller than required
     *                                  (2 points).
     */
    protected void internalSetPositionsDistancesAndStandardDeviations(
            final P[] positions, final double[] distances, final double[] distanceStandardDeviations) {
        if (distanceStandardDeviations == null || distances == null) {
            throw new IllegalArgumentException();
        }
        if (distances.length != distanceStandardDeviations.length) {
            throw new IllegalArgumentException();
        }

        super.internalSetPositionsAndDistances(positions, distances);
        this.distanceStandardDeviations = distanceStandardDeviations;
    }

    /**
     * Setups fitter to solve lateration problem.
     *
     * @throws FittingException if Levenberg-Marquardt fitting fails.
     */
    private void setupFitter() throws FittingException {
        fitter.setFunctionEvaluator(new LevenbergMarquardtMultiDimensionFunctionEvaluator() {
            @Override
            public int getNumberOfDimensions() {
                return NonLinearLeastSquaresLaterationSolver.this.getNumberOfDimensions();
            }

            @Override
            public double[] createInitialParametersArray() {
                final var dims = getNumberOfDimensions();
                final var initial = new double[dims];

                if (initialPosition == null) {
                    // use centroid of positions as initial value
                    final var numSamples = positions.length;

                    for (var i = 0; i < dims; i++) {
                        initial[i] = 0.0;
                        for (final var position : positions) {
                            initial[i] += position.getInhomogeneousCoordinate(i) / numSamples;
                        }
                    }
                } else {
                    // use provided initial position
                    for (var i = 0; i < dims; i++) {
                        initial[i] = initialPosition.getInhomogeneousCoordinate(i);
                    }
                }

                return initial;
            }

            @Override
            public double evaluate(final int i, final double[] point, final double[] params,
                                   final double[] derivatives) {
                // we want to estimate the position contained as inhomogeneous coordinates in params array.
                // the function evaluates the distance to provided point respect to current parameter
                // (estimated position)
                // sqrDist = (x - px)^2 + (y - py)^2
                // grad = [2*(x - px), 2*(y - py)]
                final var dims = getNumberOfDimensions();
                var result = 0.0;
                for (var j = 0; j < dims; j++) {
                    final var param = params[j];
                    final var diff = param - point[j];
                    result += diff * diff;
                    derivatives[j] = 2.0 * diff;
                }

                return result;
            }
        });

        final var dims = getNumberOfDimensions();
        try {
            final var x = new Matrix(positions.length, dims);
            final var y = new double[positions.length];
            for (var i = 0; i < positions.length; i++) {
                for (var j = 0; j < dims; j++) {
                    x.setElementAt(i, j, positions[i].getInhomogeneousCoordinate(j));
                }

                final var dist = distances[i];
                y[i] = dist * dist;
            }

            fitter.setInputData(x, y, distanceStandardDeviations);
        } catch (final AlgebraException ignore) {
            // never happens
        }
    }

    /**
     * Base builder of non-linear lateration solvers.
     * Standard deviations of distances are set on the solver together with the positions and distances (or the circles
     * or spheres), so they cannot be provided without them.
     *
     * @param <P> a {@link Point} type.
     * @param <S> type of the solver to be built.
     * @param <B> type of the builder.
     */
    public abstract static class Builder<P extends Point<?>, S extends NonLinearLeastSquaresLaterationSolver<P>,
            B extends Builder<P, S, B>> extends LaterationSolver.Builder<P, S, B> {

        /**
         * Creates the call which sets the samples of the solver along with standard deviations, or null if no samples
         * have been provided.
         */
        private Function<double[], BuilderSetting<S>> samplesWithStandardDeviations;

        /**
         * Standard deviations of distances.
         */
        private double[] standardDeviations;

        /**
         * Indicates whether standard deviations have been provided, even if they are null.
         */
        private boolean standardDeviationsGiven;

        /**
         * Sets the initial position, or null if not provided.
         */
        private BuilderSetting<S> initialPositionSetting;

        /**
         * Constructor.
         */
        Builder() {
        }

        /**
         * Sets positions and distances.
         * The last call setting samples wins.
         *
         * @param positions positions.
         * @param distances distances.
         * @return this builder.
         */
        @Override
        public B positionsAndDistances(final P[] positions, final double[] distances) {
            return samples(
                    solver -> solver.setPositionsAndDistances(positions, distances),
                    deviations -> solver -> solver.setPositionsDistancesAndStandardDeviations(
                            positions, distances, deviations));
        }

        /**
         * Sets standard deviations of the measured distances (or of the radii of circles or spheres).
         * If not provided, {@link NonLinearLeastSquaresLaterationSolver#DEFAULT_DISTANCE_STANDARD_DEVIATION} is used.
         *
         * @param distanceStandardDeviations standard deviations of measured distances.
         * @return this builder.
         */
        public B distanceStandardDeviations(final double[] distanceStandardDeviations) {
            standardDeviations = distanceStandardDeviations;
            standardDeviationsGiven = true;
            return self();
        }

        /**
         * Sets initial position to start lateration solving.
         *
         * @param initialPosition initial position.
         * @return this builder.
         */
        public B initialPosition(final P initialPosition) {
            initialPositionSetting = solver -> solver.setInitialPosition(initialPosition);
            return self();
        }

        /**
         * Stores the calls which set the samples of the solver, without and with standard deviations.
         *
         * @param setting                       call setting samples without standard deviations.
         * @param settingWithStandardDeviations creates the call setting samples with the provided standard deviations.
         * @return this builder.
         */
        B samples(
                final BuilderSetting<S> setting,
                final Function<double[], BuilderSetting<S>> settingWithStandardDeviations) {
            samplesWithStandardDeviations = settingWithStandardDeviations;
            return samples(setting);
        }

        /**
         * Applies samples, standard deviations and initial position to the solver being built.
         *
         * @param solver solver being built.
         * @throws LockedException if solver is locked, which cannot happen on a new instance.
         * @throws IllegalArgumentException if provided values are invalid, or standard deviations are provided without
         *                                   positions and distances.
         */
        @Override
        void applyInputs(final S solver) throws LockedException {
            if (!standardDeviationsGiven) {
                super.applyInputs(solver);
            } else if (samplesWithStandardDeviations != null) {
                samplesWithStandardDeviations.apply(standardDeviations).applyTo(solver);
            } else {
                throw new IllegalArgumentException("Standard deviations require positions and distances");
            }

            if (initialPositionSetting != null) {
                initialPositionSetting.applyTo(solver);
            }
        }
    }
}
