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
import com.irurueta.geometry.Point;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;

import java.util.function.Supplier;

/**
 * Solves the lateration problem.
 * This is a formulation for a nonlinear least squares optimizer.
 * This class is base on the implementation found at:
 * <a href="https://github.com/lemmingapex/trilateration">https://github.com/lemmingapex/trilateration</a>
 *
 * @param <P> a {@link Point} type.
 */
@SuppressWarnings("Duplicates")
public abstract class LaterationSolver<P extends Point<?>> {

    /**
     * Minimum allowed distance for a given circle or sphere.
     */
    public static final double EPSILON = 1e-7;

    /**
     * Known positions of static nodes.
     */
    protected P[] positions;

    /**
     * Euclidean distances from static nodes to mobile node.
     */
    protected double[] distances;

    /**
     * Listener to be notified of events raised by this instance.
     */
    protected LaterationSolverListener<P> listener;

    /**
     * Estimated inhomogeneous position coordinates.
     */
    protected double[] estimatedPositionCoordinates;

    /**
     * Indicates if this instance is locked because lateration is being solved.
     */
    protected boolean locked;

    /**
     * Constructor.
     */
    protected LaterationSolver() {
    }

    /**
     * Constructor.
     * Sets known positions and Euclidean distances.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (3 for 2D points or 4 for 3D points).
     */
    protected LaterationSolver(final P[] positions, final double[] distances) {
        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events raised by this instance.
     */
    protected LaterationSolver(final LaterationSolverListener<P> listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     * Sets known positions and Euclidean distances.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @param listener  listener to be notified of events raised by this instance.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (3 for 2D points or 4 for 3D points).
     */
    protected LaterationSolver(
            final P[] positions, final double[] distances, final LaterationSolverListener<P> listener) {
        this(positions, distances);
        this.listener = listener;
    }

    /**
     * Gets listener to be notified of events raised by this instance.
     *
     * @return listener to be notified of events raised by this instance.
     */
    public LaterationSolverListener<P> getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events raised by this instance.
     *
     * @param listener listener to be notified of events raised by this instance.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    public void setListener(final LaterationSolverListener<P> listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Gets known positions of static nodes.
     *
     * @return known positions of static nodes.
     */
    public P[] getPositions() {
        return positions;
    }

    /**
     * Gets euclidean distances from static nodes to mobile node.
     *
     * @return euclidean distances from static nodes to mobile node.
     */
    public double[] getDistances() {
        return distances;
    }

    /**
     * Indicates whether solver is ready to find a solution.
     *
     * @return true if solver is ready, false otherwise.
     */
    public boolean isReady() {
        return positions != null && distances != null && positions.length >= getMinRequiredPositionsAndDistances();
    }

    /**
     * Returns boolean indicating if solver is locked because estimation is under
     * progress.
     *
     * @return true if solver is locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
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
    public void setPositionsAndDistances(
            final P[] positions, final double[] distances) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Gets estimated inhomogeneous position coordinates.
     *
     * @return estimated inhomogeneous position coordinates.
     */
    public double[] getEstimatedPositionCoordinates() {
        return estimatedPositionCoordinates;
    }

    /**
     * Gets estimated position and stores result into provided instance.
     *
     * @param estimatedPosition instance where estimated position will be stored.
     */
    public void getEstimatedPosition(final P estimatedPosition) {
        if (estimatedPositionCoordinates != null) {
            for (var i = 0; i < estimatedPositionCoordinates.length; i++) {
                estimatedPosition.setInhomogeneousCoordinate(i, estimatedPositionCoordinates[i]);
            }
        }
    }

    /**
     * Gets estimated position.
     *
     * @return estimated position.
     */
    public abstract P getEstimatedPosition();

    /**
     * Gets number of dimensions of provided points.
     *
     * @return number of dimensions of provided points.
     */
    public abstract int getNumberOfDimensions();

    /**
     * Solves the lateration problem.
     *
     * @throws LaterationException if lateration fails.
     * @throws NotReadyException   is solver is not ready.
     * @throws LockedException     if instance is busy solving the lateration problem.
     */
    public abstract void solve() throws LaterationException, NotReadyException, LockedException;

    /**
     * Gets lateration solver type.
     *
     * @return lateration solver type.
     */
    public abstract LaterationSolverType getType();

    /**
     * Minimum required number of positions and distances.
     * This value will depend on actual implementation and whether we are solving a 2D or 3D problem.
     *
     * @return minimum required number of positions and distances.
     */
    public abstract int getMinRequiredPositionsAndDistances();

    /**
     * Internally sets known positions and Euclidean distances.
     * If any distance value is zero or negative, it will be fixed assuming an EPSILON value.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (2 points).
     */
    protected void internalSetPositionsAndDistances(final P[] positions, final double[] distances) {
        LaterationConversions.checkAndFixDistances(
                positions, distances, getMinRequiredPositionsAndDistances(), EPSILON);

        this.positions = positions;
        this.distances = distances;
    }

    /**
     * Builds a new position containing the estimated coordinates.
     *
     * @param factory creates an empty position.
     * @return estimated position, or null if it has not been estimated yet.
     */
    P buildEstimatedPosition(final Supplier<P> factory) {
        if (estimatedPositionCoordinates == null) {
            return null;
        }

        final var position = factory.get();
        getEstimatedPosition(position);
        return position;
    }

    /**
     * Solves a linear lateration problem, locking this instance and notifying the listener while it is in progress.
     *
     * @param system builds and solves the linear system of equations.
     * @throws LaterationException if lateration fails.
     * @throws NotReadyException   if solver is not ready.
     * @throws LockedException     if instance is busy solving the lateration problem.
     */
    void solveLinear(final LinearSystem system) throws LaterationException, NotReadyException, LockedException {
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

            system.solve();

            if (listener != null) {
                listener.onSolveEnd(this);
            }
        } catch (final AlgebraException e) {
            throw new LaterationException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Base builder of lateration solvers.
     * Builder methods only store the provided values, and {@link #build()} creates a new solver and calls its setters
     * in a fixed order, so the order of the calls to the builder is irrelevant. Settings which are not provided keep
     * their default values.
     *
     * @param <P> a {@link Point} type.
     * @param <S> type of the solver to be built.
     * @param <B> type of the builder.
     */
    public abstract static class Builder<P extends Point<?>, S extends LaterationSolver<P>,
            B extends Builder<P, S, B>> {

        /**
         * Sets known positions and distances, or null if not provided.
         */
        private BuilderSetting<S> samples;

        /**
         * Sets the listener, or null if not provided.
         */
        private BuilderSetting<S> listener;

        /**
         * Constructor.
         */
        Builder() {
        }

        /**
         * Sets known positions and Euclidean distances.
         * The last call setting positions and distances wins.
         *
         * @param positions known positions of static nodes.
         * @param distances euclidean distances from static nodes to mobile node.
         * @return this builder.
         */
        public B positionsAndDistances(final P[] positions, final double[] distances) {
            return samples(solver -> solver.setPositionsAndDistances(positions, distances));
        }

        /**
         * Sets listener to be notified of events raised by the built solver.
         *
         * @param listener listener to be notified of events.
         * @return this builder.
         */
        public B listener(final LaterationSolverListener<P> listener) {
            this.listener = solver -> solver.setListener(listener);
            return self();
        }

        /**
         * Builds a new solver with the settings provided to this builder.
         *
         * @return a new solver.
         * @throws IllegalArgumentException if any of the provided settings is rejected by the solver: positions and
         *                                  distances (or circles or spheres) which are null, have different lengths
         *                                  or are fewer than required. Non-linear solvers also reject standard
         *                                  deviations which are null, have a different length or are provided without
         *                                  positions, circles or spheres.
         */
        public S build() {
            final var solver = create();
            try {
                applyInputs(solver);
                if (listener != null) {
                    listener.applyTo(solver);
                }
            } catch (final LockedException e) {
                // never happens
            }
            return solver;
        }

        /**
         * Gets this builder.
         *
         * @return this builder.
         */
        abstract B self();

        /**
         * Creates a solver with default settings.
         *
         * @return a new solver.
         */
        abstract S create();

        /**
         * Stores the call which sets the samples of the solver.
         *
         * @param setting call setting positions and distances, circles or spheres.
         * @return this builder.
         */
        B samples(final BuilderSetting<S> setting) {
            samples = setting;
            return self();
        }

        /**
         * Sets on the solver all the provided settings but the listener.
         *
         * @param solver solver being built.
         * @throws LockedException if solver is locked, which cannot happen on a new instance.
         */
        void applyInputs(final S solver) throws LockedException {
            if (samples != null) {
                samples.applyTo(solver);
            }
        }
    }

    /**
     * Linear system of equations of a lateration problem.
     */
    @FunctionalInterface
    interface LinearSystem {

        /**
         * Builds and solves the linear system of equations, keeping the estimated position.
         *
         * @throws AlgebraException    if a numerical error happens.
         * @throws LaterationException if the system cannot be solved.
         */
        void solve() throws AlgebraException, LaterationException;
    }
}
