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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.Point;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NavigationException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;
import java.util.function.IntFunction;
import java.util.function.UnaryOperator;

/**
 * This is an abstract class to robustly solve the lateration problem by finding the best
 * pairs of positions and distances among the provided ones.
 * Implementations of this class should be able to detect and discard outliers in order to find
 * the best solution.
 *
 * @param <P> a {@link Point} type.
 */
public abstract class RobustLaterationSolver<P extends Point<?>> {

    /**
     * Indicates that by default an homogeneous linear solver is used either to estimate preliminary
     * solutions or an initial solution for preliminary solutions that will be later refined.
     */
    public static final boolean DEFAULT_USE_HOMOGENEOUS_LINEAR_SOLVER = false;

    /**
     * Indicates that by default preliminary solutions are refined.
     */
    public static final boolean DEFAULT_REFINE_PRELIMINARY_SOLUTIONS = true;

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * Indicates that result is refined by default using a non-linear lateration solver
     * (which uses Levenberg-Marquardt fitter).
     */
    public static final boolean DEFAULT_REFINE_RESULT = true;

    /**
     * Indicates that covariance is kept by default after refining result.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE = true;

    /**
     * Default amount of progress variation before notifying a change in estimation progress.
     * By default, this is set to 5%.
     */
    public static final float DEFAULT_PROGRESS_DELTA = 0.05f;

    /**
     * Minimum allowed value for progress delta.
     */
    public static final float MIN_PROGRESS_DELTA = 0.0f;

    /**
     * Maximum allowed value for progress delta.
     */
    public static final float MAX_PROGRESS_DELTA = 1.0f;

    /**
     * Constant defining default confidence of the estimated result, which is
     * 99%. This means that with a probability of 99% estimation will be
     * accurate because chosen sub-samples will be inliers.
     */
    public static final double DEFAULT_CONFIDENCE = 0.99;

    /**
     * Default maximum allowed number of iterations.
     */
    public static final int DEFAULT_MAX_ITERATIONS = 5000;

    /**
     * Minimum allowed confidence value.
     */
    public static final double MIN_CONFIDENCE = 0.0;

    /**
     * Maximum allowed confidence value.
     */
    public static final double MAX_CONFIDENCE = 1.0;

    /**
     * Minimum allowed number of iterations.
     */
    public static final int MIN_ITERATIONS = 1;

    /**
     * Minimum allowed distance for a given circle or sphere.
     */
    public static final double EPSILON = 1e-7;

    /**
     * Indicates that by default a linear solver is used for preliminary solution estimation.
     * The result obtained on each preliminary solution might be later refined.
     */
    private static final boolean DEFAULT_USE_LINEAR_SOLVER = true;

    /**
     * Known positions of static nodes.
     */
    protected P[] positions;

    /**
     * Euclidean distances from static nodes to mobile node.
     */
    protected double[] distances;

    /**
     * Listener to be notified of events such as when solving starts, ends or its
     * progress significantly changes.
     */
    protected RobustLaterationSolverListener<P> listener;

    /**
     * Initial position to use as a starting point to find a new solution.
     * This is optional, but if provided, when no linear solvers are used, this is
     * taken into account. If linear solvers are used, this is ignored.
     */
    protected P initialPosition;

    /**
     * Indicates whether a linear solver is used or not (either homogeneous or inhomogeneous)
     * for preliminary solutions.
     */
    protected boolean useLinearSolver = DEFAULT_USE_LINEAR_SOLVER;

    /**
     * Indicates whether an homogeneous linear solver is used either to estimate preliminary solutions
     * or an initial solution for preliminary solutions that will be later refined.
     */
    protected boolean useHomogeneousLinearSolver = DEFAULT_USE_HOMOGENEOUS_LINEAR_SOLVER;

    /**
     * Indicates whether preliminary solutions must be refined after an initial linear solution is found.
     */
    protected boolean refinePreliminarySolutions = DEFAULT_REFINE_PRELIMINARY_SOLUTIONS;

    /**
     * Estimated position.
     */
    protected P estimatedPosition;

    /**
     * Indicates if this instance is locked because lateration is being solved.
     */
    protected boolean locked;

    /**
     * Amount of progress variation before notifying a progress change during estimation.
     */
    protected float progressDelta = DEFAULT_PROGRESS_DELTA;

    /**
     * Amount of confidence expressed as a value between 0.0 and 1.0 (which is equivalent
     * to 100%). The amount of confidence indicates the probability that the estimated
     * result is correct. Usually this value will be close to 1.0, but not exactly 1.0.
     */
    protected double confidence = DEFAULT_CONFIDENCE;

    /**
     * Maximum allowed number of iterations. When the maximum number of iterations is
     * exceeded, result will not be available, however an approximate result will be
     * available for retrieval.
     */
    protected int maxIterations = DEFAULT_MAX_ITERATIONS;

    /**
     * Data related to inliers found after estimation.
     */
    protected InliersData inliersData;

    /**
     * Indicates whether result must be refined using a non-linear lateration solver over
     * found inliers.
     * If true, inliers will be computed and kept in any implementation regardless of the
     * settings.
     */
    protected boolean refineResult = DEFAULT_REFINE_RESULT;

    /**
     * Indicates whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     */
    protected boolean keepCovariance = DEFAULT_KEEP_COVARIANCE;

    /**
     * Estimated covariance of estimated position.
     * This is only available when result has been refined and covariance is kept.
     */
    protected Matrix covariance;

    /**
     * Standard deviations of provided distances.
     */
    protected double[] distanceStandardDeviations;

    /**
     * Size of subsets to be checked during robust estimation.
     */
    protected int preliminarySubsetSize;

    /**
     * Constructor.
     */
    protected RobustLaterationSolver() {
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected RobustLaterationSolver(final RobustLaterationSolverListener<P> listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (3 for 2D points or 4 for 3D points).
     */
    protected RobustLaterationSolver(final P[] positions, final double[] distances) {
        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @param listener  listener to be notified of events such as when estimation starts, ends or its progress
     *                  significantly changes.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (3 for 2D points or 4 for 3D points).
     */
    protected RobustLaterationSolver(
            final P[] positions, final double[] distances, final RobustLaterationSolverListener<P> listener) {
        internalSetPositionsAndDistances(positions, distances);
        this.listener = listener;
    }

    /**
     * Gets listener to be notified of events raised by this instance.
     *
     * @return listener to be notified of events raised by this instance.
     */
    public RobustLaterationSolverListener<P> getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events raised by this instance.
     *
     * @param listener listener to be notified of events raised by this instance.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    public void setListener(final RobustLaterationSolverListener<P> listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Gets initial position to use as a starting point to find a new solution.
     * This is optional, but if provided, when no linear solvers are used, this is
     * taken into account. If linear solvers are used, this is ignored.
     *
     * @return an initial position.
     */
    public P getInitialPosition() {
        return initialPosition;
    }

    /**
     * Sets initial position to use as a starting point to find a new solution.
     * This is optional, but if provided, when no linear solvers are used, this is
     * taken into account. If linear solvers are used, this is ignored.
     *
     * @param initialPosition an initial position.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    public void setInitialPosition(final P initialPosition) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.initialPosition = initialPosition;
    }

    /**
     * Indicates whether a linear solver is used or not (either homogeneous or inhomogeneous)
     * for preliminary solutions.
     *
     * @return true if a linear solver is used, false otherwise.
     */
    public boolean isLinearSolverUsed() {
        return useLinearSolver;
    }

    /**
     * Specifies whether a linear solver is used or not (either homogeneous or inhomogeneous)
     * for preliminary solutions.
     *
     * @param linearSolverUsed true if a linear solver is used, false otherwise.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    public void setLinearSolverUsed(final boolean linearSolverUsed) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        useLinearSolver = linearSolverUsed;
    }

    /**
     * Indicates whether an homogeneous linear solver is used either to estimate preliminary solutions
     * or an initial solution for preliminary solutions that will be later refined.
     *
     * @return true if homogeneous linear solver is used, false otherwise.
     */
    public boolean isHomogeneousLinearSolverUsed() {
        return useHomogeneousLinearSolver;
    }

    /**
     * Specifies whether an homogeneous linear solver is used either to estimate preliminary solutions
     * or an initial solution for preliminary solutions that will be later refined.
     *
     * @param useHomogeneousLinearSolver true if homogeneous linear solver is used, false
     *                                   otherwise.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    public void setHomogeneousLinearSolverUsed(final boolean useHomogeneousLinearSolver) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.useHomogeneousLinearSolver = useHomogeneousLinearSolver;
    }

    /**
     * Indicates whether preliminary solutions must be refined after an initial linear solution is found.
     * If no initial solution is found using a linear solver, a non-linear solver will be
     * used regardless of this value using an average solution as the initial value to be
     * refined.
     *
     * @return true if preliminary solutions must be refined after an initial linear solution, false
     * otherwise.
     */
    public boolean isPreliminarySolutionRefined() {
        return refinePreliminarySolutions;
    }

    /**
     * Specifies whether preliminary solutions must be refined after an initial linear solution is found.
     * If no initial solution is found using a linear solver, a non-linear solver will be
     * used regardless of this value using an average solution as the initial value to be
     * refined.
     *
     * @param preliminarySolutionRefined true if preliminary solutions must be refined after an
     *                                   initial linear solution, false otherwise.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    public void setPreliminarySolutionRefined(final boolean preliminarySolutionRefined) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        refinePreliminarySolutions = preliminarySolutionRefined;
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
     * Returns amount of progress variation before notifying a progress change during
     * estimation.
     *
     * @return amount of progress variation before notifying a progress change during
     * estimation.
     */
    public float getProgressDelta() {
        return progressDelta;
    }

    /**
     * Sets amount of progress variation before notifying a progress change during
     * estimation.
     *
     * @param progressDelta amount of progress variation before notifying a progress
     *                      change during estimation.
     * @throws IllegalArgumentException if progress delta is less than zero or greater than 1.
     * @throws LockedException          if this solver is locked because an estimation is being computed.
     */
    public void setProgressDelta(final float progressDelta) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (progressDelta < MIN_PROGRESS_DELTA || progressDelta > MAX_PROGRESS_DELTA) {
            throw new IllegalArgumentException();
        }
        this.progressDelta = progressDelta;
    }

    /**
     * Returns amount of confidence expressed as a value between 0.0 and 1.0
     * (which is equivalent to 100%). The amount of confidence indicates the probability
     * that the estimated result is correct. Usually this value will be close to 1.0, but
     * not exactly 1.0.
     *
     * @return amount of confidence as a value between 0.0 and 1.0.
     */
    public double getConfidence() {
        return confidence;
    }

    /**
     * Sets amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%). The amount of confidence indicates the probability that
     * the estimated result is correct. Usually this value will be close to 1.0, but
     * not exactly 1.0.
     *
     * @param confidence confidence to be set as a value between 0.0 and 1.0.
     * @throws IllegalArgumentException if provided value is not between 0.0 and 1.0.
     * @throws LockedException          if solver is locked because an estimation is being computed.
     */
    public void setConfidence(final double confidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (confidence < MIN_CONFIDENCE || confidence > MAX_CONFIDENCE) {
            throw new IllegalArgumentException();
        }
        this.confidence = confidence;
    }

    /**
     * Returns maximum allowed number of iterations. If maximum allowed number of
     * iterations is achieved without converging to a result when calling solve(),
     * a RobustEstimatorException will be raised.
     *
     * @return maximum allowed number of iterations.
     */
    public int getMaxIterations() {
        return maxIterations;
    }

    /**
     * Sets maximum allowed number of iterations. When the maximum number of iterations
     * is exceeded, result will not be available, however an approximate result will be
     * available for retrieval.
     *
     * @param maxIterations maximum allowed number of iterations to be set.
     * @throws IllegalArgumentException if provided value is less than 1.
     * @throws LockedException          if this solver is locked because an estimation is being
     *                                  computed.
     */
    public void setMaxIterations(final int maxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxIterations < MIN_ITERATIONS) {
            throw new IllegalArgumentException();
        }
        this.maxIterations = maxIterations;
    }

    /**
     * Gets data related to inliers found after estimation.
     *
     * @return data related to inliers found after estimation.
     */
    public InliersData getInliersData() {
        return inliersData;
    }

    /**
     * Indicates whether result must be refined using a non-linear solver over found inliers.
     *
     * @return true to refine result, false to simply use result found by robust estimator
     * without further refining.
     */
    public boolean isResultRefined() {
        return refineResult;
    }

    /**
     * Specifies whether result must be refined using a non-linear solver over found inliers.
     *
     * @param refineResult true to refine result, false to simply use result found by robust
     *                     estimator without further refining.
     * @throws LockedException if solver is locked.
     */
    public void setResultRefined(final boolean refineResult) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.refineResult = refineResult;
    }

    /**
     * Indicates whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     *
     * @return true if covariance must be kept after refining result, false otherwise.
     */
    public boolean isCovarianceKept() {
        return keepCovariance;
    }

    /**
     * Specifies whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     *
     * @param keepCovariance true if covariance must be kept after refining result,
     *                       false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setCovarianceKept(final boolean keepCovariance) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.keepCovariance = keepCovariance;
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
     * Gets standard deviations of provided distances.
     * This is used during refinement.
     *
     * @return standard deviations of provided distances.
     */
    public double[] getDistanceStandardDeviations() {
        return distanceStandardDeviations;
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
     * Returns quality scores corresponding to each pair of
     * positions and distances (i.e. sample).
     * The larger the score value the better the quality of the sample.
     * This implementation always returns null.
     * Subclasses using quality scores must implement proper behavior.
     *
     * @return quality scores corresponding to each sample.
     */
    public double[] getQualityScores() {
        return null;
    }

    /**
     * Sets quality scores corresponding to each pair of positions and
     * distances (i.e. sample).
     * The larger the score value the better the quality of the sample.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each pair of
     *                      matched points.
     * @throws IllegalArgumentException if provided quality scores length
     *                                  is smaller than minimum required samples.
     * @throws LockedException          if robust solver is locked because an
     *                                  estimation is already in progress.
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
    }

    /**
     * Gets estimated covariance of estimated position if available.
     * This is only available when result has been refined and covariance
     * is kept.
     *
     * @return estimated covariance or null.
     */
    public Matrix getCovariance() {
        return covariance;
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
     *                                 (2 points).
     * @throws LockedException          if instance is busy solving the lateration problem.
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
     * Gets estimated position.
     *
     * @return estimated position.
     */
    public P getEstimatedPosition() {
        return estimatedPosition;
    }

    /**
     * Gets number of dimensions of provided points.
     *
     * @return number of dimensions of provided points.
     */
    public abstract int getNumberOfDimensions();

    /**
     * Minimum required number of positions and distances.
     * This value will depend on actual implementation and whether we are solving a 2D or 3D problem.
     *
     * @return minimum required number of positions and distances.
     */
    public abstract int getMinRequiredPositionsAndDistances();

    /**
     * Gets size of subsets to be checked during robust estimation.
     * This has to be at least {@link #getMinRequiredPositionsAndDistances()}.
     *
     * @return size of subsets to be checked during robust estimation.
     */
    public int getPreliminarySubsetSize() {
        return preliminarySubsetSize;
    }

    /**
     * Sets size of subsets to be checked during robust estimation.
     * This has to be at least {@link #getMinRequiredPositionsAndDistances()}.
     *
     * @param preliminarySubsetSize size of subsets to be checked during robust estimation.
     * @throws LockedException          if instance is busy solving the lateration problem.
     * @throws IllegalArgumentException if provided value is less than {@link #getMinRequiredPositionsAndDistances()}.
     */
    public void setPreliminarySubsetSize(final int preliminarySubsetSize) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (preliminarySubsetSize < getMinRequiredPositionsAndDistances()) {
            throw new IllegalArgumentException();
        }

        this.preliminarySubsetSize = preliminarySubsetSize;
    }

    /**
     * Solves the lateration problem.
     *
     * @return estimated position.
     * @throws LockedException          if instance is busy solving the lateration problem.
     * @throws NotReadyException        if solver is not ready.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    public abstract P solve() throws LockedException, NotReadyException, RobustEstimatorException;

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation.
     */
    public abstract RobustEstimatorMethod getMethod();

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
     * Internally sets known positions, Euclidean distances and the respective standard
     * deviations of measured distances.
     * If any distance value is zero or negative, it will be fixed assuming an EPSILON value.
     *
     * @param positions                  known positions of static nodes.
     * @param distances                  euclidean distances from static nodes to mobile node.
     * @param distanceStandardDeviations standard deviations of provided measured distances.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (2 points).
     */
    protected void internalSetPositionsDistancesAndStandardDeviations(
            final P[] positions, final double[] distances, final double[] distanceStandardDeviations) {
        if (distanceStandardDeviations == null || distances == null) {
            throw new IllegalArgumentException();
        }
        if (distances.length != distanceStandardDeviations.length) {
            throw new IllegalArgumentException();
        }
        internalSetPositionsAndDistances(positions, distances);
        this.distanceStandardDeviations = distanceStandardDeviations;
    }

    /**
     * Sets threshold to determine inliers. It does nothing: methods supporting it override this setter.
     *
     * @param threshold threshold to determine inliers.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    void setThreshold(final double threshold) throws LockedException {
        // not supported by this method
    }

    /**
     * Sets threshold to stop the estimation. It does nothing: methods supporting it override this setter.
     *
     * @param stopThreshold threshold to stop the estimation.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    void setStopThreshold(final double stopThreshold) throws LockedException {
        // not supported by this method
    }

    /**
     * Sets whether inliers are computed and kept. It does nothing: methods supporting it override this setter.
     *
     * @param computeAndKeepInliers whether inliers are computed and kept.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    void setComputeAndKeepInliersEnabled(final boolean computeAndKeepInliers) throws LockedException {
        // not supported by this method
    }

    /**
     * Sets whether residuals are computed and kept. It does nothing: methods supporting it override this setter.
     *
     * @param computeAndKeepResiduals whether residuals are computed and kept.
     * @throws LockedException if instance is busy solving the lateration problem.
     */
    void setComputeAndKeepResidualsEnabled(final boolean computeAndKeepResiduals) throws LockedException {
        // not supported by this method
    }

    /**
     * Checks that a new estimation can be started.
     *
     * @throws LockedException   if instance is busy solving the lateration problem.
     * @throws NotReadyException if instance is not ready.
     */
    void checkCanSolve() throws LockedException, NotReadyException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }
    }

    /**
     * Runs a robust estimation, locking this instance and notifying the listener while it is in progress.
     *
     * @param innerEstimator robust estimator to be run.
     * @param setup          configures the parameters of the robust estimator that depend on the robust method.
     * @param refiner        refines the solution found by the robust estimator.
     * @return estimated position.
     * @throws LockedException          if robust estimator is busy.
     * @throws NotReadyException        if robust estimator is not ready.
     * @throws RobustEstimatorException if estimation fails for any reason.
     */
    P estimate(final RobustEstimator<P> innerEstimator, final EstimatorSetup setup, final UnaryOperator<P> refiner)
            throws LockedException, NotReadyException, RobustEstimatorException {
        try {
            locked = true;

            if (listener != null) {
                listener.onSolveStart(this);
            }

            inliersData = null;
            setup.apply();
            innerEstimator.setProgressDelta(progressDelta);
            var result = innerEstimator.estimate();
            inliersData = innerEstimator.getInliersData();
            result = refiner.apply(result);

            if (listener != null) {
                listener.onSolveEnd(this);
            }

            return result;
        } catch (final com.irurueta.numerical.LockedException e) {
            throw new LockedException(e);
        } catch (final com.irurueta.numerical.NotReadyException e) {
            throw new NotReadyException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Refines a position estimated by a robust estimator using its inliers, if refinement is requested.
     * If refinement is enabled, and it is requested to keep covariance, this method will also keep covariance of
     * refined position.
     *
     * @param position        position estimated by a robust estimator without refinement.
     * @param nonLinearSolver solver used to refine the position.
     * @param arrayFactory    creates arrays of positions of the required size.
     * @return solution after refinement (if requested) or provided non-refined estimated position if not requested or
     * refinement failed.
     */
    P refine(final P position, final NonLinearLeastSquaresLaterationSolver<P> nonLinearSolver,
             final IntFunction<P[]> arrayFactory) {
        if (refineResult && inliersData != null) {
            final var inliers = inliersData.getInliers();
            final var nSamples = distances.length;
            final var nInliers = inliersData.getNumInliers();
            final var inlierPositions = arrayFactory.apply(nInliers);
            final var inlierDistances = new double[nInliers];
            double[] inlierStandardDeviations = null;
            if (distanceStandardDeviations != null) {
                inlierStandardDeviations = new double[nInliers];
            }
            var pos = 0;
            for (var i = 0; i < nSamples; i++) {
                if (inliers.get(i)) {
                    // sample is inlier
                    inlierPositions[pos] = positions[i];
                    inlierDistances[pos] = distances[i];
                    if (inlierStandardDeviations != null) {
                        inlierStandardDeviations[pos] = distanceStandardDeviations[i];
                    }
                    pos++;
                }
            }

            try {
                nonLinearSolver.setInitialPosition(position);
                if (inlierStandardDeviations != null) {
                    nonLinearSolver.setPositionsDistancesAndStandardDeviations(
                            inlierPositions, inlierDistances, inlierStandardDeviations);
                } else {
                    nonLinearSolver.setPositionsAndDistances(inlierPositions, inlierDistances);
                }
                nonLinearSolver.solve();

                if (keepCovariance) {
                    // keep covariance
                    covariance = nonLinearSolver.getCovariance();
                } else {
                    covariance = null;
                }

                estimatedPosition = nonLinearSolver.getEstimatedPosition();
            } catch (final NavigationException | IllegalArgumentException e) {
                // refinement failed, so we return input value
                covariance = null;
                estimatedPosition = position;
            }
        } else {
            covariance = null;
            estimatedPosition = position;
        }

        return estimatedPosition;
    }

    /**
     * Solves a preliminary solution for a subset of samples picked by a robust estimator.
     *
     * @param samplesIndices                  indices of samples picked by the robust estimator.
     * @param solutions                       list where estimated preliminary solution will be stored.
     * @param linearSolver                    linear solver to be used when linear solutions are enabled.
     * @param nonLinearSolver                 solver used to find or refine non-linear solutions.
     * @param innerPositions                  buffer for the positions of the subset of samples.
     * @param innerDistances                  buffer for the distances of the subset of samples.
     * @param innerDistanceStandardDeviations buffer for the distance standard deviations of the subset of samples.
     */
    void solvePreliminarySolutions(
            final int[] samplesIndices, final List<P> solutions, final LaterationSolver<P> linearSolver,
            final NonLinearLeastSquaresLaterationSolver<P> nonLinearSolver, final P[] innerPositions,
            final double[] innerDistances, final double[] innerDistanceStandardDeviations) {
        try {
            final var length = samplesIndices.length;
            for (var i = 0; i < length; i++) {
                final var index = samplesIndices[i];
                innerPositions[i] = positions[index];
                innerDistances[i] = distances[index];
                innerDistanceStandardDeviations[i] = distanceStandardDeviations != null
                        ? distanceStandardDeviations[index]
                        : NonLinearLeastSquaresLaterationSolver.DEFAULT_DISTANCE_STANDARD_DEVIATION;
            }

            var preliminaryPosition = initialPosition;
            if (useLinearSolver) {
                linearSolver.setPositionsAndDistances(innerPositions, innerDistances);
                linearSolver.solve();
                preliminaryPosition = linearSolver.getEstimatedPosition();
            }

            if (refinePreliminarySolutions || preliminaryPosition == null) {
                nonLinearSolver.setInitialPosition(preliminaryPosition);
                if (distanceStandardDeviations != null) {
                    nonLinearSolver.setPositionsDistancesAndStandardDeviations(
                            innerPositions, innerDistances, innerDistanceStandardDeviations);
                } else {
                    nonLinearSolver.setPositionsAndDistances(innerPositions, innerDistances);
                }
                nonLinearSolver.solve();
                preliminaryPosition = nonLinearSolver.getEstimatedPosition();
            }

            solutions.add(preliminaryPosition);
        } catch (final NavigationException ignore) {
            // if anything fails, no solution is added
        }
    }

    /**
     * Base builder of robust lateration solvers.
     * Builder methods only store the provided values, and {@link #build()} creates a new solver and calls its setters
     * in a fixed order, so the order of the calls to the builder is irrelevant. Settings which are not provided keep
     * their default values, and settings which are not supported by the robust method are ignored.
     *
     * @param <P> a {@link Point} type.
     * @param <S> type of the solver to be built.
     * @param <B> type of the builder.
     */
    public abstract static class Builder<P extends Point<?>, S extends RobustLaterationSolver<P>,
            B extends Builder<P, S, B>> {

        /**
         * Settings other than samples, in the order in which they are set on the solver.
         */
        private final Map<Setting, BuilderSetting<S>> settings = new EnumMap<>(Setting.class);

        /**
         * Sets samples without standard deviations, or null if not provided.
         */
        private BuilderSetting<S> samples;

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
            return samples(
                    solver -> solver.setPositionsAndDistances(positions, distances),
                    deviations -> solver -> solver.setPositionsDistancesAndStandardDeviations(
                            positions, distances, deviations));
        }

        /**
         * Sets standard deviations of the measured distances (or of the radii of circles or spheres).
         * They are set together with the positions and distances, circles or spheres, so they cannot be provided
         * without them.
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
         * Sets quality scores of the samples.
         * Used by PROSAC and PROMedS. The other methods ignore it, without validating it.
         *
         * @param qualityScores quality scores of each sample.
         * @return this builder.
         */
        public B qualityScores(final double[] qualityScores) {
            return setting(Setting.QUALITY_SCORES, solver -> solver.setQualityScores(qualityScores));
        }

        /**
         * Sets initial position to start lateration solving.
         *
         * @param initialPosition initial position.
         * @return this builder.
         */
        public B initialPosition(final P initialPosition) {
            return setting(Setting.INITIAL_POSITION, solver -> solver.setInitialPosition(initialPosition));
        }

        /**
         * Sets whether a linear solver is used to obtain preliminary solutions.
         *
         * @param linearSolverUsed whether a linear solver is used.
         * @return this builder.
         */
        public B linearSolverUsed(final boolean linearSolverUsed) {
            return setting(Setting.LINEAR_SOLVER_USED, solver -> solver.setLinearSolverUsed(linearSolverUsed));
        }

        /**
         * Sets whether the homogeneous linear solver is used.
         *
         * @param useHomogeneousLinearSolver whether the homogeneous linear solver is used.
         * @return this builder.
         */
        public B homogeneousLinearSolverUsed(final boolean useHomogeneousLinearSolver) {
            return setting(
                    Setting.HOMOGENEOUS_LINEAR_SOLVER_USED,
                    solver -> solver.setHomogeneousLinearSolverUsed(useHomogeneousLinearSolver));
        }

        /**
         * Sets whether preliminary solutions are refined.
         *
         * @param preliminarySolutionRefined whether preliminary solutions are refined.
         * @return this builder.
         */
        public B preliminarySolutionRefined(final boolean preliminarySolutionRefined) {
            return setting(
                    Setting.PRELIMINARY_SOLUTION_REFINED,
                    solver -> solver.setPreliminarySolutionRefined(preliminarySolutionRefined));
        }

        /**
         * Sets size of the subsets used to compute preliminary solutions.
         *
         * @param preliminarySubsetSize size of preliminary subsets.
         * @return this builder.
         */
        public B preliminarySubsetSize(final int preliminarySubsetSize) {
            return setting(
                    Setting.PRELIMINARY_SUBSET_SIZE, solver -> solver.setPreliminarySubsetSize(preliminarySubsetSize));
        }

        /**
         * Sets confidence of the estimation.
         *
         * @param confidence confidence of the estimation, between 0.0 and 1.0.
         * @return this builder.
         */
        public B confidence(final double confidence) {
            return setting(Setting.CONFIDENCE, solver -> solver.setConfidence(confidence));
        }

        /**
         * Sets maximum number of iterations.
         *
         * @param maxIterations maximum number of iterations.
         * @return this builder.
         */
        public B maxIterations(final int maxIterations) {
            return setting(Setting.MAX_ITERATIONS, solver -> solver.setMaxIterations(maxIterations));
        }

        /**
         * Sets progress variation required to notify the listener.
         *
         * @param progressDelta progress variation to notify the listener, between 0.0 and 1.0.
         * @return this builder.
         */
        public B progressDelta(final float progressDelta) {
            return setting(Setting.PROGRESS_DELTA, solver -> solver.setProgressDelta(progressDelta));
        }

        /**
         * Sets whether the result is refined using the inliers.
         *
         * @param resultRefined whether the result is refined.
         * @return this builder.
         */
        public B resultRefined(final boolean resultRefined) {
            return setting(Setting.RESULT_REFINED, solver -> solver.setResultRefined(resultRefined));
        }

        /**
         * Sets whether covariance of the refined result is kept.
         *
         * @param covarianceKept whether covariance is kept.
         * @return this builder.
         */
        public B covarianceKept(final boolean covarianceKept) {
            return setting(Setting.COVARIANCE_KEPT, solver -> solver.setCovarianceKept(covarianceKept));
        }

        /**
         * Sets threshold to determine inliers.
         * Used by RANSAC, MSAC and PROSAC. The other methods ignore it, without validating it.
         *
         * @param threshold threshold to determine inliers.
         * @return this builder.
         */
        public B threshold(final double threshold) {
            return setting(Setting.THRESHOLD, solver -> solver.setThreshold(threshold));
        }

        /**
         * Sets threshold to stop the estimation.
         * Used by LMedS and PROMedS. The other methods ignore it, without validating it.
         *
         * @param stopThreshold threshold to stop the estimation.
         * @return this builder.
         */
        public B stopThreshold(final double stopThreshold) {
            return setting(Setting.STOP_THRESHOLD, solver -> solver.setStopThreshold(stopThreshold));
        }

        /**
         * Sets whether inliers are computed and kept.
         * Used by RANSAC and PROSAC. The other methods ignore it, without validating it.
         *
         * @param computeAndKeepInliers whether inliers are computed and kept.
         * @return this builder.
         */
        public B computeAndKeepInliers(final boolean computeAndKeepInliers) {
            return setting(
                    Setting.COMPUTE_AND_KEEP_INLIERS,
                    solver -> solver.setComputeAndKeepInliersEnabled(computeAndKeepInliers));
        }

        /**
         * Sets whether residuals are computed and kept.
         * Used by RANSAC and PROSAC. The other methods ignore it, without validating it.
         *
         * @param computeAndKeepResiduals whether residuals are computed and kept.
         * @return this builder.
         */
        public B computeAndKeepResiduals(final boolean computeAndKeepResiduals) {
            return setting(
                    Setting.COMPUTE_AND_KEEP_RESIDUALS,
                    solver -> solver.setComputeAndKeepResidualsEnabled(computeAndKeepResiduals));
        }

        /**
         * Sets listener to be notified of events raised by the built solver.
         *
         * @param listener listener to be notified of events.
         * @return this builder.
         */
        public B listener(final RobustLaterationSolverListener<P> listener) {
            return setting(Setting.LISTENER, solver -> solver.setListener(listener));
        }

        /**
         * Builds a new solver with the settings provided to this builder.
         *
         * @return a new solver.
         * @throws IllegalArgumentException if any of the provided settings is rejected by the solver: positions and
         *                                  distances (or circles or spheres) which are null, have different lengths
         *                                  or are fewer than required; standard deviations which are null, have a
         *                                  different length or are provided without samples; too few or null quality
         *                                  scores; a preliminary subset size smaller than required; a confidence or
         *                                  progress delta out of the range 0.0 to 1.0; a non-positive number of
         *                                  iterations, threshold or stop threshold. Settings which are not supported by
         *                                  the robust method are not validated.
         */
        public S build() {
            final var solver = create();
            try {
                if (!standardDeviationsGiven) {
                    if (samples != null) {
                        samples.applyTo(solver);
                    }
                } else if (samplesWithStandardDeviations != null) {
                    samplesWithStandardDeviations.apply(standardDeviations).applyTo(solver);
                } else {
                    throw new IllegalArgumentException("Standard deviations require positions and distances");
                }

                for (final var setting : settings.values()) {
                    setting.applyTo(solver);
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
         * Stores the calls which set the samples of the solver, without and with standard deviations.
         *
         * @param setting                       call setting samples without standard deviations.
         * @param settingWithStandardDeviations creates the call setting samples with the provided standard deviations.
         * @return this builder.
         */
        B samples(
                final BuilderSetting<S> setting,
                final Function<double[], BuilderSetting<S>> settingWithStandardDeviations) {
            samples = setting;
            samplesWithStandardDeviations = settingWithStandardDeviations;
            return self();
        }

        /**
         * Stores a setting, replacing any previous value of it.
         *
         * @param key     setting being stored.
         * @param setting call setting the value on the solver.
         * @return this builder.
         */
        private B setting(final Setting key, final BuilderSetting<S> setting) {
            settings.put(key, setting);
            return self();
        }

        /**
         * Settings other than samples. The declaration order is the order in which they are set on the solver.
         */
        private enum Setting {
            /**
             * Quality scores.
             */
            QUALITY_SCORES,

            /**
             * Initial position.
             */
            INITIAL_POSITION,

            /**
             * Usage of a linear solver.
             */
            LINEAR_SOLVER_USED,

            /**
             * Usage of the homogeneous linear solver.
             */
            HOMOGENEOUS_LINEAR_SOLVER_USED,

            /**
             * Refinement of preliminary solutions.
             */
            PRELIMINARY_SOLUTION_REFINED,

            /**
             * Size of preliminary subsets.
             */
            PRELIMINARY_SUBSET_SIZE,

            /**
             * Confidence.
             */
            CONFIDENCE,

            /**
             * Maximum number of iterations.
             */
            MAX_ITERATIONS,

            /**
             * Progress delta.
             */
            PROGRESS_DELTA,

            /**
             * Refinement of the result.
             */
            RESULT_REFINED,

            /**
             * Keeping of covariance.
             */
            COVARIANCE_KEPT,

            /**
             * Inlier threshold.
             */
            THRESHOLD,

            /**
             * Stop threshold.
             */
            STOP_THRESHOLD,

            /**
             * Keeping of inliers.
             */
            COMPUTE_AND_KEEP_INLIERS,

            /**
             * Keeping of residuals.
             */
            COMPUTE_AND_KEEP_RESIDUALS,

            /**
             * Listener.
             */
            LISTENER
        }
    }

    /**
     * Configures the parameters of a robust estimator that depend on the robust method being used.
     */
    @FunctionalInterface
    interface EstimatorSetup {

        /**
         * Configures the robust estimator.
         *
         * @throws com.irurueta.numerical.LockedException if robust estimator is busy.
         */
        void apply() throws com.irurueta.numerical.LockedException;
    }

    /**
     * Listener members shared by all robust estimators.
     */
    abstract class RobustListener implements RobustEstimatorListener<P> {

        /**
         * Gets total number of samples.
         *
         * @return total number of samples.
         */
        public int getTotalSamples() {
            return distances.length;
        }

        /**
         * Gets number of samples used to compute a preliminary solution.
         *
         * @return size of the subsets of samples.
         */
        public int getSubsetSize() {
            return preliminarySubsetSize;
        }

        /**
         * Indicates whether the solver is ready.
         *
         * @return true if solver is ready, false otherwise.
         */
        @Override
        public boolean isReady() {
            return RobustLaterationSolver.this.isReady();
        }

        /**
         * Called when the robust estimator starts.
         *
         * @param estimator robust estimator.
         */
        @Override
        public void onEstimateStart(final RobustEstimator<P> estimator) {
            // no action needed
        }

        /**
         * Called when the robust estimator finishes.
         *
         * @param estimator robust estimator.
         */
        @Override
        public void onEstimateEnd(final RobustEstimator<P> estimator) {
            // no action needed
        }

        /**
         * Notifies the solver listener of a new iteration.
         *
         * @param estimator robust estimator.
         * @param iteration current iteration.
         */
        @Override
        public void onEstimateNextIteration(final RobustEstimator<P> estimator, final int iteration) {
            if (listener != null) {
                listener.onSolveNextIteration(RobustLaterationSolver.this, iteration);
            }
        }

        /**
         * Notifies the solver listener of a progress change.
         *
         * @param estimator robust estimator.
         * @param progress  current progress.
         */
        @Override
        public void onEstimateProgressChange(final RobustEstimator<P> estimator, final float progress) {
            if (listener != null) {
                listener.onSolveProgressChange(RobustLaterationSolver.this, progress);
            }
        }
    }
}
