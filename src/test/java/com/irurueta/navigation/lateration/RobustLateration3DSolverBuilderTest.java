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
package com.irurueta.navigation.lateration;

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Sphere;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link RobustLateration3DSolver}.
 */
@ExtendWith(MockitoExtension.class)
class RobustLateration3DSolverBuilderTest {

    /**
     * Minimum number of samples.
     */
    private static final int MIN_SAMPLES = 4;

    /**
     * Too few samples.
     */
    private static final int TOO_FEW = 1;

    /**
     * Preliminary subset size.
     */
    private static final int SUBSET_SIZE = 5;

    /**
     * Maximum iterations.
     */
    private static final int MAX_ITERATIONS = 100;

    /**
     * Confidence.
     */
    private static final double CONFIDENCE = 0.8;

    /**
     * Confidence out of range.
     */
    private static final double INVALID_CONFIDENCE = 2.0;

    /**
     * Progress delta.
     */
    private static final float PROGRESS_DELTA = 0.5f;

    /**
     * Threshold.
     */
    private static final double THRESHOLD = 0.25;

    /**
     * Standard deviation.
     */
    private static final double STANDARD_DEVIATION = 0.5;

    /**
     * Quality score.
     */
    private static final double QUALITY_SCORE = 1.0;

    /**
     * Tolerance of estimated positions.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Listener of the solvers.
     */
    @Mock
    private RobustLaterationSolverListener<Point3D> listener;

    /**
     * The builder of RANSAC creates its solver.
     */
    @Test
    void builder_whenRANSAC_buildReturnsSolverOfThatMethod() {
        final var solver = RobustLateration3DSolver.builder(RobustEstimatorMethod.RANSAC).build();

        assertInstanceOf(RANSACRobustLateration3DSolver.class, solver);
        assertEquals(RobustEstimatorMethod.RANSAC, solver.getMethod());
    }

    /**
     * The builder of LMedS creates its solver.
     */
    @Test
    void builder_whenLMedS_buildReturnsSolverOfThatMethod() {
        final var solver = RobustLateration3DSolver.builder(RobustEstimatorMethod.LMEDS).build();

        assertInstanceOf(LMedSRobustLateration3DSolver.class, solver);
        assertEquals(RobustEstimatorMethod.LMEDS, solver.getMethod());
    }

    /**
     * The builder of MSAC creates its solver.
     */
    @Test
    void builder_whenMSAC_buildReturnsSolverOfThatMethod() {
        final var solver = RobustLateration3DSolver.builder(RobustEstimatorMethod.MSAC).build();

        assertInstanceOf(MSACRobustLateration3DSolver.class, solver);
        assertEquals(RobustEstimatorMethod.MSAC, solver.getMethod());
    }

    /**
     * The builder of PROSAC creates its solver.
     */
    @Test
    void builder_whenPROSAC_buildReturnsSolverOfThatMethod() {
        final var solver = RobustLateration3DSolver.builder(RobustEstimatorMethod.PROSAC).build();

        assertInstanceOf(PROSACRobustLateration3DSolver.class, solver);
        assertEquals(RobustEstimatorMethod.PROSAC, solver.getMethod());
    }

    /**
     * The builder of PROMedS creates its solver.
     */
    @Test
    void builder_whenPROMedS_buildReturnsSolverOfThatMethod() {
        final var solver = RobustLateration3DSolver.builder(RobustEstimatorMethod.PROMEDS).build();

        assertInstanceOf(PROMedSRobustLateration3DSolver.class, solver);
        assertEquals(RobustEstimatorMethod.PROMEDS, solver.getMethod());
    }

    /**
     * An empty builder is equivalent to create.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenNothingSet_returnsSolverEqualToCreate(final RobustEstimatorMethod method) {
        assertEquivalent(RobustLateration3DSolver.create(method), RobustLateration3DSolver.builder(method).build());
    }

    /**
     * Common settings reach every method.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenCommonSettingsGiven_gettersReturnSameValues(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);
        final var initialPosition = new InhomogeneousPoint3D();

        final var solver = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(deviations)
                .initialPosition(initialPosition)
                .linearSolverUsed(false)
                .homogeneousLinearSolverUsed(true)
                .preliminarySolutionRefined(false)
                .preliminarySubsetSize(SUBSET_SIZE)
                .confidence(CONFIDENCE)
                .maxIterations(MAX_ITERATIONS)
                .progressDelta(PROGRESS_DELTA)
                .resultRefined(false)
                .covarianceKept(false)
                .listener(listener)
                .build();

        assertSame(positions, solver.getPositions());
        assertSame(distances, solver.getDistances());
        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertSame(initialPosition, solver.getInitialPosition());
        assertFalse(solver.isLinearSolverUsed());
        assertTrue(solver.isHomogeneousLinearSolverUsed());
        assertFalse(solver.isPreliminarySolutionRefined());
        assertEquals(SUBSET_SIZE, solver.getPreliminarySubsetSize());
        assertEquals(CONFIDENCE, solver.getConfidence(), 0.0);
        assertEquals(MAX_ITERATIONS, solver.getMaxIterations());
        assertEquals(PROGRESS_DELTA, solver.getProgressDelta(), 0.0f);
        assertFalse(solver.isResultRefined());
        assertFalse(solver.isCovarianceKept());
        assertSame(listener, solver.getListener());
    }

    /**
     * The order of the calls does not matter.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenCallOrderChanges_returnsEquivalentSolvers(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);
        final var initialPosition = new InhomogeneousPoint3D();
        final var qualityScores = qualityScores(positions.length);

        final var solver1 = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(deviations)
                .initialPosition(initialPosition)
                .linearSolverUsed(false)
                .homogeneousLinearSolverUsed(true)
                .preliminarySolutionRefined(false)
                .preliminarySubsetSize(SUBSET_SIZE)
                .confidence(CONFIDENCE)
                .maxIterations(MAX_ITERATIONS)
                .progressDelta(PROGRESS_DELTA)
                .resultRefined(false)
                .covarianceKept(false)
                .listener(listener)
                .qualityScores(qualityScores)
                .threshold(THRESHOLD)
                .stopThreshold(THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .build();
        final var solver2 = RobustLateration3DSolver.builder(method)
                .computeAndKeepResiduals(true)
                .computeAndKeepInliers(true)
                .stopThreshold(THRESHOLD)
                .threshold(THRESHOLD)
                .qualityScores(qualityScores)
                .listener(listener)
                .covarianceKept(false)
                .resultRefined(false)
                .progressDelta(PROGRESS_DELTA)
                .maxIterations(MAX_ITERATIONS)
                .confidence(CONFIDENCE)
                .preliminarySubsetSize(SUBSET_SIZE)
                .preliminarySolutionRefined(false)
                .homogeneousLinearSolverUsed(true)
                .linearSolverUsed(false)
                .initialPosition(initialPosition)
                .distanceStandardDeviations(deviations)
                .positionsAndDistances(positions, distances)
                .build();

        assertEquivalent(solver1, solver2);
    }

    /**
     * The last value of a setting wins.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void confidence_whenCalledTwice_lastValueWins(final RobustEstimatorMethod method) {
        final var solver = RobustLateration3DSolver.builder(method)
                .confidence(INVALID_CONFIDENCE)
                .confidence(CONFIDENCE)
                .build();

        assertEquals(CONFIDENCE, solver.getConfidence(), 0.0);
    }

    /**
     * threshold reaches its getter.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"RANSAC", "MSAC", "PROSAC"})
    void threshold_whenMethodSupportsIt_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var value = THRESHOLD;

        final var solver = RobustLateration3DSolver.builder(method).threshold(value).build();

        assertEquals(value, threshold(solver), 0.0);
    }

    /**
     * threshold is ignored, even with an invalid value.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"LMEDS", "PROMEDS"})
    void threshold_whenMethodDoesNotSupportIt_isIgnored(final RobustEstimatorMethod method) {
        final var solver = RobustLateration3DSolver.builder(method).threshold(-1.0).build();

        assertEquivalent(RobustLateration3DSolver.create(method), solver);
    }

    /**
     * ThresholdIsNotPositive is rejected.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"RANSAC", "MSAC", "PROSAC"})
    void build_whenThresholdIsNotPositive_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method).threshold(0.0);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * stopThreshold reaches its getter.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"LMEDS", "PROMEDS"})
    void stopThreshold_whenMethodSupportsIt_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var value = THRESHOLD;

        final var solver = RobustLateration3DSolver.builder(method).stopThreshold(value).build();

        assertEquals(value, stopThreshold(solver), 0.0);
    }

    /**
     * stopThreshold is ignored, even with an invalid value.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"RANSAC", "MSAC", "PROSAC"})
    void stopThreshold_whenMethodDoesNotSupportIt_isIgnored(final RobustEstimatorMethod method) {
        final var solver = RobustLateration3DSolver.builder(method).stopThreshold(-1.0).build();

        assertEquivalent(RobustLateration3DSolver.create(method), solver);
    }

    /**
     * StopThresholdIsNotPositive is rejected.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"LMEDS", "PROMEDS"})
    void build_whenStopThresholdIsNotPositive_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method).stopThreshold(0.0);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * qualityScores reaches its getter.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"PROSAC", "PROMEDS"})
    void qualityScores_whenMethodSupportsIt_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var value = qualityScores(MIN_SAMPLES);

        final var solver = RobustLateration3DSolver.builder(method).qualityScores(value).build();

        assertSame(value, solver.getQualityScores());
    }

    /**
     * qualityScores is ignored, even with an invalid value.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"RANSAC", "LMEDS", "MSAC"})
    void qualityScores_whenMethodDoesNotSupportIt_isIgnored(final RobustEstimatorMethod method) {
        final var solver = RobustLateration3DSolver.builder(method).qualityScores(new double[TOO_FEW]).build();

        assertNull(solver.getQualityScores());
        assertEquivalent(RobustLateration3DSolver.create(method), solver);
    }

    /**
     * TooFewQualityScores is rejected.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"PROSAC", "PROMEDS"})
    void build_whenTooFewQualityScores_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method).qualityScores(new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * QualityScoresAreNull is rejected.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"PROSAC", "PROMEDS"})
    void build_whenQualityScoresAreNull_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method).qualityScores(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * computeAndKeepInliers reaches its getter.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"RANSAC", "PROSAC"})
    void computeAndKeepInliers_whenMethodSupportsIt_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var value = true;

        final var solver = RobustLateration3DSolver.builder(method).computeAndKeepInliers(value).build();

        assertEquals(value, computeAndKeepInliers(solver));
    }

    /**
     * computeAndKeepInliers is ignored, even with an invalid value.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"LMEDS", "MSAC", "PROMEDS"})
    void computeAndKeepInliers_whenMethodDoesNotSupportIt_isIgnored(final RobustEstimatorMethod method) {
        final var solver = RobustLateration3DSolver.builder(method).computeAndKeepInliers(true).build();

        assertEquivalent(RobustLateration3DSolver.create(method), solver);
    }

    /**
     * computeAndKeepResiduals reaches its getter.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"RANSAC", "PROSAC"})
    void computeAndKeepResiduals_whenMethodSupportsIt_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var value = true;

        final var solver = RobustLateration3DSolver.builder(method).computeAndKeepResiduals(value).build();

        assertEquals(value, computeAndKeepResiduals(solver));
    }

    /**
     * computeAndKeepResiduals is ignored, even with an invalid value.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"LMEDS", "MSAC", "PROMEDS"})
    void computeAndKeepResiduals_whenMethodDoesNotSupportIt_isIgnored(final RobustEstimatorMethod method) {
        final var solver = RobustLateration3DSolver.builder(method).computeAndKeepResiduals(true).build();

        assertEquivalent(RobustLateration3DSolver.create(method), solver);
    }

    /**
     * Negative confidence.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenConfidenceIsNegative_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .confidence(-CONFIDENCE);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Confidence above one.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenConfidenceIsAboveOne_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .confidence(INVALID_CONFIDENCE);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Negative progress delta.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenProgressDeltaIsNegative_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .progressDelta(-PROGRESS_DELTA);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Progress delta above one.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenProgressDeltaIsAboveOne_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .progressDelta(2.0f);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Zero iterations.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenMaxIterationsIsNotPositive_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .maxIterations(0);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too small subset.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenPreliminarySubsetSizeIsTooSmall_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .preliminarySubsetSize(TOO_FEW);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null positions.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenPositionsAreNull_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(null, new double[MIN_SAMPLES]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null distances.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenDistancesAreNull_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(positions(), null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Different lengths.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenLengthsDiffer_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(positions(), new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few positions.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenTooFewPositions_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(new Point3D[TOO_FEW], new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null spheres.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenSpheresAreNull_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .spheres(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few spheres.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenTooFewSpheres_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .spheres(new Sphere[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Wrong length.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenStandardDeviationsHaveWrongLength_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null standard deviations.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenStandardDeviationsAreNull_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Wrong length.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenStandardDeviationsHaveWrongLengthForSpheres_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = RobustLateration3DSolver.builder(method)
                .spheres(spheres(positions, distances))
                .distanceStandardDeviations(new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null standard deviations.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenStandardDeviationsAreNullForSpheres_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = RobustLateration3DSolver.builder(method)
                .spheres(spheres(positions, distances))
                .distanceStandardDeviations(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Deviations without samples.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenStandardDeviationsWithoutSamples_throwsIllegalArgumentException(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method)
                .distanceStandardDeviations(new double[MIN_SAMPLES]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Samples reach their getters.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void positionsAndDistances_whenValid_gettersReturnSameValues(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver = RobustLateration3DSolver.builder(method).positionsAndDistances(positions, distances).build();

        assertSame(positions, solver.getPositions());
        assertSame(distances, solver.getDistances());
        assertNull(solver.getDistanceStandardDeviations());
    }

    /**
     * Spheres reach the solver.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void spheres_whenValid_gettersReturnTheirCentersAndRadii(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver = RobustLateration3DSolver.builder(method).spheres(spheres(positions, distances)).build();

        assertArrayEquals(positions, solver.getPositions());
        assertArrayEquals(distances, solver.getDistances());
    }

    /**
     * Deviations given before the samples.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void distanceStandardDeviations_whenGivenBeforePositionsAndDistances_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = RobustLateration3DSolver.builder(method)
                .distanceStandardDeviations(deviations)
                .positionsAndDistances(positions, distances)
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertArrayEquals(positions, solver.getPositions());
        assertArrayEquals(distances, solver.getDistances());
    }

    /**
     * Deviations given after the samples.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void distanceStandardDeviations_whenGivenAfterPositionsAndDistances_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(deviations)
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertArrayEquals(positions, solver.getPositions());
        assertArrayEquals(distances, solver.getDistances());
    }

    /**
     * Deviations given before the samples.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void distanceStandardDeviations_whenGivenBeforeSpheres_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = RobustLateration3DSolver.builder(method)
                .distanceStandardDeviations(deviations)
                .spheres(spheres(positions, distances))
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertArrayEquals(positions, solver.getPositions());
        assertArrayEquals(distances, solver.getDistances());
    }

    /**
     * Deviations given after the samples.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void distanceStandardDeviations_whenGivenAfterSpheres_getterReturnsSameValue(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = RobustLateration3DSolver.builder(method)
                .spheres(spheres(positions, distances))
                .distanceStandardDeviations(deviations)
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertArrayEquals(positions, solver.getPositions());
        assertArrayEquals(distances, solver.getDistances());
    }

    /**
     * The last samples win.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void spheres_whenCalledAfterPositionsAndDistances_replacesThem(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);
        final var others = otherPositions();

        final var solver = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(others, distances(others))
                .spheres(spheres(positions, distances))
                .build();

        assertArrayEquals(positions, solver.getPositions());
        assertArrayEquals(distances, solver.getDistances());
    }

    /**
     * The last samples win.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void positionsAndDistances_whenCalledAfterSpheres_replacesThem(final RobustEstimatorMethod method) {
        final var positions = positions();
        final var distances = distances(positions);
        final var others = otherPositions();

        final var solver = RobustLateration3DSolver.builder(method)
                .spheres(spheres(others, distances(others)))
                .positionsAndDistances(positions, distances)
                .build();

        assertSame(positions, solver.getPositions());
        assertSame(distances, solver.getDistances());
    }

    /**
     * A null listener replaces a previous one.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void listener_whenNull_getListenerReturnsNull(final RobustEstimatorMethod method) {
        assertNull(RobustLateration3DSolver.builder(method).listener(listener).listener(null).build().getListener());
    }

    /**
     * Each build creates an instance.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenCalledTwice_returnsDifferentInstances(final RobustEstimatorMethod method) {
        final var builder = RobustLateration3DSolver.builder(method).listener(listener);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * A built solver solves.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void build_whenValidSamples_solverEstimatesPosition(final RobustEstimatorMethod method) throws NotReadyException, LockedException, RobustEstimatorException {
        final var positions = positions();

        final var solver = RobustLateration3DSolver.builder(method)
                .positionsAndDistances(positions, distances(positions))
                .qualityScores(qualityScores(positions.length))
                .build();
        final var result = solver.solve();

        assertEquals(0.0, result.distanceTo(target()), ABSOLUTE_ERROR);
    }

    /**
     * Gets threshold of a solver supporting it.
     *
     * @param solver solver.
     * @return threshold.
     */
    private static double threshold(final RobustLateration3DSolver solver) {
        return switch (solver) {
            case RANSACRobustLateration3DSolver s -> s.getThreshold();
            case MSACRobustLateration3DSolver s -> s.getThreshold();
            case PROSACRobustLateration3DSolver s -> s.getThreshold();
            default -> throw new AssertionError("Unsupported solver: " + solver.getClass());
        };
    }

    /**
     * Gets stop threshold of a solver supporting it.
     *
     * @param solver solver.
     * @return stop threshold.
     */
    private static double stopThreshold(final RobustLateration3DSolver solver) {
        return switch (solver) {
            case LMedSRobustLateration3DSolver s -> s.getStopThreshold();
            case PROMedSRobustLateration3DSolver s -> s.getStopThreshold();
            default -> throw new AssertionError("Unsupported solver: " + solver.getClass());
        };
    }

    /**
     * Gets inliers flag of a solver supporting it.
     *
     * @param solver solver.
     * @return inliers flag.
     */
    private static boolean computeAndKeepInliers(final RobustLateration3DSolver solver) {
        return switch (solver) {
            case RANSACRobustLateration3DSolver s -> s.isComputeAndKeepInliersEnabled();
            case PROSACRobustLateration3DSolver s -> s.isComputeAndKeepInliersEnabled();
            default -> throw new AssertionError("Unsupported solver: " + solver.getClass());
        };
    }

    /**
     * Gets residuals flag of a solver supporting it.
     *
     * @param solver solver.
     * @return residuals flag.
     */
    private static boolean computeAndKeepResiduals(final RobustLateration3DSolver solver) {
        return switch (solver) {
            case RANSACRobustLateration3DSolver s -> s.isComputeAndKeepResiduals();
            case PROSACRobustLateration3DSolver s -> s.isComputeAndKeepResiduals();
            default -> throw new AssertionError("Unsupported solver: " + solver.getClass());
        };
    }

    /**
     * Creates the true position to be estimated.
     *
     * @return true position.
     */
    private static Point3D target() {
        return new InhomogeneousPoint3D(3.0, 4.0, 5.0);
    }

    /**
     * Creates the known positions.
     *
     * @return known positions.
     */
    private static Point3D[] positions() {
        return new Point3D[]{
                new InhomogeneousPoint3D(-11.0, -14.0, -15.0),
                new InhomogeneousPoint3D(-4.0, -11.0, -3.0),
                new InhomogeneousPoint3D(3.0, -2.0, 11.0),
                new InhomogeneousPoint3D(10.0, 13.0, -4.0),
                new InhomogeneousPoint3D(-6.0, 5.0, 14.0),
                new InhomogeneousPoint3D(1.0, 3.0, 3.0),
                new InhomogeneousPoint3D(8.0, 7.0, -6.0),
                new InhomogeneousPoint3D(-8.0, -12.0, -13.0),
                new InhomogeneousPoint3D(-1.0, 4.0, 13.0),
                new InhomogeneousPoint3D(6.0, -3.0, 10.0)
        };
    }

    /**
     * Creates positions different from the ones returned by {@link #positions()}.
     *
     * @return other positions.
     */
    private static Point3D[] otherPositions() {
        return new Point3D[]{
                new InhomogeneousPoint3D(-7.0, 6.0, -11.0),
                new InhomogeneousPoint3D(0.0, 9.0, 1.0),
                new InhomogeneousPoint3D(7.0, -11.0, 15.0),
                new InhomogeneousPoint3D(-9.0, 4.0, 0.0),
                new InhomogeneousPoint3D(-2.0, -4.0, -13.0),
                new InhomogeneousPoint3D(5.0, -6.0, 7.0),
                new InhomogeneousPoint3D(-11.0, -2.0, -2.0),
                new InhomogeneousPoint3D(-4.0, 8.0, -9.0),
                new InhomogeneousPoint3D(3.0, -5.0, -14.0),
                new InhomogeneousPoint3D(10.0, -12.0, 14.0)
        };
    }

    /**
     * Computes the distances from the provided positions to the true position.
     *
     * @param positions known positions.
     * @return distances.
     */
    private static double[] distances(final Point3D[] positions) {
        final var target = target();
        final var distances = new double[positions.length];
        for (var i = 0; i < positions.length; i++) {
            distances[i] = positions[i].distanceTo(target);
        }
        return distances;
    }

    /**
     * Creates spheres with the provided centers and radii.
     *
     * @param positions centers.
     * @param distances radii.
     * @return spheres.
     */
    private static Sphere[] spheres(final Point3D[] positions, final double[] distances) {
        final var spheres = new Sphere[positions.length];
        for (var i = 0; i < positions.length; i++) {
            spheres[i] = new Sphere(positions[i], distances[i]);
        }
        return spheres;
    }

    /**
     * Creates standard deviations.
     *
     * @param length number of samples.
     * @return standard deviations.
     */
    private static double[] deviations(final int length) {
        final var deviations = new double[length];
        Arrays.fill(deviations, STANDARD_DEVIATION);
        return deviations;
    }

    /**
     * Creates quality scores.
     *
     * @param length number of samples.
     * @return quality scores.
     */
    private static double[] qualityScores(final int length) {
        final var qualityScores = new double[length];
        Arrays.fill(qualityScores, QUALITY_SCORE);
        return qualityScores;
    }

    /**
     * Compares two solvers through all their getters.
     *
     * @param expected expected solver.
     * @param actual   actual solver.
     */
    private static void assertEquivalent(final RobustLateration3DSolver expected, final RobustLateration3DSolver actual) {
        assertEquals(expected.getClass(), actual.getClass());
        assertEquals(expected.getListener(), actual.getListener());
        assertEquals(expected.getInitialPosition(), actual.getInitialPosition());
        assertEquals(expected.isLinearSolverUsed(), actual.isLinearSolverUsed());
        assertEquals(expected.isHomogeneousLinearSolverUsed(), actual.isHomogeneousLinearSolverUsed());
        assertEquals(expected.isPreliminarySolutionRefined(), actual.isPreliminarySolutionRefined());
        assertEquals(expected.isLocked(), actual.isLocked());
        assertEquals(expected.getProgressDelta(), actual.getProgressDelta());
        assertEquals(expected.getConfidence(), actual.getConfidence());
        assertEquals(expected.getMaxIterations(), actual.getMaxIterations());
        assertEquals(expected.getInliersData(), actual.getInliersData());
        assertEquals(expected.isResultRefined(), actual.isResultRefined());
        assertEquals(expected.isCovarianceKept(), actual.isCovarianceKept());
        assertEquals(expected.isReady(), actual.isReady());
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertEquals(expected.getEstimatedPosition(), actual.getEstimatedPosition());
        assertEquals(expected.getNumberOfDimensions(), actual.getNumberOfDimensions());
        assertEquals(expected.getMinRequiredPositionsAndDistances(), actual.getMinRequiredPositionsAndDistances());
        assertEquals(expected.getPreliminarySubsetSize(), actual.getPreliminarySubsetSize());
        assertEquals(expected.getMethod(), actual.getMethod());
        assertArrayEquals(expected.getPositions(), actual.getPositions());
        assertArrayEquals(expected.getDistances(), actual.getDistances());
        assertArrayEquals(expected.getDistanceStandardDeviations(), actual.getDistanceStandardDeviations());
        assertArrayEquals(expected.getQualityScores(), actual.getQualityScores());
        assertEquals(expected.getSpheres() == null, actual.getSpheres() == null);
        if (expected instanceof RANSACRobustLateration3DSolver) {
            assertEquals(threshold(expected), threshold(actual));
            assertEquals(computeAndKeepInliers(expected), computeAndKeepInliers(actual));
            assertEquals(computeAndKeepResiduals(expected), computeAndKeepResiduals(actual));
        }
        if (expected instanceof MSACRobustLateration3DSolver) {
            assertEquals(threshold(expected), threshold(actual));
        }
        if (expected instanceof PROSACRobustLateration3DSolver) {
            assertEquals(threshold(expected), threshold(actual));
            assertEquals(computeAndKeepInliers(expected), computeAndKeepInliers(actual));
            assertEquals(computeAndKeepResiduals(expected), computeAndKeepResiduals(actual));
        }
        if (expected instanceof LMedSRobustLateration3DSolver) {
            assertEquals(stopThreshold(expected), stopThreshold(actual));
        }
        if (expected instanceof PROMedSRobustLateration3DSolver) {
            assertEquals(stopThreshold(expected), stopThreshold(actual));
        }
    }
}
