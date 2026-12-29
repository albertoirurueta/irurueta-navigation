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
package com.irurueta.navigation.gnss;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;

/**
 * Tests of the builder of {@link GNSSLeastSquaresPositionAndVelocityEstimator}.
 */
class GNSSLeastSquaresPositionAndVelocityEstimatorBuilderTest {

    /**
     * Convergence threshold.
     */
    private static final double THRESHOLD = 1e-3;

    /**
     * Value to be overwritten by a later call.
     */
    private static final double OTHER = 7.0;

    /**
     * Position coordinate expressed in meters.
     */
    private static final double X = 1.0;

    /**
     * Clock offset and drift of estimations.
     */
    private static final double CLOCK = 2.0;

    /**
     * Checks that each call creates a new builder.
     */
    @Test
    void builder_whenCalledTwice_returnsDifferentBuilders() {
        assertNotSame(GNSSLeastSquaresPositionAndVelocityEstimator.builder(),
                GNSSLeastSquaresPositionAndVelocityEstimator.builder());
    }

    /**
     * Checks that an empty builder builds a default estimator.
     */
    @Test
    void build_whenEmpty_equalsDefaultEstimator() {
        final var expected = new GNSSLeastSquaresPositionAndVelocityEstimator();

        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder().build();

        assertSame(expected.getMeasurements(), estimator.getMeasurements());
        assertSame(expected.getPriorPositionAndVelocity(), estimator.getPriorPositionAndVelocity());
        assertSame(expected.getListener(), estimator.getListener());
        assertEquals(expected.getConvergenceThreshold(), estimator.getConvergenceThreshold());
        assertFalse(estimator.isRunning());
    }

    /**
     * Checks that each build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = GNSSLeastSquaresPositionAndVelocityEstimator.builder();

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that measurements are set.
     */
    @Test
    void measurements_whenValid_setsMeasurements() {
        final var measurements = createMeasurements();

        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .measurements(measurements)
                .build();

        assertSame(measurements, estimator.getMeasurements());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that the prior position and velocity are set.
     */
    @Test
    void priorPositionAndVelocity_whenProvided_setsValue() {
        final var prior = new ECEFPositionAndVelocity(X, X, X, X, X, X);

        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .priorPositionAndVelocity(prior)
                .build();

        assertSame(prior, estimator.getPriorPositionAndVelocity());
    }

    /**
     * Checks that the prior value is taken from an estimation.
     */
    @Test
    void priorEstimation_whenProvided_setsPositionAndVelocity() {
        final var prior = new GNSSEstimation(X, X, X, X, X, X, CLOCK, CLOCK);

        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .priorEstimation(prior)
                .build();

        assertEquals(prior.getPositionAndVelocity(), estimator.getPriorPositionAndVelocity());
    }

    /**
     * Checks that a later estimation replaces the prior value.
     */
    @Test
    void priorEstimation_whenCalledAfterPriorPositionAndVelocity_lastCallWins() {
        final var prior = new GNSSEstimation(X, X, X, X, X, X, CLOCK, CLOCK);

        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .priorPositionAndVelocity(new ECEFPositionAndVelocity(OTHER, OTHER, OTHER, OTHER, OTHER, OTHER))
                .priorEstimation(prior)
                .build();

        assertEquals(prior.getPositionAndVelocity(), estimator.getPriorPositionAndVelocity());
    }

    /**
     * Checks that a later position and velocity replaces the prior value.
     */
    @Test
    void priorPositionAndVelocity_whenCalledAfterPriorEstimation_lastCallWins() {
        final var prior = new ECEFPositionAndVelocity(X, X, X, X, X, X);

        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .priorEstimation(new GNSSEstimation(OTHER, OTHER, OTHER, OTHER, OTHER, OTHER, CLOCK, CLOCK))
                .priorPositionAndVelocity(prior)
                .build();

        assertSame(prior, estimator.getPriorPositionAndVelocity());
    }

    /**
     * Checks that a null estimation reaches the setter.
     */
    @Test
    void priorEstimation_whenNull_clearsPriorValue() {
        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .priorPositionAndVelocity(new ECEFPositionAndVelocity())
                .priorEstimation(null)
                .build();

        assertNull(estimator.getPriorPositionAndVelocity());
    }

    /**
     * Checks that the convergence threshold is set.
     */
    @Test
    void convergenceThreshold_whenValid_setsValue() {
        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .convergenceThreshold(OTHER)
                .convergenceThreshold(THRESHOLD)
                .build();

        assertEquals(THRESHOLD, estimator.getConvergenceThreshold());
    }

    /**
     * Checks that the listener is set.
     */
    @Test
    void listener_whenProvided_setsListener() {
        final var listener = mock(GNSSLeastSquaresPositionAndVelocityEstimatorListener.class);

        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .listener(listener)
                .build();

        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks that the last measurements win.
     */
    @Test
    void measurements_whenCalledTwice_lastCallWins() {
        final var measurements = createMeasurements();

        final var estimator = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .measurements(createMeasurements())
                .measurements(measurements)
                .build();

        assertSame(measurements, estimator.getMeasurements());
    }

    /**
     * Checks that null or too few measurements are rejected.
     */
    @Test
    void build_whenInvalidMeasurements_throwsIllegalArgumentException() {
        final var builder1 = GNSSLeastSquaresPositionAndVelocityEstimator.builder().measurements(null);
        final var builder2 = GNSSLeastSquaresPositionAndVelocityEstimator.builder().measurements(new ArrayList<>());

        assertThrows(IllegalArgumentException.class, builder1::build);
        assertThrows(IllegalArgumentException.class, builder2::build);
    }

    /**
     * Checks that a non-positive threshold is rejected.
     */
    @Test
    void build_whenInvalidConvergenceThreshold_throwsIllegalArgumentException() {
        final var builder1 = GNSSLeastSquaresPositionAndVelocityEstimator.builder().convergenceThreshold(0.0);
        final var builder2 = GNSSLeastSquaresPositionAndVelocityEstimator.builder().convergenceThreshold(-1.0);

        assertThrows(IllegalArgumentException.class, builder1::build);
        assertThrows(IllegalArgumentException.class, builder2::build);
    }

    /**
     * Checks that the call order is irrelevant.
     */
    @Test
    void build_whenCallsAreInAnyOrder_returnsEqualEstimators() {
        final var measurements = createMeasurements();
        final var prior = new ECEFPositionAndVelocity(X, X, X, X, X, X);
        final var listener = mock(GNSSLeastSquaresPositionAndVelocityEstimatorListener.class);

        final var estimator1 = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .measurements(measurements)
                .priorPositionAndVelocity(prior)
                .convergenceThreshold(THRESHOLD)
                .listener(listener)
                .build();
        final var estimator2 = GNSSLeastSquaresPositionAndVelocityEstimator.builder()
                .listener(listener)
                .convergenceThreshold(THRESHOLD)
                .priorPositionAndVelocity(prior)
                .measurements(measurements)
                .build();

        assertSame(estimator1.getMeasurements(), estimator2.getMeasurements());
        assertSame(estimator1.getPriorPositionAndVelocity(), estimator2.getPriorPositionAndVelocity());
        assertEquals(estimator1.getConvergenceThreshold(), estimator2.getConvergenceThreshold());
        assertSame(estimator1.getListener(), estimator2.getListener());
    }

    /**
     * Creates the minimum number of measurements.
     *
     * @return a list of measurements.
     */
    private static List<GNSSMeasurement> createMeasurements() {
        return Collections.nCopies(
                GNSSLeastSquaresPositionAndVelocityEstimator.MIN_MEASUREMENTS, new GNSSMeasurement());
    }
}
