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

import com.irurueta.units.Time;
import com.irurueta.units.TimeUnit;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;

/**
 * Tests of the builder of {@link GNSSKalmanFilteredEstimator}.
 */
class GNSSKalmanFilteredEstimatorBuilderTest {

    /**
     * Minimum epoch interval expressed in seconds.
     */
    private static final double EPOCH_INTERVAL = 0.5;

    /**
     * Value to be overwritten by a later call.
     */
    private static final double OTHER = 7.0;

    /**
     * Position uncertainty used to build a non-default configuration.
     */
    private static final double UNCERTAINTY = 3.0;

    /**
     * Checks that each call creates a new builder.
     */
    @Test
    void builder_whenCalledTwice_returnsDifferentBuilders() {
        assertNotSame(GNSSKalmanFilteredEstimator.builder(), GNSSKalmanFilteredEstimator.builder());
    }

    /**
     * Checks that an empty builder builds a default estimator.
     */
    @Test
    void build_whenEmpty_equalsDefaultEstimator() {
        final var expected = new GNSSKalmanFilteredEstimator();

        final var estimator = GNSSKalmanFilteredEstimator.builder().build();

        assertEquals(expected.getEpochInterval(), estimator.getEpochInterval());
        assertEquals(expected.getConfig(), estimator.getConfig());
        assertSame(expected.getListener(), estimator.getListener());
        assertFalse(estimator.isRunning());
    }

    /**
     * Checks that each build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = GNSSKalmanFilteredEstimator.builder();

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that the configuration is set.
     */
    @Test
    void config_whenProvided_setsConfig() {
        final var config = createConfig();

        final var estimator = GNSSKalmanFilteredEstimator.builder()
                .config(config)
                .build();

        assertEquals(config, estimator.getConfig());
    }

    /**
     * Checks the interval given as a double.
     */
    @Test
    void epochInterval_whenDouble_setsValue() {
        final var estimator = GNSSKalmanFilteredEstimator.builder()
                .epochInterval(EPOCH_INTERVAL)
                .build();

        assertEquals(EPOCH_INTERVAL, estimator.getEpochInterval());
    }

    /**
     * Checks the interval given as a time.
     */
    @Test
    void epochInterval_whenTime_setsValue() {
        final var estimator = GNSSKalmanFilteredEstimator.builder()
                .epochInterval(new Time(EPOCH_INTERVAL, TimeUnit.SECOND))
                .build();

        assertEquals(EPOCH_INTERVAL, estimator.getEpochInterval());
    }

    /**
     * Checks that the last interval wins.
     */
    @Test
    void epochInterval_whenCalledTwice_lastCallWins() {
        final var estimator = GNSSKalmanFilteredEstimator.builder()
                .epochInterval(new Time(OTHER, TimeUnit.SECOND))
                .epochInterval(EPOCH_INTERVAL)
                .build();

        assertEquals(EPOCH_INTERVAL, estimator.getEpochInterval());
    }

    /**
     * Checks that the listener is set.
     */
    @Test
    void listener_whenProvided_setsListener() {
        final var listener = mock(GNSSKalmanFilteredEstimatorListener.class);

        final var estimator = GNSSKalmanFilteredEstimator.builder()
                .listener(listener)
                .build();

        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks that the last configuration wins.
     */
    @Test
    void config_whenCalledTwice_lastCallWins() {
        final var config = createConfig();

        final var estimator = GNSSKalmanFilteredEstimator.builder()
                .config(new GNSSKalmanConfig())
                .config(config)
                .build();

        assertEquals(config, estimator.getConfig());
    }

    /**
     * Checks that a negative interval is rejected.
     */
    @Test
    void build_whenEpochIntervalIsNegative_throwsIllegalArgumentException() {
        final var builder1 = GNSSKalmanFilteredEstimator.builder().epochInterval(-1.0);
        final var builder2 = GNSSKalmanFilteredEstimator.builder().epochInterval(new Time(-1.0, TimeUnit.SECOND));

        assertThrows(IllegalArgumentException.class, builder1::build);
        assertThrows(IllegalArgumentException.class, builder2::build);
    }

    /**
     * Checks that a null configuration or time is rejected.
     */
    @Test
    void build_whenNullValue_throwsNullPointerException() {
        final var builder1 = GNSSKalmanFilteredEstimator.builder().config(null);
        final var builder2 = GNSSKalmanFilteredEstimator.builder().epochInterval((Time) null);

        assertThrows(NullPointerException.class, builder1::build);
        assertThrows(NullPointerException.class, builder2::build);
    }

    /**
     * Checks that the call order is irrelevant.
     */
    @Test
    void build_whenCallsAreInAnyOrder_returnsEqualEstimators() {
        final var config = createConfig();
        final var listener = mock(GNSSKalmanFilteredEstimatorListener.class);

        final var estimator1 = GNSSKalmanFilteredEstimator.builder()
                .config(config)
                .epochInterval(EPOCH_INTERVAL)
                .listener(listener)
                .build();
        final var estimator2 = GNSSKalmanFilteredEstimator.builder()
                .listener(listener)
                .epochInterval(EPOCH_INTERVAL)
                .config(config)
                .build();

        assertEquals(estimator1.getConfig(), estimator2.getConfig());
        assertEquals(estimator1.getEpochInterval(), estimator2.getEpochInterval());
        assertSame(estimator1.getListener(), estimator2.getListener());
    }

    /**
     * Creates a non-default configuration.
     *
     * @return a configuration.
     */
    private static GNSSKalmanConfig createConfig() {
        final var config = new GNSSKalmanConfig();
        config.setInitialPositionUncertainty(UNCERTAINTY);
        return config;
    }
}
