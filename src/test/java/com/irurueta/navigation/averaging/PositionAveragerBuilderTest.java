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
package com.irurueta.navigation.averaging;

import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PositionAverager.Builder}.
 */
class PositionAveragerBuilderTest {

    /**
     * Tolerance for coordinates obtained through ECEF conversions.
     */
    private static final double ERROR = 1e-8;

    /**
     * Positions used in tests.
     */
    private static final List<NEDPosition> POSITIONS = List.of(
            new NEDPosition(0.5, 0.25, 10.0), new NEDPosition(0.75, -0.25, 20.0));

    /**
     * Another set of positions.
     */
    private static final List<NEDPosition> OTHER_POSITIONS = List.of(new NEDPosition(-0.5, 1.0, 30.0));

    /**
     * Weights used in tests.
     */
    private static final double[] WEIGHTS = {1.0, 2.0};

    /**
     * Tolerance setting used in tests.
     */
    private static final double TOLERANCE = 1e-3;

    /**
     * Maximum iterations used in tests.
     */
    private static final int MAX_ITERATIONS = 7;

    /**
     * Ellipsoid used in tests.
     */
    private static final Geodesic SPHERE = new Geodesic(6371000.0, 0.0);

    /**
     * Without settings, the built instance has default values.
     */
    @Test
    void build_whenNothingIsSet_returnsDefaults() {
        final var averager = PositionAverager.builder().build();

        assertNull(averager.getPositions());
        assertNull(averager.getWeights());
        assertEquals(PositionAverager.DEFAULT_METHOD, averager.getMethod());
        assertEquals(PositionAveragingMethod.GEODESIC, averager.getMethod());
        assertSame(Geodesic.WGS84, averager.getGeodesic());
        assertEquals(PositionAverager.DEFAULT_TOLERANCE, averager.getTolerance());
        assertEquals(PositionAverager.DEFAULT_MAX_ITERATIONS, averager.getMaxIterations());
        assertTrue(averager.isUnbiasedCovariance());
        assertFalse(averager.isReady());
    }

    /**
     * Every setting reaches the built instance.
     */
    @Test
    void build_whenEverySettingIsSet_returnsThem() {
        final var averager = PositionAverager.builder()
                .positions(POSITIONS)
                .weights(WEIGHTS)
                .method(PositionAveragingMethod.ECEF)
                .geodesic(SPHERE)
                .tolerance(TOLERANCE)
                .maxIterations(MAX_ITERATIONS)
                .unbiasedCovariance(false)
                .build();

        assertEquals(POSITIONS, averager.getPositions());
        assertArrayEquals(WEIGHTS, averager.getWeights());
        assertEquals(PositionAveragingMethod.ECEF, averager.getMethod());
        assertSame(SPHERE, averager.getGeodesic());
        assertEquals(TOLERANCE, averager.getTolerance());
        assertEquals(MAX_ITERATIONS, averager.getMaxIterations());
        assertFalse(averager.isUnbiasedCovariance());
        assertTrue(averager.isReady());
    }

    /**
     * The order of the calls does not matter.
     */
    @Test
    void build_whenCallsAreReversed_returnsTheSameSettings() {
        final var averager = PositionAverager.builder()
                .unbiasedCovariance(false)
                .maxIterations(MAX_ITERATIONS)
                .tolerance(TOLERANCE)
                .geodesic(SPHERE)
                .method(PositionAveragingMethod.N_VECTOR)
                .weights(WEIGHTS)
                .positions(POSITIONS)
                .build();

        assertEquals(POSITIONS, averager.getPositions());
        assertArrayEquals(WEIGHTS, averager.getWeights());
        assertEquals(PositionAveragingMethod.N_VECTOR, averager.getMethod());
        assertEquals(MAX_ITERATIONS, averager.getMaxIterations());
    }

    /**
     * ECEF positions are converted.
     */
    @Test
    void ecefPositions_whenCalledLast_replacesPositions() {
        final var averager = PositionAverager.builder()
                .positions(POSITIONS)
                .ecefPositions(toEcef(OTHER_POSITIONS))
                .build();

        final var result = averager.getPositions();
        assertEquals(1, result.size());
        assertTrue(result.getFirst().equals(OTHER_POSITIONS.getFirst(), ERROR));
    }

    /**
     * Curvilinear positions replace ECEF ones.
     */
    @Test
    void positions_whenCalledLast_replacesEcefPositions() {
        final var averager = PositionAverager.builder()
                .ecefPositions(toEcef(OTHER_POSITIONS))
                .positions(POSITIONS)
                .build();

        assertEquals(POSITIONS, averager.getPositions());
    }

    /**
     * Each call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = PositionAverager.builder().positions(POSITIONS);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Invalid values are only rejected when building.
     */
    @Test
    void build_whenAValueIsInvalid_throwsIllegalArgumentException() {
        final var builders = List.of(
                PositionAverager.builder().positions(null),
                PositionAverager.builder().ecefPositions(null),
                PositionAverager.builder().weights(new double[]{-1.0}),
                PositionAverager.builder().method(null),
                PositionAverager.builder().geodesic(null),
                PositionAverager.builder().tolerance(0.0),
                PositionAverager.builder().maxIterations(0),
                PositionAverager.builder().weights(WEIGHTS).positions(OTHER_POSITIONS));

        for (final var builder : builders) {
            assertThrows(IllegalArgumentException.class, builder::build);
        }
    }

    /**
     * Converts positions to ECEF coordinates.
     *
     * @param positions positions to be converted.
     * @return ECEF positions.
     */
    private static List<ECEFPosition> toEcef(final List<NEDPosition> positions) {
        return positions.stream().map(position -> {
            final var result = new ECEFPosition();
            NEDtoECEFPositionConverter.convertNEDtoECEF(position, result);
            return result;
        }).toList();
    }
}
