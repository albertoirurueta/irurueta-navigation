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
package com.irurueta.navigation.clustering;

import com.irurueta.navigation.averaging.PositionAccumulator;
import com.irurueta.navigation.averaging.PositionAverager;
import com.irurueta.navigation.averaging.PositionAveragingException;
import com.irurueta.navigation.averaging.PositionAveragingMethod;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import org.junit.jupiter.api.Test;

import java.util.List;

import static com.irurueta.navigation.clustering.ClusterTestData.degrees;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PositionCluster}.
 */
class PositionClusterTest {

    /**
     * Positions of a cluster.
     */
    private static final List<NEDPosition> POSITIONS = List.of(
            degrees(41.39, 2.17, 12.0), degrees(41.40, 2.18, 20.0), degrees(41.41, 2.16, 15.0));

    /**
     * Positions whose average is undefined.
     */
    private static final List<NEDPosition> ANTIPODAL = List.of(degrees(0.0, 0.0, 0.0), degrees(0.0, 180.0, 0.0));

    /**
     * Smallest coordinates of the bounds.
     */
    private static final ECEFPosition MIN_BOUND = new ECEFPosition(1.0, 2.0, 3.0);

    /**
     * Largest coordinates of the bounds.
     */
    private static final ECEFPosition MAX_BOUND = new ECEFPosition(4.0, 5.0, 6.0);

    /**
     * A summary of an accumulator has its surface results.
     */
    @Test
    void fromAccumulator_whenAverageDefined_hasSurfaceResults() throws PositionAveragingException {
        final var accumulator = accumulate(POSITIONS);

        final var cluster = PositionCluster.fromAccumulator(accumulator, MIN_BOUND, MAX_BOUND);

        assertEquals(accumulator.getCount(), cluster.getCount());
        assertEquals(accumulator.getSumOfWeights(), cluster.getSumOfWeights());
        assertEquals(accumulator.getMeanResultantLength(), cluster.getMeanResultantLength());
        assertTrue(cluster.isAverageDefined());
        assertFalse(cluster.isExact());
        assertEquals(accumulator.getAveragePosition(), cluster.getAveragePosition());
        assertEquals(accumulator.getAverageEcefPosition(), cluster.getAverageEcefPosition());
        assertEquals(accumulator.getCovariance(), cluster.getCovariance());
        assertEquals(accumulator.getAverageCovariance(), cluster.getAverageCovariance());
        assertEquals(accumulator.getCovariance(), cluster.getPositionWithCovariance().getNedCovariance());
        assertEquals(accumulator.getAverageCovariance(),
                cluster.getPositionWithAverageCovariance().getNedCovariance());
        assertEquals(MIN_BOUND, cluster.getMinEcefBound());
        assertEquals(MAX_BOUND, cluster.getMaxEcefBound());
    }

    /**
     * A summary of an accumulator whose average is undefined keeps its counts.
     */
    @Test
    void fromAccumulator_whenAverageUndefined_returnsNullResults() {
        final var cluster = PositionCluster.fromAccumulator(accumulate(ANTIPODAL), MIN_BOUND, MAX_BOUND);

        assertUndefined(cluster);
        assertFalse(cluster.isExact());
    }

    /**
     * A summary of an averager has its results.
     */
    @Test
    void fromAverager_whenEstimated_hasExactResults() throws Exception {
        final var averager = PositionAverager.builder().positions(POSITIONS)
                .method(PositionAveragingMethod.GEODESIC).build();
        averager.estimate();

        final var cluster = PositionCluster.fromAverager(averager, accumulate(POSITIONS), MIN_BOUND, MAX_BOUND);

        assertEquals(POSITIONS.size(), cluster.getCount());
        assertEquals(POSITIONS.size(), cluster.getSumOfWeights());
        assertEquals(averager.getMeanResultantLength(), cluster.getMeanResultantLength());
        assertTrue(cluster.isAverageDefined());
        assertTrue(cluster.isExact());
        assertEquals(averager.getAveragePosition(), cluster.getAveragePosition());
        assertEquals(averager.getAverageEcefPosition(), cluster.getAverageEcefPosition());
        assertEquals(averager.getCovariance(), cluster.getCovariance());
        assertEquals(averager.getAverageCovariance(), cluster.getAverageCovariance());
        assertEquals(averager.getCovariance(), cluster.getPositionWithCovariance().getNedCovariance());
        assertEquals(MIN_BOUND, cluster.getMinEcefBound());
        assertEquals(MAX_BOUND, cluster.getMaxEcefBound());
    }

    /**
     * A summary of an averager whose estimation failed keeps the counts.
     */
    @Test
    void fromAverager_whenEstimationFailed_returnsNullResults() {
        final var averager = PositionAverager.builder().positions(ANTIPODAL).method(PositionAveragingMethod.ECEF)
                .build();
        assertThrows(PositionAveragingException.class, averager::estimate);

        final var cluster = PositionCluster.fromAverager(averager, accumulate(ANTIPODAL), MIN_BOUND, MAX_BOUND);

        assertUndefined(cluster);
        assertTrue(cluster.isExact());
    }

    /**
     * Modifying what is given or returned does not modify the summary.
     */
    @Test
    void getAveragePosition_whenReturnedValuesModified_summaryDoesNotChange() {
        final var accumulator = accumulate(POSITIONS);
        final var min = new ECEFPosition(MIN_BOUND);
        final var max = new ECEFPosition(MAX_BOUND);
        final var cluster = PositionCluster.fromAccumulator(accumulator, min, max);
        final var position = cluster.getAveragePosition();
        final var covariance = cluster.getCovariance();

        min.setX(0.0);
        max.setX(0.0);
        accumulator.add(degrees(0.0, 0.0, 0.0));
        cluster.getAveragePosition().setLatitude(0.0);
        cluster.getAverageEcefPosition().setX(0.0);
        cluster.getCovariance().initialize(0.0);
        cluster.getAverageCovariance().initialize(0.0);
        cluster.getMinEcefBound().setX(0.0);
        cluster.getMaxEcefBound().setX(0.0);

        assertEquals(POSITIONS.size(), cluster.getCount());
        assertEquals(MIN_BOUND, cluster.getMinEcefBound());
        assertEquals(MAX_BOUND, cluster.getMaxEcefBound());
        assertNotSame(position, cluster.getAveragePosition());
        assertEquals(position, cluster.getAveragePosition());
        assertEquals(covariance, cluster.getCovariance());
    }

    /**
     * Accumulates positions with unit weight.
     *
     * @param positions positions to be added.
     * @return a new accumulator.
     */
    private static PositionAccumulator accumulate(final List<NEDPosition> positions) {
        final var result = new PositionAccumulator();
        positions.forEach(result::add);
        return result;
    }

    /**
     * Checks that a summary has counts but no average.
     *
     * @param cluster summary of {@link #ANTIPODAL}.
     */
    private static void assertUndefined(final PositionCluster cluster) {
        assertEquals(ANTIPODAL.size(), cluster.getCount());
        assertEquals(ANTIPODAL.size(), cluster.getSumOfWeights());
        assertEquals(0.0, cluster.getMeanResultantLength(), 1e-12);
        assertFalse(cluster.isAverageDefined());
        assertNull(cluster.getAveragePosition());
        assertNull(cluster.getAverageEcefPosition());
        assertNull(cluster.getCovariance());
        assertNull(cluster.getAverageCovariance());
        assertNull(cluster.getPositionWithCovariance());
        assertNull(cluster.getPositionWithAverageCovariance());
        assertEquals(MIN_BOUND, cluster.getMinEcefBound());
        assertEquals(MAX_BOUND, cluster.getMaxEcefBound());
    }
}
