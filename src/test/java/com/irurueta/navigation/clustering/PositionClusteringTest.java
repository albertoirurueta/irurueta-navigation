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
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Random;

import static com.irurueta.navigation.clustering.ClusterTestData.degrees;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests for {@link PositionClustering}.
 */
class PositionClusteringTest {

    /**
     * Seed of random generators.
     */
    private static final long SEED = 61L;

    /**
     * Number of queries of nearest clusters.
     */
    private static final int QUERIES = 200;

    /**
     * The given values are returned.
     */
    @Test
    void constructor_whenCalled_returnsValues() {
        final var global = cluster(5, 1.0, degrees(10.0, 10.0, 0.0));

        final var result = new PositionClustering(List.of(), 3, 1.5, global);

        assertEquals(List.of(), result.getClusters());
        assertEquals(3, result.getNoiseCount());
        assertEquals(1.5, result.getNoiseSumOfWeights());
        assertSame(global, result.getGlobal());
        assertNull(new PositionClustering(List.of(), 0, 0.0, null).getGlobal());
    }

    /**
     * Clusters are sorted by count, then by sum of weights, then by the coordinates of their average, with undefined
     * averages last.
     */
    @Test
    void getClusters_whenTied_areSorted() {
        final var largest = cluster(3, 1.0, degrees(0.0, 80.0, 0.0));
        final var heavy = cluster(2, 5.0, degrees(0.0, 80.0, 0.0));
        // on the equator the average x decreases away from longitude 0, and y has the sign of the longitude
        final var smallX = cluster(2, 1.0, degrees(0.0, 30.0, 0.0));
        final var smallY = cluster(2, 1.0, degrees(0.0, -20.0, 0.0));
        final var largeY = cluster(2, 1.0, degrees(0.0, 20.0, 0.0));
        final var smallZ = cluster(2, 1.0, degrees(-10.0, 0.0, 0.0));
        final var largeZ = cluster(2, 1.0, degrees(10.0, 0.0, 0.0));
        final var undefined = undefinedCluster(new ECEFPosition(1.0, 0.0, 0.0));
        final var otherUndefined = undefinedCluster(new ECEFPosition(2.0, 0.0, 0.0));
        final var expected = List.of(largest, heavy, smallX, smallY, largeY, smallZ, largeZ, undefined,
                otherUndefined);

        for (var i = 0; i < expected.size(); i++) {
            final var result = new PositionClustering(ClusterTestData.shuffled(expected, SEED + i), 0, 0.0, null);

            assertEquals(expected, result.getClusters());
        }
    }

    /**
     * Neither the returned list nor the given one can modify the result.
     */
    @Test
    void getClusters_whenModified_resultDoesNotChange() {
        final var cluster = cluster(1, 1.0, degrees(0.0, 0.0, 0.0));
        final var clusters = new ArrayList<>(List.of(cluster));
        final var result = new PositionClustering(clusters, 0, 0.0, null);

        clusters.clear();
        final var returned = result.getClusters();

        assertEquals(List.of(cluster), returned);
        assertThrows(UnsupportedOperationException.class, returned::clear);
    }

    /**
     * The nearest cluster is the one found by a scan, with and without the tree.
     */
    @ParameterizedTest
    @ValueSource(ints = {0, 1, 2, 3, 50})
    void nearestCluster_whenCompared_matchesScan(final int size) {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var clusters = new ArrayList<PositionCluster>();
        for (var i = 0; i < size; i++) {
            clusters.add(cluster(1, 1.0, randomPosition(randomizer)));
        }
        final var result = new PositionClustering(clusters, 0, 0.0, null);

        for (var i = 0; i < QUERIES; i++) {
            final var position = randomPosition(randomizer);
            final var ecefPosition = new ECEFPosition();
            NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecefPosition);
            final var expected = clusters.stream()
                    .min(Comparator.comparingDouble(
                            c -> c.getAverageEcefPosition().getPosition().distanceTo(ecefPosition.getPosition())))
                    .orElse(null);

            assertSame(expected, result.nearestCluster(position));
            assertSame(expected, result.nearestCluster(ecefPosition));
        }
    }

    /**
     * Clusters without average are not candidates.
     */
    @Test
    void nearestCluster_whenAverageUndefined_skipsCluster() {
        final var undefined = undefinedCluster(new ECEFPosition());
        final var defined = cluster(1, 1.0, degrees(45.0, 45.0, 0.0));

        assertNull(new PositionClustering(List.of(undefined), 0, 0.0, null).nearestCluster(degrees(0.0, 0.0, 0.0)));
        assertSame(defined, new PositionClustering(List.of(undefined, defined), 0, 0.0, null)
                .nearestCluster(degrees(0.0, 0.0, 0.0)));
    }

    /**
     * Invalid positions are rejected.
     */
    @Test
    void nearestCluster_whenPositionInvalid_throwsIllegalArgumentException() {
        final var result = new PositionClustering(List.of(), 0, 0.0, null);
        final var invalidPositions = List.of(
                new NEDPosition(Double.NaN, 0.0, 0.0), new NEDPosition(0.0, Double.NaN, 0.0),
                new NEDPosition(0.0, 0.0, Double.POSITIVE_INFINITY), new NEDPosition(Math.PI, 0.0, 0.0));
        final var invalidEcefPosition = new ECEFPosition(Double.NaN, 0.0, 0.0);

        for (final var position : invalidPositions) {
            assertThrows(IllegalArgumentException.class, () -> result.nearestCluster(position));
        }
        assertThrows(IllegalArgumentException.class, () -> result.nearestCluster((NEDPosition) null));
        assertThrows(IllegalArgumentException.class, () -> result.nearestCluster((ECEFPosition) null));
        assertThrows(IllegalArgumentException.class, () -> result.nearestCluster(invalidEcefPosition));
    }

    /**
     * Creates a random position.
     *
     * @param randomizer random generator.
     * @return a new position.
     */
    private static NEDPosition randomPosition(final UniformRandomizer randomizer) {
        return degrees(randomizer.nextDouble(-90.0, 90.0), randomizer.nextDouble(-180.0, 180.0),
                randomizer.nextDouble(0.0, 1000.0));
    }

    /**
     * Creates a summary of copies of one position.
     *
     * @param count    number of positions.
     * @param weight   weight of each position.
     * @param position position.
     * @return a new summary.
     */
    private static PositionCluster cluster(final int count, final double weight, final NEDPosition position) {
        final var accumulator = new PositionAccumulator();
        for (var i = 0; i < count; i++) {
            accumulator.add(position, weight);
        }
        final var bound = new ECEFPosition();
        return PositionCluster.fromAccumulator(accumulator, bound, bound);
    }

    /**
     * Creates a summary of two antipodal positions, whose average is undefined.
     *
     * @param bound bounds of the summary.
     * @return a new summary.
     */
    private static PositionCluster undefinedCluster(final ECEFPosition bound) {
        final var accumulator = new PositionAccumulator();
        accumulator.add(degrees(0.0, 0.0, 0.0));
        accumulator.add(degrees(0.0, 180.0, 0.0));
        return PositionCluster.fromAccumulator(accumulator, bound, bound);
    }
}
