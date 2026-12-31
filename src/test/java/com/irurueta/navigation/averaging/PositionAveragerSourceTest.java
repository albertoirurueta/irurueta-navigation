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

import com.irurueta.algebra.Matrix;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Iterator;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link PositionAverager} over sources of positions that can be read again.
 */
class PositionAveragerSourceTest {

    /**
     * Seed of random generators.
     */
    private static final long SEED = 61L;

    /**
     * Number of random positions.
     */
    private static final int SIZE = 500;

    /**
     * Positions spread over hundreds of kilometers, so that the geodesic method needs several iterations.
     */
    private static final List<NEDPosition> POSITIONS = randomPositions();

    /**
     * Weights of the positions, some of which are zero.
     */
    private static final double[] WEIGHTS = randomWeights();

    /**
     * A list and a source of the same positions give bit-identical results.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenSourceWithoutWeights_matchesList(final PositionAveragingMethod method) throws Exception {
        final var expected = PositionAverager.builder().positions(POSITIONS).method(method).build();
        final var averager = PositionAverager.builder().positionSource(POSITIONS).method(method).build();

        expected.estimate();
        averager.estimate();

        assertSameResults(expected, averager);
    }

    /**
     * A list with weights and a weighted source give bit-identical results.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenWeightedSource_matchesList(final PositionAveragingMethod method) throws Exception {
        final var expected = PositionAverager.builder().positions(POSITIONS).weights(WEIGHTS).method(method)
                .unbiasedCovariance(false).build();
        final var averager = PositionAverager.builder().weightedPositionSource(weighted(POSITIONS, WEIGHTS))
                .method(method).unbiasedCovariance(false).build();

        expected.estimate();
        averager.estimate();

        assertSameResults(expected, averager);
    }

    /**
     * The source is iterated as many times as passes are reported.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenSource_iteratesItOncePerPass(final PositionAveragingMethod method) throws Exception {
        final Iterable<NEDPosition> source = mock();
        when(source.iterator()).thenAnswer(invocation -> POSITIONS.iterator());
        final var averager = PositionAverager.builder().positionSource(source).method(method).build();
        assertEquals(0, averager.getPasses());

        averager.estimate();

        final var passes = method == PositionAveragingMethod.GEODESIC ? averager.getIterations() + 1 : 2;
        assertEquals(passes, averager.getPasses());
        verify(source, times(passes)).iterator();
    }

    /**
     * A single effective position needs one pass and is copied.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenSingleEffectivePosition_makesOnePass(final PositionAveragingMethod method) throws Exception {
        final var position = new NEDPosition(0.5, 0.25, 10.0);
        final var expected = new NEDPosition(position);
        final Iterable<WeightedPosition> source = mock();
        when(source.iterator()).thenAnswer(invocation -> List.of(new WeightedPosition(new NEDPosition(), 0.0),
                new WeightedPosition(position, 2.0)).iterator());
        final var averager = PositionAverager.builder().weightedPositionSource(source).method(method).build();

        averager.estimate();
        position.setHeight(20.0);

        assertEquals(1, averager.getPasses());
        assertEquals(expected, averager.getAveragePosition());
        verify(source).iterator();
    }

    /**
     * A source may reuse one position instance.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenSourceReusesInstance_matchesList(final PositionAveragingMethod method) throws Exception {
        final var reused = new NEDPosition();
        final Iterable<NEDPosition> source = () -> {
            final var iterator = POSITIONS.iterator();
            return new Iterator<>() {
                @Override
                public boolean hasNext() {
                    return iterator.hasNext();
                }

                @Override
                public NEDPosition next() {
                    reused.copyFrom(iterator.next());
                    return reused;
                }
            };
        };
        final var expected = PositionAverager.builder().positions(POSITIONS).method(method).build();
        final var averager = PositionAverager.builder().positionSource(source).method(method).build();

        expected.estimate();
        averager.estimate();

        assertSameResults(expected, averager);
    }

    /**
     * Very unequal weights do not cancel the unbiased normalization: with two positions the unbiased covariance is half
     * the outer product of their offset, whatever the weights.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenWeightsAreVeryUnequal_keepsUnbiasedCovariance(final PositionAveragingMethod method)
            throws Exception {
        final var positions = List.of(new NEDPosition(0.5, 0.25, 0.0), new NEDPosition(0.5001, 0.25, 10.0));
        final var expected = PositionAverager.builder().positions(positions).method(method).build();
        final var averager = PositionAverager.builder().positions(positions).weights(new double[]{1.0, 1e-20})
                .method(method).build();

        expected.estimate();
        averager.estimate();

        // the trace does not depend on the axes, which are located at different positions for the ECEF method
        final var trace = trace(expected.getCovariance());
        assertEquals(trace, trace(averager.getCovariance()), 1e-6 * trace);
    }

    /**
     * Each input replaces the others, and sources have no positions nor weights.
     */
    @Test
    void setPositionSource_whenOtherInputsAreSet_replacesThem() throws Exception {
        final var ecefPositions = List.of(toEcef(POSITIONS.getFirst()));
        final var averager = new PositionAverager();
        averager.setPositions(POSITIONS);
        averager.setWeights(WEIGHTS);

        averager.setPositionSource(POSITIONS.subList(0, 2));

        assertTrue(averager.isReady());
        assertNull(averager.getPositions());
        assertNull(averager.getWeights());
        averager.setWeights(null);
        assertThrows(IllegalArgumentException.class, () -> averager.setWeights(new double[]{1.0, 2.0}));

        averager.setWeightedPositionSource(weighted(POSITIONS.subList(0, 3), WEIGHTS));
        averager.estimate();
        assertNull(averager.getPositions());

        averager.setPositions(POSITIONS.subList(0, 2));
        averager.setWeights(new double[]{1.0, 2.0});
        assertEquals(2, averager.getPositions().size());

        averager.setWeightedPositionSource(weighted(POSITIONS, WEIGHTS));
        assertNull(averager.getPositions());
        assertNull(averager.getWeights());

        averager.setEcefPositions(ecefPositions);
        assertEquals(1, averager.getPositions().size());
        averager.estimate();
        assertEquals(1, averager.getPasses());
    }

    /**
     * Null sources are rejected and previous inputs are kept.
     */
    @Test
    void setPositionSource_whenNull_throwsIllegalArgumentException() {
        final var averager = new PositionAverager();
        averager.setPositions(POSITIONS);

        assertThrows(IllegalArgumentException.class, () -> averager.setPositionSource(null));
        assertThrows(IllegalArgumentException.class, () -> averager.setWeightedPositionSource(null));
        assertEquals(POSITIONS, averager.getPositions());
    }

    /**
     * In the builder the last input wins.
     */
    @Test
    void build_whenSeveralInputs_usesTheLastOne() {
        final var ecefPositions = List.of(toEcef(POSITIONS.getFirst()));
        final var builder = PositionAverager.builder();

        assertNull(builder.positions(POSITIONS).positionSource(POSITIONS).build().getPositions());
        assertNull(builder.ecefPositions(ecefPositions).weightedPositionSource(weighted(POSITIONS, WEIGHTS)).build()
                .getPositions());
        assertEquals(POSITIONS, builder.positionSource(POSITIONS).positions(POSITIONS).build().getPositions());
        assertEquals(1, builder.weightedPositionSource(weighted(POSITIONS, WEIGHTS)).ecefPositions(ecefPositions)
                .build().getPositions().size());
    }

    /**
     * The builder rejects weights together with a source, whatever the order of the calls.
     */
    @Test
    void build_whenSourceAndWeights_throwsIllegalArgumentException() {
        final var first = PositionAverager.builder().weights(WEIGHTS).positionSource(POSITIONS);
        final var second = PositionAverager.builder().weightedPositionSource(weighted(POSITIONS, WEIGHTS))
                .weights(WEIGHTS);

        assertThrows(IllegalArgumentException.class, first::build);
        assertThrows(IllegalArgumentException.class, second::build);
        assertNotNull(PositionAverager.builder().positionSource(POSITIONS).weights(null).build());
    }

    /**
     * Invalid positions of a source make the estimation fail.
     */
    @Test
    void estimate_whenSourceHasInvalidPositions_throwsIllegalArgumentException() {
        final var valid = new NEDPosition(0.5, 0.25, 10.0);
        final var invalid = Arrays.asList(null, new NEDPosition(Double.NaN, 0.0, 0.0),
                new NEDPosition(0.0, Double.POSITIVE_INFINITY, 0.0), new NEDPosition(0.0, 0.0, Double.NaN),
                new NEDPosition(1.6, 0.0, 0.0));

        for (final var position : invalid) {
            final var averager = new PositionAverager();
            averager.setPositionSource(Arrays.asList(valid, position));
            assertThrows(IllegalArgumentException.class, averager::estimate);
            assertNull(averager.getAveragePosition());
        }
    }

    /**
     * Invalid elements of a weighted source make the estimation fail, even with zero weight.
     */
    @Test
    void estimate_whenSourceHasInvalidElements_throwsIllegalArgumentException() {
        final var valid = new WeightedPosition(new NEDPosition(0.5, 0.25, 10.0), Double.MAX_VALUE);
        final var invalid = Arrays.asList(null, new WeightedPosition(null, 1.0),
                new WeightedPosition(new NEDPosition(1.6, 0.0, 0.0), 0.0),
                new WeightedPosition(new NEDPosition(), -1.0), new WeightedPosition(new NEDPosition(), Double.NaN),
                new WeightedPosition(new NEDPosition(), Double.MAX_VALUE));

        for (final var sample : invalid) {
            final var averager = new PositionAverager();
            averager.setWeightedPositionSource(Arrays.asList(valid, sample));
            assertThrows(IllegalArgumentException.class, averager::estimate);
        }
    }

    /**
     * A source without positions of non-zero weight makes the estimation fail.
     */
    @Test
    void estimate_whenSourceIsEmpty_throwsPositionAveragingException() {
        final var averager = new PositionAverager();
        averager.setPositionSource(Collections.emptyList());
        assertTrue(averager.isReady());
        assertThrows(PositionAveragingException.class, averager::estimate);

        averager.setWeightedPositionSource(List.of(new WeightedPosition(new NEDPosition(), 0.0)));
        assertThrows(PositionAveragingException.class, averager::estimate);
        assertEquals(0, averager.getPasses());
    }

    /**
     * A source returning a different number of positions or weights on a later pass makes the estimation fail.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenSourceChangesBetweenPasses_throwsPositionAveragingException(
            final PositionAveragingMethod method) {
        final var position = new NEDPosition(0.5, 0.25, 10.0);
        final var other = new NEDPosition(0.51, 0.25, 10.0);
        final var first = List.of(new WeightedPosition(position, 1.0), new WeightedPosition(other, 1.0));
        final var changes = List.of(List.<WeightedPosition>of(),
                List.of(new WeightedPosition(position, 2.0)),
                List.of(new WeightedPosition(position, 1.0), new WeightedPosition(other, 2.0)));

        for (final var change : changes) {
            final Iterable<WeightedPosition> source = mock();
            when(source.iterator()).thenReturn(first.iterator(), change.iterator());
            final var averager = PositionAverager.builder().weightedPositionSource(source).method(method).build();

            assertThrows(PositionAveragingException.class, averager::estimate);
            assertFalse(averager.getCovariance(null));
        }
    }

    /**
     * Checks that all results of two estimations are bit-identical.
     *
     * @param expected expected results.
     * @param actual   actual results.
     * @throws Exception if results cannot be obtained.
     */
    private static void assertSameResults(final PositionAverager expected, final PositionAverager actual)
            throws Exception {
        assertEquals(expected.getAveragePosition(), actual.getAveragePosition());
        assertEquals(expected.getAverageEcefPosition(), actual.getAverageEcefPosition());
        final var position = new NEDPosition();
        assertTrue(actual.getAveragePosition(position));
        assertEquals(expected.getAveragePosition(), position);
        final var ecefPosition = new ECEFPosition();
        assertTrue(actual.getAverageEcefPosition(ecefPosition));
        assertEquals(expected.getAverageEcefPosition(), ecefPosition);
        assertEquals(expected.getMeanResultantLength(), actual.getMeanResultantLength());
        assertEquals(expected.getIterations(), actual.getIterations());
        assertEquals(expected.getPasses(), actual.getPasses());
        assertEquals(expected.getMaxDistance(), actual.getMaxDistance());
        assertEquals(expected.getMaxDistanceAsDistance(), actual.getMaxDistanceAsDistance());
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertEquals(expected.getEcefCovariance(), actual.getEcefCovariance());
        assertEquals(expected.getAverageCovariance(), actual.getAverageCovariance());
        assertEquals(expected.getCurvilinearCovariance(), actual.getCurvilinearCovariance());
        assertEquals(expected.getAccuracy3D().getCovarianceMatrix(), actual.getAccuracy3D().getCovarianceMatrix());
        assertArrayEquals(
                new double[]{expected.getHorizontalAccuracy().getSmallestAccuracyMeters(),
                    expected.getHorizontalAccuracy().getLargestAccuracyMeters()},
                new double[]{actual.getHorizontalAccuracy().getSmallestAccuracyMeters(),
                    actual.getHorizontalAccuracy().getLargestAccuracyMeters()});
        assertEquals(expected.getPositionWithCovariance().getNedCovariance(),
                actual.getPositionWithCovariance().getNedCovariance());
        assertEquals(expected.getPositionWithAverageCovariance().getNedCovariance(),
                actual.getPositionWithAverageCovariance().getNedCovariance());
        assertEquals(expected.getPositionWithAverageCovariance().getNedPosition(),
                actual.getPositionWithAverageCovariance().getNedPosition());
    }

    /**
     * Gets the trace of a covariance.
     *
     * @param covariance 3x3 matrix.
     * @return the sum of its diagonal elements.
     */
    private static double trace(final Matrix covariance) {
        return covariance.getElementAt(0, 0) + covariance.getElementAt(1, 1) + covariance.getElementAt(2, 2);
    }

    /**
     * Creates a source of weighted positions.
     *
     * @param positions positions.
     * @param weights   weights, at least as many as positions.
     * @return the weighted positions.
     */
    private static List<WeightedPosition> weighted(final List<NEDPosition> positions, final double[] weights) {
        final var result = new ArrayList<WeightedPosition>(positions.size());
        for (var i = 0; i < positions.size(); i++) {
            result.add(new WeightedPosition(positions.get(i), weights[i]));
        }
        return result;
    }

    /**
     * Converts a position to ECEF coordinates.
     *
     * @param position position to be converted.
     * @return a new ECEF position.
     */
    private static ECEFPosition toEcef(final NEDPosition position) {
        final var result = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, result);
        return result;
    }

    /**
     * Creates random positions.
     *
     * @return the positions.
     */
    private static List<NEDPosition> randomPositions() {
        final var randomizer = new UniformRandomizer(new Random(SEED));
        final var result = new ArrayList<NEDPosition>(SIZE);
        for (var i = 0; i < SIZE; i++) {
            result.add(new NEDPosition(randomizer.nextDouble(0.6, 0.75), randomizer.nextDouble(-0.1, 0.1),
                    randomizer.nextDouble(0.0, 1000.0)));
        }
        return Collections.unmodifiableList(result);
    }

    /**
     * Creates random weights, one out of ten being zero.
     *
     * @return the weights.
     */
    private static double[] randomWeights() {
        final var randomizer = new UniformRandomizer(new Random(SEED + 1));
        final var result = new double[SIZE];
        for (var i = 0; i < SIZE; i++) {
            result[i] = i % 10 == 0 ? 0.0 : randomizer.nextDouble(0.1, 10.0);
        }
        return result;
    }
}
