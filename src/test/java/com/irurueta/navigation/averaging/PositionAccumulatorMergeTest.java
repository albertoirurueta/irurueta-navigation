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
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PositionAccumulator#merge(PositionAccumulator)}.
 */
class PositionAccumulatorMergeTest {

    /**
     * Seed of random generators.
     */
    private static final long SEED = 61L;

    /**
     * Relative error of the merged results.
     */
    private static final double RELATIVE_ERROR = 1e-9;

    /**
     * Number of positions.
     */
    private static final int SAMPLES = 1000;

    /**
     * Number of random splits.
     */
    private static final int TRIALS = 20;

    /**
     * Smallest number of parts of a split.
     */
    private static final int MIN_PARTS = 2;

    /**
     * Largest number of parts of a split.
     */
    private static final int MAX_PARTS = 10;

    /**
     * Any split into parts merged in any order gives the result of a single accumulation.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void merge_whenSplitIntoParts_equalsSingleAccumulation(final boolean unbiased) throws Exception {
        final var random = new Random(SEED);
        final var samples = samples(random);
        final var expected = accumulate(samples);
        expected.setUnbiasedCovariance(unbiased);

        for (var trial = 0; trial < TRIALS; trial++) {
            final var size = MIN_PARTS + random.nextInt(MAX_PARTS - MIN_PARTS + 1);
            final var parts = new ArrayList<PositionAccumulator>(size);
            for (var i = 0; i < size; i++) {
                parts.add(new PositionAccumulator());
            }
            samples.forEach(sample -> parts.get(random.nextInt(size)).add(sample.position(), sample.weight()));
            Collections.shuffle(parts, random);

            final var result = new PositionAccumulator();
            result.setUnbiasedCovariance(unbiased);
            parts.forEach(result::merge);

            assertSameResults(expected, result);
        }
    }

    /**
     * Merging an empty accumulator changes nothing, and merging into an empty one copies the contents.
     */
    @Test
    void merge_whenOneSideIsEmpty_keepsOtherContents() throws Exception {
        final var expected = accumulate(samples(new Random(SEED)));
        final var accumulator = new PositionAccumulator(expected);

        accumulator.merge(new PositionAccumulator());

        assertSameResults(expected, accumulator);

        final var empty = new PositionAccumulator();
        empty.setUnbiasedCovariance(false);
        empty.merge(expected);

        assertFalse(empty.isUnbiasedCovariance());
        empty.setUnbiasedCovariance(true);
        assertSameResults(expected, empty);

        final var other = new PositionAccumulator();
        other.merge(new PositionAccumulator());
        assertTrue(other.isEmpty());
    }

    /**
     * Merging with itself equals adding every position twice.
     */
    @Test
    void merge_whenItself_equalsAddingPositionsTwice() throws Exception {
        final var samples = samples(new Random(SEED));
        final var expected = accumulate(samples);
        samples.forEach(sample -> expected.add(sample.position(), sample.weight()));
        final var accumulator = accumulate(samples);

        accumulator.merge(accumulator);

        assertSameResults(expected, accumulator);
    }

    /**
     * The merged accumulator is not modified.
     */
    @Test
    void merge_whenCalled_doesNotModifyArgument() throws Exception {
        final var samples = samples(new Random(SEED));
        final var argument = accumulate(samples.subList(0, SAMPLES / 2));
        final var copy = new PositionAccumulator(argument);
        final var accumulator = accumulate(samples.subList(SAMPLES / 2, SAMPLES));

        accumulator.merge(argument);

        assertSameResults(copy, argument);
    }

    /**
     * A null accumulator is rejected.
     */
    @Test
    void merge_whenNull_throwsIllegalArgumentException() {
        final var accumulator = new PositionAccumulator();

        assertThrows(IllegalArgumentException.class, () -> accumulator.merge(null));
    }

    /**
     * Checks that all results of two accumulators are the same within rounding error.
     *
     * @param expected expected results.
     * @param actual   actual results.
     * @throws Exception if results are undefined.
     */
    private static void assertSameResults(final PositionAccumulator expected, final PositionAccumulator actual)
            throws Exception {
        assertEquals(expected.getCount(), actual.getCount());
        assertEquals(expected.getSumOfWeights(), actual.getSumOfWeights(),
                RELATIVE_ERROR * expected.getSumOfWeights());
        assertEquals(expected.meanFactor(), actual.meanFactor(), RELATIVE_ERROR * expected.meanFactor());
        assertEquals(expected.normalization(), actual.normalization(), RELATIVE_ERROR * expected.normalization());
        assertEquals(expected.getMeanResultantLength(), actual.getMeanResultantLength(), RELATIVE_ERROR);
        assertSamePosition(expected.getCentroid(), actual.getCentroid());
        assertSamePosition(ecef(expected.getCentroidPosition()), ecef(actual.getCentroidPosition()));
        assertSamePosition(ecef(expected.getNVectorAveragePosition()), ecef(actual.getNVectorAveragePosition()));
        assertSamePosition(ecef(expected.getAveragePosition()), ecef(actual.getAveragePosition()));
        assertSamePosition(expected.getAverageEcefPosition(), actual.getAverageEcefPosition());
        assertRelative(expected.getEcefCovariance(), actual.getEcefCovariance());
        assertRelative(expected.getCentroidCovariance(), actual.getCentroidCovariance());
        assertRelative(expected.getCovariance(), actual.getCovariance());
        assertRelative(expected.getAverageCovariance(), actual.getAverageCovariance());
        assertRelative(expected.getPositionWithCovariance().getNedCovariance(),
                actual.getPositionWithCovariance().getNedCovariance());
        assertRelative(expected.getPositionWithAverageCovariance().getNedCovariance(),
                actual.getPositionWithAverageCovariance().getNedCovariance());
    }

    /**
     * Checks that two positions are the same within rounding error.
     *
     * @param expected expected position.
     * @param actual   actual position.
     */
    private static void assertSamePosition(final ECEFPosition expected, final ECEFPosition actual) {
        assertEquals(0.0, expected.getPosition().distanceTo(actual.getPosition()),
                RELATIVE_ERROR * expected.getNorm());
    }

    /**
     * Checks that two matrices are equal relative to the largest element of the expected one.
     *
     * @param expected expected matrix.
     * @param actual   actual matrix.
     */
    private static void assertRelative(final Matrix expected, final Matrix actual) {
        var largest = 0.0;
        for (var i = 0; i < expected.getRows() * expected.getColumns(); i++) {
            largest = Math.max(largest, Math.abs(expected.getElementAtIndex(i)));
        }
        assertTrue(expected.equals(actual, RELATIVE_ERROR * largest));
    }

    /**
     * Converts a position to ECEF coordinates.
     *
     * @param position position to be converted.
     * @return a new ECEF position.
     */
    private static ECEFPosition ecef(final NEDPosition position) {
        final var result = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, result);
        return result;
    }

    /**
     * Generates weighted positions spread over some kilometers, with correlated heights.
     *
     * @param random random generator.
     * @return the positions.
     */
    private static List<WeightedPosition> samples(final Random random) {
        final var result = new ArrayList<WeightedPosition>(SAMPLES);
        for (var i = 0; i < SAMPLES; i++) {
            final var north = random.nextGaussian();
            final var position = new NEDPosition(0.72 + 1e-3 * north, 0.04 + 1e-3 * random.nextGaussian(),
                    100.0 + 10.0 * north + 20.0 * random.nextGaussian());
            result.add(new WeightedPosition(position, 0.1 + random.nextDouble()));
        }
        return result;
    }

    /**
     * Accumulates weighted positions.
     *
     * @param samples positions to be accumulated.
     * @return a new accumulator.
     */
    private static PositionAccumulator accumulate(final List<WeightedPosition> samples) {
        final var result = new PositionAccumulator();
        samples.forEach(sample -> result.add(sample.position(), sample.weight()));
        return result;
    }
}
