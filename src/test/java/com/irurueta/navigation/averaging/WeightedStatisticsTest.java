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
import com.irurueta.algebra.WrongSizeException;
import org.junit.jupiter.api.Test;

import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link WeightedStatistics}.
 */
class WeightedStatisticsTest {

    /**
     * Tolerance for floating point comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Number of rows and columns of a covariance.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Unit weights.
     */
    private static final double[] UNIT_WEIGHTS = {1.0, 1.0, 1.0, 1.0, 1.0};

    /**
     * Weights of the hand computed case.
     */
    private static final double[] WEIGHTS = {1.0, 3.0};

    /**
     * First components of the hand computed case.
     */
    private static final double[] A = {2.0, -2.0};

    /**
     * Second components of the hand computed case.
     */
    private static final double[] B = {4.0, 0.0};

    /**
     * Third components of the hand computed case.
     */
    private static final double[] C = {0.0, 4.0};

    /**
     * Population covariance of the hand computed case, by rows.
     */
    private static final double[][] EXPECTED = {{4.0, 2.0, -6.0}, {2.0, 4.0, 0.0}, {-6.0, 0.0, 12.0}};

    /**
     * Sum of the weights of the hand computed case.
     */
    private static final double TOTAL_WEIGHT = 4.0;

    /**
     * Unbiased normalization of the hand computed case: 4 - 10 / 4.
     */
    private static final double UNBIASED_NORMALIZATION = 1.5;

    /**
     * Covariance of the mean factor of the hand computed case: 10 / 16.
     */
    private static final double MEAN_FACTOR = 0.625;

    /**
     * Weighted mean of the first components of the hand computed case.
     */
    private static final double MEAN_A = -1.0;

    /**
     * Integer weights.
     */
    private static final double[] INTEGER_WEIGHTS = {2.0, 3.0, 1.0};

    /**
     * Samples having integer weights, one array per component.
     */
    private static final double[][] SAMPLES = {{1.5, -2.0, 7.0}, {0.5, 3.0, -1.0}, {-4.0, 2.5, 6.0}};

    /**
     * The previous samples repeated as many times as their weights, one array per component.
     */
    private static final double[][] REPEATED_SAMPLES = {
            {1.5, 1.5, -2.0, -2.0, -2.0, 7.0},
            {0.5, 0.5, 3.0, 3.0, 3.0, -1.0},
            {-4.0, -4.0, 2.5, 2.5, 2.5, 6.0}};

    /**
     * A weight that is not exactly representable in binary.
     */
    private static final double SINGLE_WEIGHT = 0.1;

    /**
     * A non-zero residual.
     */
    private static final double[] RESIDUAL = {123.456};

    /**
     * Unit weights give the number of samples as population normalization.
     */
    @Test
    void normalization_whenUnitWeightsAndPopulation_returnsNumberOfSamples() {
        assertEquals(UNIT_WEIGHTS.length, WeightedStatistics.normalization(UNIT_WEIGHTS, false), ABSOLUTE_ERROR);
    }

    /**
     * Unit weights give the number of samples minus one as unbiased normalization.
     */
    @Test
    void normalization_whenUnitWeightsAndUnbiased_returnsNumberOfSamplesMinusOne() {
        assertEquals(UNIT_WEIGHTS.length - 1, WeightedStatistics.normalization(UNIT_WEIGHTS, true), ABSOLUTE_ERROR);
    }

    /**
     * Different weights give the hand computed normalizations.
     */
    @Test
    void normalization_whenDifferentWeights_returnsExpectedValue() {
        assertEquals(TOTAL_WEIGHT, WeightedStatistics.normalization(WEIGHTS, false), ABSOLUTE_ERROR);
        assertEquals(UNBIASED_NORMALIZATION, WeightedStatistics.normalization(WEIGHTS, true), ABSOLUTE_ERROR);
    }

    /**
     * A single sample has an unbiased normalization that is exactly zero.
     */
    @Test
    void normalization_whenOneSampleAndUnbiased_returnsZero() {
        assertEquals(0.0, WeightedStatistics.normalization(new double[]{SINGLE_WEIGHT}, true));
    }

    /**
     * Unit weights give the inverse of the number of samples.
     */
    @Test
    void meanFactor_whenUnitWeights_returnsInverseOfNumberOfSamples() {
        assertEquals(1.0 / UNIT_WEIGHTS.length, WeightedStatistics.meanFactor(UNIT_WEIGHTS), ABSOLUTE_ERROR);
    }

    /**
     * Different weights give the hand computed factor.
     */
    @Test
    void meanFactor_whenDifferentWeights_returnsExpectedValue() {
        assertEquals(MEAN_FACTOR, WeightedStatistics.meanFactor(WEIGHTS), ABSOLUTE_ERROR);
    }

    /**
     * Different weights give the hand computed mean.
     */
    @Test
    void mean_whenDifferentWeights_returnsExpectedValue() {
        assertEquals(MEAN_A, WeightedStatistics.mean(A, WEIGHTS), ABSOLUTE_ERROR);
    }

    /**
     * Integer weights give the same mean as repeated samples.
     */
    @Test
    void mean_whenIntegerWeights_equalsMeanOfRepeatedSamples() {
        for (var i = 0; i < DIMENSIONS; i++) {
            assertEquals(WeightedStatistics.mean(REPEATED_SAMPLES[i], ones(REPEATED_SAMPLES[i].length)),
                    WeightedStatistics.mean(SAMPLES[i], INTEGER_WEIGHTS), ABSOLUTE_ERROR);
        }
    }

    /**
     * The population covariance of a hand computed case is obtained.
     */
    @Test
    void covariance_whenPopulation_returnsExpectedValue() {
        final var result = WeightedStatistics.covariance(A, B, C, WEIGHTS, false);

        assertCovariance(1.0, result);
    }

    /**
     * The unbiased covariance of a hand computed case is obtained.
     */
    @Test
    void covariance_whenUnbiased_returnsExpectedValue() {
        final var result = WeightedStatistics.covariance(A, B, C, WEIGHTS, true);

        assertCovariance(TOTAL_WEIGHT / UNBIASED_NORMALIZATION, result);
    }

    /**
     * Integer weights give the same population covariance as repeated samples.
     */
    @Test
    void covariance_whenIntegerWeights_equalsCovarianceOfRepeatedSamples() {
        final var expected = WeightedStatistics.covariance(REPEATED_SAMPLES[0], REPEATED_SAMPLES[1],
                REPEATED_SAMPLES[2], ones(REPEATED_SAMPLES[0].length), false);

        final var result = WeightedStatistics.covariance(SAMPLES[0], SAMPLES[1], SAMPLES[2], INTEGER_WEIGHTS, false);

        assertTrue(expected.equals(result, ABSOLUTE_ERROR));
    }

    /**
     * A single sample with a non-zero residual gives a zero unbiased covariance.
     */
    @Test
    void covariance_whenOneSampleAndUnbiased_returnsZeroMatrix() throws WrongSizeException {
        final var result = WeightedStatistics.covariance(RESIDUAL, RESIDUAL, RESIDUAL, new double[]{SINGLE_WEIGHT},
                true);

        assertEquals(new Matrix(DIMENSIONS, DIMENSIONS), result);
    }

    /**
     * A single sample, whose residual respect to its own mean is zero, gives a zero population covariance.
     */
    @Test
    void covariance_whenOneCenteredSampleAndPopulation_returnsZeroMatrix()
            throws WrongSizeException {
        final var residual = new double[]{0.0};

        final var result = WeightedStatistics.covariance(residual, residual, residual, new double[]{SINGLE_WEIGHT},
                false);

        assertEquals(new Matrix(DIMENSIONS, DIMENSIONS), result);
    }

    /**
     * The covariance is exactly symmetric.
     */
    @Test
    void covariance_whenComputed_returnsExactlySymmetricMatrix() {
        final var result = WeightedStatistics.covariance(SAMPLES[0], SAMPLES[1], SAMPLES[2], INTEGER_WEIGHTS, true);

        for (var row = 0; row < DIMENSIONS; row++) {
            for (var column = 0; column < DIMENSIONS; column++) {
                assertEquals(result.getElementAt(row, column), result.getElementAt(column, row));
            }
        }
    }

    /**
     * Checks that a covariance matches the scaled population covariance of the hand computed case.
     *
     * @param scale  factor applied to the expected population covariance.
     * @param result covariance to be checked.
     */
    private static void assertCovariance(final double scale, final Matrix result) {
        assertEquals(DIMENSIONS, result.getRows());
        assertEquals(DIMENSIONS, result.getColumns());
        for (var row = 0; row < DIMENSIONS; row++) {
            for (var column = 0; column < DIMENSIONS; column++) {
                assertEquals(scale * EXPECTED[row][column], result.getElementAt(row, column), ABSOLUTE_ERROR);
            }
        }
    }

    /**
     * Creates unit weights.
     *
     * @param length number of weights.
     * @return an array filled with ones.
     */
    private static double[] ones(final int length) {
        final var result = new double[length];
        Arrays.fill(result, 1.0);
        return result;
    }
}
