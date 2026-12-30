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

/**
 * Weighted statistics used to average positions.
 * <p>
 * Weights are reliability weights, as defined in the weighted samples of the GNU Scientific Library: they express the
 * relative confidence in each sample, so only their ratios matter, and the unbiased normalization is
 * {@code W - sum(w^2) / W}, where {@code W} is the sum of the weights.
 * <p>
 * This is implemented here because the dependencies do not cover it: {@code MeasurementNoiseCovarianceEstimator} is
 * unweighted and only computes the population covariance, and {@code Point3D.centroid} is unweighted.
 * <p>
 * Arguments are not validated. Callers must provide arrays of the same length containing finite values, and weights
 * that are non-negative with a finite positive sum.
 *
 * @see <a href="https://www.gnu.org/software/gsl/doc/html/statistics.html#weighted-samples">GNU Scientific Library,
 * weighted samples</a>
 */
final class WeightedStatistics {

    /**
     * Number of components of each sample of a covariance.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Constructor. Prevents instantiation.
     */
    private WeightedStatistics() {
    }

    /**
     * Gets the divisor of the weighted sum of squares.
     *
     * @param weights  weights of the samples.
     * @param unbiased true to get the divisor of the unbiased estimator, false for the population one.
     * @return the sum of weights {@code W}, or {@code W - sum(w^2) / W} when unbiased. The latter is exactly zero when
     * only one weight is not zero.
     */
    static double normalization(final double[] weights, final boolean unbiased) {
        final var total = sum(weights);
        if (!unbiased) {
            return total;
        }

        // sum(w * (W - w)) / W equals W - sum(w^2) / W, without its cancellation error
        var result = 0.0;
        for (final var weight : weights) {
            result += weight / total * (total - weight);
        }
        return result;
    }

    /**
     * Gets the factor turning the covariance of a sample into the covariance of the weighted mean, which is valid for
     * independent samples.
     *
     * @param weights weights of the samples.
     * @return {@code sum(w^2) / W^2}.
     */
    static double meanFactor(final double[] weights) {
        final var total = sum(weights);
        var result = 0.0;
        for (final var weight : weights) {
            final var normalized = weight / total;
            result += normalized * normalized;
        }
        return result;
    }

    /**
     * Computes a weighted mean.
     *
     * @param values  values to be averaged.
     * @param weights weights of the values.
     * @return the weighted mean.
     */
    static double mean(final double[] values, final double[] weights) {
        var result = 0.0;
        for (var i = 0; i < values.length; i++) {
            result += weights[i] * values[i];
        }
        return result / sum(weights);
    }

    /**
     * Computes the weighted covariance {@code sum(w * d * d') / normalization} of the samples
     * {@code d = (a[i], b[i], c[i])}. The samples are residuals: they are not centered by this method.
     *
     * @param a        first component of each sample.
     * @param b        second component of each sample.
     * @param c        third component of each sample.
     * @param weights  weights of the samples.
     * @param unbiased true to use the unbiased normalization, false for the population one.
     * @return a new exactly symmetric 3x3 matrix, which contains only zeros if the normalization is not positive.
     * @see #normalization(double[], boolean)
     */
    static Matrix covariance(final double[] a, final double[] b, final double[] c, final double[] weights,
                             final boolean unbiased) {
        final var result = Matrix.diagonal(new double[DIMENSIONS]);

        final var divisor = normalization(weights, unbiased);
        if (divisor <= 0.0) {
            return result;
        }

        final var components = new double[][]{a, b, c};
        for (var row = 0; row < DIMENSIONS; row++) {
            for (var column = row; column < DIMENSIONS; column++) {
                var total = 0.0;
                for (var i = 0; i < weights.length; i++) {
                    total += weights[i] * components[row][i] * components[column][i];
                }

                final var value = total / divisor;
                result.setElementAt(row, column, value);
                result.setElementAt(column, row, value);
            }
        }
        return result;
    }

    /**
     * Sums all weights.
     *
     * @param weights weights to be added.
     * @return the sum of the weights.
     */
    private static double sum(final double[] weights) {
        var result = 0.0;
        for (final var weight : weights) {
            result += weight;
        }
        return result;
    }
}
