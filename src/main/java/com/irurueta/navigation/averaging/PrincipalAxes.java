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
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.navigation.Accuracy2D;
import com.irurueta.navigation.Accuracy3D;
import com.irurueta.statistics.ChiSqDist;

import java.util.Arrays;
import java.util.concurrent.Callable;

/**
 * Principal axes of a 2x2 or 3x3 covariance matrix: the standard deviation along each axis, sorted in descending order,
 * and the unit direction of each axis. They are obtained from {@link Accuracy2D} and {@link Accuracy3D}.
 *
 * <p>
 * Instances are immutable.
 */
final class PrincipalAxes {

    /**
     * Largest difference between symmetric elements of a valid covariance, relative to its largest element.
     */
    private static final double SYMMETRY_TOLERANCE = 1e-12;

    /**
     * Value, relative to the trace, added to the diagonal of a covariance before checking that it is positive
     * semi-definite.
     */
    private static final double DIAGONAL_LOADING = 1e-14;

    /**
     * A direction has no spread when its variance is not larger than this value times the largest variance.
     */
    private static final double NO_SPREAD_THRESHOLD = 1e-14;

    /**
     * Standard deviation along each axis, in descending order.
     */
    private final double[] standardDeviations;

    /**
     * Unit directions of the axes, one per column, in the order of {@link #standardDeviations}.
     */
    private final Matrix directions;

    /**
     * Creates the axes of a covariance. The arguments are not copied.
     *
     * @param standardDeviations standard deviation along each axis, in descending order.
     * @param directions         unit directions of the axes, one per column.
     */
    private PrincipalAxes(final double[] standardDeviations, final Matrix directions) {
        this.standardDeviations = standardDeviations;
        this.directions = directions;
    }

    /**
     * Determines whether a matrix is a valid covariance: square, finite, symmetric within 1e-12 of its largest element,
     * and positive semi-definite.
     *
     * <p>
     * {@link Accuracy2D} and {@link Accuracy3D} do not reject indefinite matrices, because they use singular values,
     * which are never negative, so definiteness is checked here with
     * {@link Utils#isSymmetricPositiveSemiDefinite(Matrix)}. The tolerance of that method is relative to each variance,
     * which rejects singular covariances having rounding errors, such as rotated ones. Hence, 1e-14 times the trace is
     * first added to the diagonal.
     *
     * @param covariance matrix to be checked. It is not modified.
     * @return true if the matrix is a valid covariance, false otherwise.
     */
    static boolean isValidCovariance(final Matrix covariance) {
        final var size = covariance.getRows();
        if (size != covariance.getColumns()
                || !Arrays.stream(covariance.getBuffer()).allMatch(Double::isFinite)) {
            return false;
        }

        final var largest = Arrays.stream(covariance.getBuffer()).map(Math::abs).max().orElse(0.0);
        if (!Utils.isSymmetric(covariance, SYMMETRY_TOLERANCE * largest)) {
            return false;
        }

        final var loaded = new Matrix(covariance);
        unchecked(() -> {
            loaded.symmetrize();
            return loaded;
        });

        var trace = 0.0;
        for (var i = 0; i < size; i++) {
            trace += loaded.getElementAt(i, i);
        }
        final var loading = DIAGONAL_LOADING * trace;
        for (var i = 0; i < size; i++) {
            loaded.setElementAt(i, i, loaded.getElementAt(i, i) + loading);
        }

        return Utils.isSymmetricPositiveSemiDefinite(loaded);
    }

    /**
     * Computes the principal axes of a 2x2 covariance from {@link Accuracy2D#toEllipse()}.
     *
     * @param covariance a 2x2 valid covariance, as determined by {@link #isValidCovariance(Matrix)}. It is not
     *                   modified.
     * @return the principal axes.
     * @throws IllegalArgumentException if the matrix is not 2x2.
     * @throws IllegalStateException    if the matrix cannot be decomposed, which does not happen for valid covariances.
     */
    static PrincipalAxes of2D(final Matrix covariance) {
        return unchecked(() -> {
            final var accuracy = new Accuracy2D(new Matrix(covariance));
            accuracy.setStandardDeviationFactor(1.0);
            final var ellipse = accuracy.toEllipse();

            return new PrincipalAxes(new double[]{ellipse.getSemiMajorAxis(), ellipse.getSemiMinorAxis()},
                    new Rotation2D(ellipse.getRotationAngle()).asInhomogeneousMatrix());
        });
    }

    /**
     * Computes the principal axes of a 3x3 covariance from {@link Accuracy3D#toEllipsoid()}. The directions can form a
     * left-handed system.
     *
     * @param covariance a 3x3 valid covariance, as determined by {@link #isValidCovariance(Matrix)}. It is not
     *                   modified.
     * @return the principal axes.
     * @throws IllegalArgumentException if the matrix is not 3x3.
     * @throws IllegalStateException    if the matrix cannot be decomposed, which does not happen for valid covariances.
     */
    static PrincipalAxes of3D(final Matrix covariance) {
        return unchecked(() -> {
            final var accuracy = new Accuracy3D(new Matrix(covariance));
            accuracy.setStandardDeviationFactor(1.0);
            final var ellipsoid = accuracy.toEllipsoid();

            return new PrincipalAxes(ellipsoid.getSemiAxesLengths().clone(),
                    ellipsoid.getRotation().asInhomogeneousMatrix());
        });
    }

    /**
     * Computes the factor to be applied to standard deviations to obtain a region having the requested confidence,
     * which is the square root of the inverse cumulative distribution function of a chi-square distribution.
     *
     * @param confidence confidence, within (0, 1).
     * @param dimensions number of dimensions of the region, used as degrees of freedom.
     * @return the factor.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     * @throws IllegalStateException    if the inverse cumulative distribution function does not converge.
     */
    static double factor(final double confidence, final int dimensions) {
        if (Double.isNaN(confidence) || confidence <= 0.0 || confidence >= 1.0) {
            throw new IllegalArgumentException("confidence must be within (0, 1)");
        }

        return Math.sqrt(unchecked(() -> ChiSqDist.invcdf(confidence, dimensions)));
    }

    /**
     * Computes the confidence of the smallest region containing a point at the given squared Mahalanobis distance,
     * which is the cumulative distribution function of a chi-square distribution.
     *
     * @param squaredDistance squared Mahalanobis distance, zero or positive, possibly infinite.
     * @param dimensions      number of dimensions of the region, used as degrees of freedom.
     * @return the confidence, which is 1 for an infinite distance.
     * @throws IllegalStateException if the cumulative distribution function does not converge.
     */
    static double confidence(final double squaredDistance, final int dimensions) {
        if (squaredDistance == Double.POSITIVE_INFINITY) {
            // ChiSqDist.cdf throws for an infinite value
            return 1.0;
        }

        return unchecked(() -> ChiSqDist.cdf(squaredDistance, dimensions));
    }

    /**
     * Gets the standard deviation along each axis.
     *
     * @return a new array with the standard deviations, in descending order.
     */
    double[] standardDeviations() {
        return standardDeviations.clone();
    }

    /**
     * Gets the unit directions of the axes.
     *
     * @return a new matrix with one unit direction per column, in the order of {@link #standardDeviations()}.
     */
    Matrix directions() {
        return new Matrix(directions);
    }

    /**
     * Computes the squared Mahalanobis distance of an offset from the mean.
     *
     * <p>
     * The offset is projected on each axis. Axes whose variance is larger than 1e-14 times the largest one add the
     * square of the projection divided by the standard deviation. The remaining axes have no spread: they add nothing
     * when the absolute value of the projection is not larger than the tolerance, and otherwise the distance is
     * infinite.
     *
     * <p>
     * {@code com.irurueta.statistics.MultivariateNormalDist} is not used because it throws on a rank-deficient
     * covariance.
     *
     * @param offset    offset from the mean, with one finite value per dimension.
     * @param tolerance largest projection accepted along an axis without spread.
     * @return the squared Mahalanobis distance, or {@link Double#POSITIVE_INFINITY}.
     */
    double squaredDistance(final double[] offset, final double tolerance) {
        final var largestDeviation = standardDeviations[0];
        final var smallestVarianceWithSpread = NO_SPREAD_THRESHOLD * largestDeviation * largestDeviation;

        var result = 0.0;
        for (var j = 0; j < standardDeviations.length; j++) {
            var projection = 0.0;
            for (var i = 0; i < offset.length; i++) {
                projection += directions.getElementAt(i, j) * offset[i];
            }

            final var deviation = standardDeviations[j];
            if (deviation * deviation > smallestVarianceWithSpread) {
                final var normalized = projection / deviation;
                result += normalized * normalized;
            } else if (Math.abs(projection) > tolerance) {
                return Double.POSITIVE_INFINITY;
            }
        }
        return result;
    }

    /**
     * Runs a computation whose checked exceptions cannot happen, because its arguments have already been validated.
     *
     * @param computation computation to be run.
     * @param <T>         type of the result.
     * @return the result of the computation.
     * @throws IllegalStateException if the computation throws a checked exception. Unchecked exceptions are not
     *                               wrapped.
     */
    private static <T> T unchecked(final Callable<T> computation) {
        try {
            return computation.call();
        } catch (final RuntimeException e) {
            throw e;
        } catch (final Exception e) {
            throw new IllegalStateException(e);
        }
    }
}
