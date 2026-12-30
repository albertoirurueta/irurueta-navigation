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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.statistics.InvalidCovarianceMatrixException;
import com.irurueta.statistics.MultivariateNormalDist;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PrincipalAxes}.
 */
class PrincipalAxesTest {

    /**
     * Error of the factors, which are given with four decimals.
     */
    private static final double FACTOR_ERROR = 5e-5;

    /**
     * Error of computations.
     */
    private static final double ERROR = 1e-9;

    /**
     * Tolerance of offsets along axes without spread.
     */
    private static final double TOLERANCE = 1e-6;

    /**
     * Latitude of the rotation applied to covariances, in radians.
     */
    private static final double LATITUDE = Math.toRadians(41.39);

    /**
     * Longitude of the rotation applied to covariances, in radians.
     */
    private static final double LONGITUDE = Math.toRadians(2.17);

    /**
     * Checks the factors for one, two and three dimensions.
     */
    @ParameterizedTest
    @CsvSource({
            "0.6827, 1, 1.0000", "0.6827, 2, 1.5152", "0.6827, 3, 1.8780",
            "0.95, 1, 1.9600", "0.95, 2, 2.4477", "0.95, 3, 2.7955",
            "0.99, 1, 2.5758", "0.99, 2, 3.0349", "0.99, 3, 3.3682"
    })
    void factor_whenConfidenceIsValid_returnsExpectedFactor(
            final double confidence, final int dimensions, final double expected) {
        assertEquals(expected, PrincipalAxes.factor(confidence, dimensions), FACTOR_ERROR);
    }

    /**
     * Checks that extreme confidences give finite factors.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.MIN_VALUE, 0.9999999999999999})
    void factor_whenConfidenceIsExtreme_returnsFiniteFactor(final double confidence) {
        assertTrue(Double.isFinite(PrincipalAxes.factor(confidence, 3)));
    }

    /**
     * Checks that confidences outside (0, 1) are rejected.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, 1.0, -0.5, 1.5, Double.NaN})
    void factor_whenConfidenceIsInvalid_throwsIllegalArgumentException(final double confidence) {
        assertThrows(IllegalArgumentException.class, () -> PrincipalAxes.factor(confidence, 2));
    }

    /**
     * Checks that confidence is the inverse of factor.
     */
    @ParameterizedTest
    @CsvSource({"0.01, 1", "0.5, 2", "0.95, 3", "0.999, 3"})
    void confidence_whenSquaredDistanceComesFromFactor_returnsConfidence(
            final double confidence, final int dimensions) {
        final var factor = PrincipalAxes.factor(confidence, dimensions);

        assertEquals(confidence, PrincipalAxes.confidence(factor * factor, dimensions), ERROR);
    }

    /**
     * Checks the confidence of the mean and of infinitely or very distant points.
     */
    @Test
    void confidence_whenDistanceIsZeroOrHuge_returnsZeroOrOne() {
        assertEquals(0.0, PrincipalAxes.confidence(0.0, 3), 0.0);
        assertEquals(1.0, PrincipalAxes.confidence(Double.POSITIVE_INFINITY, 3), 0.0);
        assertEquals(1.0, PrincipalAxes.confidence(1e30, 2), ERROR);
        assertEquals(1.0, PrincipalAxes.confidence(Double.MAX_VALUE, 3), ERROR);
    }

    /**
     * Checks the axes of a diagonal 3x3 covariance.
     */
    @Test
    void of3D_whenDiagonal_returnsSortedDeviationsAndCartesianDirections() {
        final var axes = PrincipalAxes.of3D(Matrix.diagonal(new double[]{4.0, 25.0, 9.0}));

        assertArrayEquals(new double[]{5.0, 3.0, 2.0}, axes.standardDeviations(), ERROR);
        final var directions = axes.directions();
        assertEquals(1.0, Math.abs(directions.getElementAt(1, 0)), ERROR);
        assertEquals(1.0, Math.abs(directions.getElementAt(2, 1)), ERROR);
        assertEquals(1.0, Math.abs(directions.getElementAt(0, 2)), ERROR);
    }

    /**
     * Checks that the axes of correlated covariances of both signs reconstruct the covariance.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-3.0, 3.0})
    void of2D_whenCorrelated_returnsAxesReconstructingCovariance(final double correlation) throws AlgebraException {
        final var covariance = symmetricMatrix(4.0, correlation, correlation, 9.0);

        assertReconstructs(covariance, PrincipalAxes.of2D(covariance));
    }

    /**
     * Checks that the axes of a correlated 3x3 covariance reconstruct the covariance.
     */
    @Test
    void of3D_whenCorrelated_returnsAxesReconstructingCovariance() throws AlgebraException {
        final var covariance = correlatedCovariance();

        assertReconstructs(covariance, PrincipalAxes.of3D(covariance));
    }

    /**
     * Checks that equal variances give equal deviations and orthonormal directions.
     */
    @Test
    void of3D_whenRepeatedVariances_returnsEqualDeviations() throws AlgebraException {
        final var covariance = Matrix.diagonal(new double[]{4.0, 4.0, 4.0});

        final var axes = PrincipalAxes.of3D(covariance);

        assertArrayEquals(new double[]{2.0, 2.0, 2.0}, axes.standardDeviations(), ERROR);
        assertReconstructs(covariance, axes);
    }

    /**
     * Checks that singular 3x3 covariances, rotated or not, are valid and have zero deviations.
     */
    @ParameterizedTest
    @CsvSource({"9.0, 4.0, 0.0", "9.0, 0.0, 0.0", "0.0, 0.0, 0.0"})
    void of3D_whenSingular_returnsZeroDeviations(
            final double first, final double second, final double third) throws AlgebraException {
        final var diagonal = Matrix.diagonal(new double[]{first, second, third});
        final var expected = new double[]{Math.sqrt(first), Math.sqrt(second), Math.sqrt(third)};

        for (final var covariance : new Matrix[]{diagonal, rotate(diagonal)}) {
            assertTrue(PrincipalAxes.isValidCovariance(covariance));
            final var axes = PrincipalAxes.of3D(covariance);
            assertArrayEquals(expected, axes.standardDeviations(), 1e-6);
            assertReconstructs(covariance, axes);
        }
    }

    /**
     * Checks that singular 2x2 covariances are valid and have zero deviations.
     */
    @ParameterizedTest
    @CsvSource({"4.0, 2.0, 1.0", "1.0, -1.0, 1.0", "0.0, 0.0, 9.0", "0.0, 0.0, 0.0"})
    void of2D_whenSingular_returnsZeroDeviation(
            final double first, final double correlation, final double second) throws AlgebraException {
        final var covariance = symmetricMatrix(first, correlation, correlation, second);

        final var axes = PrincipalAxes.of2D(covariance);

        assertTrue(PrincipalAxes.isValidCovariance(covariance));
        assertEquals(Math.sqrt(first + second), axes.standardDeviations()[0], 1e-6);
        assertEquals(0.0, axes.standardDeviations()[1], 1e-6);
        assertReconstructs(covariance, axes);
    }

    /**
     * Checks that a matrix which is not 2x2 cannot be decomposed as a 2x2 covariance.
     */
    @Test
    void of2D_whenWrongSize_throwsIllegalArgumentException() throws WrongSizeException {
        final var covariance = Matrix.identity(3, 3);

        assertThrows(IllegalArgumentException.class, () -> PrincipalAxes.of2D(covariance));
    }

    /**
     * Checks that a matrix which is not 3x3 cannot be decomposed as a 3x3 covariance.
     */
    @Test
    void of3D_whenWrongSize_throwsIllegalArgumentException() throws WrongSizeException {
        final var covariance = Matrix.identity(2, 2);

        assertThrows(IllegalArgumentException.class, () -> PrincipalAxes.of3D(covariance));
    }

    /**
     * Checks that the source covariance is not modified and that returned values are copies.
     */
    @Test
    void directions_whenReturnedValuesAreModified_keepsAxes() {
        final var covariance = correlatedCovariance();
        final var original = new Matrix(covariance);
        final var axes = PrincipalAxes.of3D(covariance);
        final var deviations = axes.standardDeviations();
        final var directions = axes.directions();

        axes.standardDeviations()[0] = 0.0;
        axes.directions().initialize(0.0);

        assertTrue(covariance.equals(original));
        assertArrayEquals(deviations, axes.standardDeviations(), 0.0);
        assertTrue(directions.equals(axes.directions()));
    }

    /**
     * Checks that a symmetric positive definite matrix is valid, also with a negligible asymmetry.
     */
    @Test
    void isValidCovariance_whenPositiveDefinite_returnsTrue() {
        final var covariance = correlatedCovariance();
        assertTrue(PrincipalAxes.isValidCovariance(covariance));

        covariance.setElementAt(0, 1, covariance.getElementAt(0, 1) + 1e-13);
        final var original = new Matrix(covariance);

        assertTrue(PrincipalAxes.isValidCovariance(covariance));
        assertTrue(covariance.equals(original));
    }

    /**
     * Checks that indefinite matrices are rejected.
     */
    @Test
    void isValidCovariance_whenIndefinite_returnsFalse() throws AlgebraException {
        assertFalse(PrincipalAxes.isValidCovariance(Matrix.diagonal(new double[]{1.0, -1.0, 2.0})));
        assertFalse(PrincipalAxes.isValidCovariance(
                symmetricMatrix(0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)));
        assertFalse(PrincipalAxes.isValidCovariance(new Matrix(2, 3)));
    }

    /**
     * Checks that non-finite elements are rejected.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void isValidCovariance_whenNotFinite_returnsFalse(final double value) {
        final var covariance = correlatedCovariance();
        covariance.setElementAt(1, 1, value);

        assertFalse(PrincipalAxes.isValidCovariance(covariance));
    }

    /**
     * Checks that asymmetric matrices are rejected.
     */
    @Test
    void isValidCovariance_whenAsymmetric_returnsFalse() {
        final var covariance = correlatedCovariance();
        covariance.setElementAt(0, 1, covariance.getElementAt(0, 1) + 1e-6);

        assertFalse(PrincipalAxes.isValidCovariance(covariance));
    }

    /**
     * Checks the squared distance of a full rank covariance against the multivariate normal distribution.
     */
    @Test
    void squaredDistance_whenFullRank_returnsSameAsMultivariateNormalDist()
            throws InvalidCovarianceMatrixException, AlgebraException {
        final var covariance = correlatedCovariance();
        final var offset = new double[]{3.0, -7.0, 2.0};
        final var distribution = new MultivariateNormalDist(new double[3], covariance);

        final var result = PrincipalAxes.of3D(covariance).squaredDistance(offset, TOLERANCE);

        assertEquals(distribution.squaredMahalanobisDistance(offset), result, ERROR);
    }

    /**
     * Checks that only offsets leaving the directions with spread are infinitely distant.
     */
    @Test
    void squaredDistance_whenRankDeficient_returnsInfinityOutsideSpread() {
        final var axes = PrincipalAxes.of3D(Matrix.diagonal(new double[]{4.0, 9.0, 0.0}));

        assertEquals(2.0, axes.squaredDistance(new double[]{2.0, 3.0, 0.5 * TOLERANCE}, TOLERANCE), ERROR);
        assertEquals(Double.POSITIVE_INFINITY,
                axes.squaredDistance(new double[]{2.0, 3.0, 2.0 * TOLERANCE}, TOLERANCE), 0.0);
    }

    /**
     * Checks that with a zero covariance only the mean has a finite distance.
     */
    @Test
    void squaredDistance_whenZeroCovariance_returnsZeroOnlyAtMean() {
        final var axes = PrincipalAxes.of2D(symmetricMatrix(0.0, 0.0, 0.0, 0.0));

        assertEquals(0.0, axes.squaredDistance(new double[2], TOLERANCE), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, axes.squaredDistance(new double[]{1.0, 0.0}, TOLERANCE), 0.0);
    }

    /**
     * Creates a square symmetric matrix.
     *
     * @param elements elements of the matrix, row after row.
     * @return the matrix.
     */
    private static Matrix symmetricMatrix(final double... elements) {
        final var size = (int) Math.round(Math.sqrt(elements.length));
        try {
            final var result = new Matrix(size, size);
            result.fromArray(elements);
            return result;
        } catch (final WrongSizeException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates a full rank correlated 3x3 covariance.
     *
     * @return the covariance.
     */
    private static Matrix correlatedCovariance() {
        return symmetricMatrix(25.0, 6.0, -2.0, 6.0, 16.0, 3.0, -2.0, 3.0, 9.0);
    }

    /**
     * Rotates a covariance from ECEF to NED axes, which adds rounding errors to singular ones.
     *
     * @param covariance covariance to be rotated.
     * @return the rotated and symmetrized covariance.
     * @throws AlgebraException if matrices cannot be multiplied.
     */
    private static Matrix rotate(final Matrix covariance) throws AlgebraException {
        final var rotation = CoordinateTransformation.ecefToNedMatrix(LATITUDE, LONGITUDE);
        final var result = rotation.multiplyAndReturnNew(covariance)
                .multiplyAndReturnNew(rotation.transposeAndReturnNew());
        result.symmetrize();
        return result;
    }

    /**
     * Asserts that the directions and deviations reconstruct a covariance and that directions are orthonormal.
     *
     * @param covariance expected covariance.
     * @param axes       axes of the covariance.
     * @throws AlgebraException if matrices cannot be multiplied.
     */
    private static void assertReconstructs(final Matrix covariance, final PrincipalAxes axes)
            throws AlgebraException {
        final var directions = axes.directions();
        final var deviations = axes.standardDeviations();
        final var transposed = directions.transposeAndReturnNew();
        final var variances = new double[deviations.length];
        for (var i = 0; i < deviations.length; i++) {
            variances[i] = deviations[i] * deviations[i];
        }

        assertTrue(directions.multiplyAndReturnNew(Matrix.diagonal(variances)).multiplyAndReturnNew(transposed)
                .equals(covariance, ERROR));
        assertTrue(directions.multiplyAndReturnNew(transposed)
                .equals(Matrix.identity(deviations.length, deviations.length), ERROR));
    }
}
