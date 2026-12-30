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
package com.irurueta.navigation.frames.converters;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.navigation.Constants;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link ECEFtoNEDPositionCovarianceConverter}.
 */
class ECEFtoNEDPositionCovarianceConverterTest {

    /**
     * Number of rows and columns of a covariance.
     */
    private static final int SIZE = 3;

    /**
     * Rows of a covariance with correlations, expressed in square meters.
     */
    private static final double[] COVARIANCE = {9.0, 2.0, -1.0, 2.0, 4.0, 0.5, -1.0, 0.5, 1.0};

    /**
     * Height of the test positions expressed in meters.
     */
    private static final double HEIGHT = 250.0;

    /**
     * Tolerance of covariance elements expressed in square meters.
     */
    private static final double COVARIANCE_ERROR = 1e-6;

    /**
     * Tolerance of coordinates expressed in meters.
     */
    private static final double POSITION_ERROR = 0.2;

    /**
     * Tolerance of angles expressed in radians.
     */
    private static final double ANGLE_ERROR = 1e-7;


    /**
     * Checks that converting to NED and back returns the original position and covariance, preserving symmetry,
     * trace and eigenvalues.
     *
     * @param latitude  latitude expressed in degrees.
     * @param longitude longitude expressed in degrees.
     * @throws AlgebraException never.
     */
    @ParameterizedTest
    @CsvSource({"41.0, 2.0", "41.0, 180.0", "41.0, 179.999999", "41.0, -179.999999", "90.0, 30.0",
            "-90.0, -45.0"})
    void convertECEFtoNED_whenRoundTrip_returnsOriginal(final double latitude, final double longitude)
            throws AlgebraException {
        final var position = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(Math.toRadians(latitude), Math.toRadians(longitude), HEIGHT,
                position);
        final var covariance = covariance();
        final var nedPosition = new NEDPosition();
        final var nedCovariance = new Matrix(SIZE, SIZE);

        ECEFtoNEDPositionCovarianceConverter.convertECEFtoNED(position, covariance, nedPosition, nedCovariance);
        final var backPosition = new ECEFPosition();
        final var backCovariance = new Matrix(SIZE, SIZE);
        NEDtoECEFPositionCovarianceConverter.convertNEDtoECEF(nedPosition, nedCovariance, backPosition,
                backCovariance);

        assertSymmetric(nedCovariance);
        assertSymmetric(backCovariance);
        assertSameInvariants(covariance, nedCovariance);
        assertSameInvariants(covariance, backCovariance);
        assertPosition(position, backPosition);
        assertTrue(covariance.equals(backCovariance, COVARIANCE_ERROR));
    }

    /**
     * Checks that at latitude and longitude zero north is z, east is y and down is -x.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void convertECEFtoNED_whenLatitudeAndLongitudeAreZero_permutesAxes() throws WrongSizeException {
        final var covariance = covariance();
        final var nedPosition = new NEDPosition();
        final var nedCovariance = new Matrix(SIZE, SIZE);

        ECEFtoNEDPositionCovarianceConverter.convertECEFtoNED(
                new ECEFPosition(Constants.EARTH_EQUATORIAL_RADIUS_WGS84 + HEIGHT, 0.0, 0.0), covariance,
                nedPosition, nedCovariance);

        assertEquals(0.0, nedPosition.getLatitude(), ANGLE_ERROR);
        assertEquals(0.0, nedPosition.getLongitude(), ANGLE_ERROR);
        assertEquals(HEIGHT, nedPosition.getHeight(), POSITION_ERROR);
        // NED axes north, east, down are ECEF axes z, y, -x
        final var axes = new int[]{2, 1, 0};
        final var signs = new double[]{1.0, 1.0, -1.0};
        for (var i = 0; i < SIZE; i++) {
            for (var j = 0; j < SIZE; j++) {
                assertEquals(signs[i] * signs[j] * covariance.getElementAt(axes[i], axes[j]),
                        nedCovariance.getElementAt(i, j), COVARIANCE_ERROR);
            }
        }
    }

    /**
     * Checks that the instance and static methods give the same result.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void convert_whenComparedWithStaticMethod_givesSameResult() throws WrongSizeException {
        final var position = new ECEFPosition(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, HEIGHT, HEIGHT);
        final var expectedPosition = new NEDPosition();
        final var expectedCovariance = new Matrix(SIZE, SIZE);
        ECEFtoNEDPositionCovarianceConverter.convertECEFtoNED(position, covariance(), expectedPosition,
                expectedCovariance);

        final var actualPosition = new NEDPosition();
        final var actualCovariance = new Matrix(SIZE, SIZE);
        new ECEFtoNEDPositionCovarianceConverter().convert(position, covariance(), actualPosition, actualCovariance);

        assertTrue(expectedPosition.equals(actualPosition, 0.0));
        assertTrue(expectedCovariance.equals(actualCovariance, 0.0));
    }

    /**
     * Checks that the destination covariance can be the source one, or have another size.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void convertCovarianceECEFtoNED_whenDestinationIsSourceOrHasOtherSize_storesResult() throws WrongSizeException {
        final var latitude = Math.toRadians(41.0);
        final var longitude = Math.toRadians(2.0);
        final var expected = new Matrix(SIZE, SIZE);
        ECEFtoNEDPositionCovarianceConverter.convertCovarianceECEFtoNED(latitude, longitude, covariance(), expected);

        final var same = covariance();
        ECEFtoNEDPositionCovarianceConverter.convertCovarianceECEFtoNED(latitude, longitude, same, same);
        final var resized = new Matrix(1, 1);
        ECEFtoNEDPositionCovarianceConverter.convertCovarianceECEFtoNED(latitude, longitude, covariance(), resized);

        assertTrue(expected.equals(same, 0.0));
        assertTrue(expected.equals(resized, 0.0));
    }

    /**
     * Checks that covariances with a wrong size are rejected.
     *
     * @param rows    number of rows.
     * @param columns number of columns.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @CsvSource({"2, 3", "3, 2", "4, 4"})
    void convertECEFtoNED_whenCovarianceHasWrongSize_throwsIllegalArgumentException(
            final int rows, final int columns) throws WrongSizeException {
        final var position = new ECEFPosition(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, 0.0, 0.0);
        final var covariance = new Matrix(rows, columns);
        final var nedPosition = new NEDPosition();
        final var nedCovariance = new Matrix(SIZE, SIZE);

        assertThrows(IllegalArgumentException.class, () -> ECEFtoNEDPositionCovarianceConverter.convertECEFtoNED(
                position, covariance, nedPosition, nedCovariance));
        assertThrows(IllegalArgumentException.class, () -> ECEFtoNEDPositionCovarianceConverter
                .convertCovarianceECEFtoNED(0.0, 0.0, covariance, nedCovariance));
        assertTrue(nedPosition.equals(new NEDPosition(), 0.0));
    }

    /**
     * Checks that positions close to the center of the Earth, not finite, or whose distance to the center overflows,
     * are rejected without writing results.
     *
     * @param x x coordinate expressed in meters.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @CsvSource({"0.0", "1000.0", "NaN", "Infinity", "1e160", "1e200"})
    void convertECEFtoNED_whenPositionIsInvalid_throwsIllegalArgumentException(final double x)
            throws WrongSizeException {
        final var position = new ECEFPosition(x, 0.0, 0.0);
        final var covariance = covariance();
        final var nedPosition = new NEDPosition();
        final var nedCovariance = new Matrix(SIZE, SIZE);

        assertThrows(IllegalArgumentException.class, () -> ECEFtoNEDPositionCovarianceConverter.convertECEFtoNED(
                position, covariance, nedPosition, nedCovariance));
        assertTrue(nedPosition.equals(new NEDPosition(), 0.0));
        assertTrue(nedCovariance.equals(new Matrix(SIZE, SIZE), 0.0));
    }

    /**
     * Creates the covariance used by the tests.
     *
     * @return a new 3x3 covariance.
     * @throws WrongSizeException never.
     */
    private static Matrix covariance() throws WrongSizeException {
        final var result = new Matrix(SIZE, SIZE);
        for (var i = 0; i < SIZE; i++) {
            for (var j = 0; j < SIZE; j++) {
                result.setElementAt(i, j, COVARIANCE[i * SIZE + j]);
            }
        }
        return result;
    }

    /**
     * Checks that a matrix is exactly symmetric.
     *
     * @param matrix matrix to be checked.
     */
    private static void assertSymmetric(final Matrix matrix) {
        for (var i = 0; i < SIZE; i++) {
            for (var j = 0; j < SIZE; j++) {
                assertEquals(matrix.getElementAt(i, j), matrix.getElementAt(j, i), 0.0);
            }
        }
    }

    /**
     * Checks that two covariances have the same trace and eigenvalues, which for positive semi-definite matrices are
     * their singular values.
     *
     * @param expected expected covariance.
     * @param actual   covariance to be checked.
     * @throws AlgebraException if decomposition fails.
     */
    private static void assertSameInvariants(final Matrix expected, final Matrix actual) throws AlgebraException {
        var expectedTrace = 0.0;
        var actualTrace = 0.0;
        for (var i = 0; i < SIZE; i++) {
            expectedTrace += expected.getElementAt(i, i);
            actualTrace += actual.getElementAt(i, i);
        }
        assertEquals(expectedTrace, actualTrace, COVARIANCE_ERROR);

        final var expectedDecomposer = new SingularValueDecomposer(expected);
        expectedDecomposer.decompose();
        final var actualDecomposer = new SingularValueDecomposer(actual);
        actualDecomposer.decompose();
        assertArrayEquals(expectedDecomposer.getSingularValues(), actualDecomposer.getSingularValues(),
                COVARIANCE_ERROR);
    }

    /**
     * Checks that two ECEF positions are equal.
     *
     * @param expected expected position.
     * @param actual   position to be checked.
     */
    private static void assertPosition(final ECEFPosition expected, final ECEFPosition actual) {
        assertTrue(expected.equals(actual, POSITION_ERROR));
    }
}
