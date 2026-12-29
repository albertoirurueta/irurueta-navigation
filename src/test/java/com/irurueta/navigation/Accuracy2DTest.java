/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.NonSymmetricPositiveDefiniteMatrixException;
import com.irurueta.geometry.Ellipse;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.geometry.Utils;
import com.irurueta.statistics.UniformRandomizer;
import com.irurueta.units.DistanceUnit;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class Accuracy2DTest {

    private static final double MIN_ANGLE_DEGREES = -90.0;
    private static final double MAX_ANGLE_DEGREES = 90.0;
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance used to compare confidences and standard deviation factors against their closed forms.
     */
    private static final double CONFIDENCE_ERROR = 1e-6;

    /**
     * Default standard deviation factor.
     */
    private static final double DEFAULT_FACTOR = 2.0;

    private static final int TIMES = 50;

    @Test
    void constructor_whenAnyOverloadIsUsed_setsStateOrRejectsInvalidArguments()
            throws AlgebraException, GeometryException {
        for (var t = 0; t < TIMES; t++) {
            // empty constructor
            var accuracy = new Accuracy2D();

            // check default values
            assertNull(accuracy.getCovarianceMatrix());
            assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);
            assertEquals(expectedConfidence2D(DEFAULT_FACTOR), accuracy.getConfidence(), CONFIDENCE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getSmallestAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracyMeters(), 0.0);

            assertEquals(DistanceUnit.METER, accuracy.getLargestAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracyMeters(), 0.0);

            assertEquals(DistanceUnit.METER, accuracy.getAverageAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracyMeters(), 0.0);

            assertEquals(2, accuracy.getNumberOfDimensions());

            // constructor with covariance matrix
            final var randomizer = new UniformRandomizer();
            final var semiMinorAxis = randomizer.nextDouble();
            final var semiMajorAxis = semiMinorAxis + randomizer.nextDouble();
            final var rotationAngle = Utils.convertToRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES,
                    MAX_ANGLE_DEGREES));
            final var ellipse = new Ellipse(Point2D.create(), semiMajorAxis, semiMinorAxis, rotationAngle);

            final var rotation2D = new Rotation2D(rotationAngle);
            final var rotationMatrix = rotation2D.asInhomogeneousMatrix();
            final var covarianceMatrix = rotationMatrix.multiplyAndReturnNew(Matrix.diagonal(new double[]{
                    semiMajorAxis * semiMajorAxis,
                    semiMinorAxis * semiMinorAxis})
                    .multiplyAndReturnNew(rotationMatrix.transposeAndReturnNew()));

            accuracy = new Accuracy2D(covarianceMatrix);

            // check
            assertSame(covarianceMatrix, accuracy.getCovarianceMatrix());
            assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);
            assertEquals(expectedConfidence2D(DEFAULT_FACTOR), accuracy.getConfidence(), CONFIDENCE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getSmallestAccuracy().getUnit());
            assertEquals(accuracy.getSmallestAccuracy().getValue().doubleValue(), accuracy.getSmallestAccuracyMeters(),
                    0.0);
            assertEquals(accuracy.getStandardDeviationFactor() * semiMinorAxis,
                    accuracy.getSmallestAccuracyMeters(), ABSOLUTE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getLargestAccuracy().getUnit());
            assertEquals(accuracy.getLargestAccuracy().getValue().doubleValue(), accuracy.getLargestAccuracyMeters(),
                    0.0);
            assertEquals(accuracy.getStandardDeviationFactor() * semiMajorAxis,
                    accuracy.getLargestAccuracyMeters(), ABSOLUTE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getAverageAccuracy().getUnit());
            assertEquals(accuracy.getAverageAccuracy().getValue().doubleValue(), accuracy.getAverageAccuracyMeters(),
                    0.0);
            assertEquals(0.5 * (accuracy.getSmallestAccuracyMeters() + accuracy.getLargestAccuracyMeters()),
                    accuracy.getAverageAccuracyMeters(), ABSOLUTE_ERROR);

            assertEquals(2, accuracy.getNumberOfDimensions());

            var ellipse2 = accuracy.toEllipse();
            assertEquals(ellipse.getCenter(), ellipse2.getCenter());
            assertRotationAngleEquals(ellipse.getRotationAngle(), ellipse2.getRotationAngle());
            assertEquals(semiMajorAxis * accuracy.getStandardDeviationFactor(), ellipse2.getSemiMajorAxis(),
                    ABSOLUTE_ERROR);
            assertEquals(semiMinorAxis * accuracy.getStandardDeviationFactor(), ellipse2.getSemiMinorAxis(),
                    ABSOLUTE_ERROR);
            assertRotationAngleEquals(rotationAngle, ellipse2.getRotationAngle());

            // force IllegalArgumentException
            assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(new Matrix(1, 1)));

            // force NonSymmetricPositiveDefiniteMatrixException
            final var m = Matrix.diagonal(new double[]{Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY});
            assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> new Accuracy2D(m));

            // constructor with confidence
            final var conf = randomizer.nextDouble(0.0, 1.0);
            accuracy = new Accuracy2D(conf);

            // check default values
            assertNull(accuracy.getCovarianceMatrix());
            assertTrue(accuracy.getStandardDeviationFactor() > 0.0);
            assertEquals(expectedFactor2D(conf), accuracy.getStandardDeviationFactor(), CONFIDENCE_ERROR);
            assertEquals(conf, accuracy.getConfidence(), CONFIDENCE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getSmallestAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracyMeters(), 0.0);

            assertEquals(DistanceUnit.METER, accuracy.getLargestAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracyMeters(), 0.0);

            assertEquals(DistanceUnit.METER, accuracy.getAverageAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracyMeters(), 0.0);

            assertEquals(2, accuracy.getNumberOfDimensions());

            // force IllegalArgumentException
            assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(-1.0));
            assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(2.0));

            // constructor with covariance matrix and confidence
            accuracy = new Accuracy2D(covarianceMatrix, conf);

            // check
            assertSame(accuracy.getCovarianceMatrix(), covarianceMatrix);
            assertTrue(accuracy.getStandardDeviationFactor() > 0.0);
            assertEquals(expectedFactor2D(conf), accuracy.getStandardDeviationFactor(), CONFIDENCE_ERROR);
            assertEquals(conf, accuracy.getConfidence(), CONFIDENCE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getSmallestAccuracy().getUnit());
            assertEquals(accuracy.getSmallestAccuracy().getValue().doubleValue(), accuracy.getSmallestAccuracyMeters(),
                    0.0);
            assertEquals(accuracy.getStandardDeviationFactor() * semiMinorAxis,
                    accuracy.getSmallestAccuracyMeters(), ABSOLUTE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getLargestAccuracy().getUnit());
            assertEquals(accuracy.getLargestAccuracy().getValue().doubleValue(), accuracy.getLargestAccuracyMeters(),
                    0.0);
            assertEquals(accuracy.getStandardDeviationFactor() * semiMajorAxis,
                    accuracy.getLargestAccuracyMeters(), ABSOLUTE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getAverageAccuracy().getUnit());
            assertEquals(accuracy.getAverageAccuracy().getValue().doubleValue(), accuracy.getAverageAccuracyMeters(),
                    0.0);
            assertEquals(0.5 * (accuracy.getSmallestAccuracyMeters() + accuracy.getLargestAccuracyMeters()),
                    accuracy.getAverageAccuracyMeters(), ABSOLUTE_ERROR);

            assertEquals(2, accuracy.getNumberOfDimensions());

            ellipse2 = accuracy.toEllipse();
            assertEquals(ellipse.getCenter(), ellipse2.getCenter());
            assertRotationAngleEquals(ellipse.getRotationAngle(), ellipse2.getRotationAngle());
            assertEquals(semiMajorAxis * accuracy.getStandardDeviationFactor(), ellipse2.getSemiMajorAxis(),
                    ABSOLUTE_ERROR);
            assertEquals(semiMinorAxis * accuracy.getStandardDeviationFactor(), ellipse2.getSemiMinorAxis(),
                    ABSOLUTE_ERROR);
            assertRotationAngleEquals(rotationAngle, ellipse2.getRotationAngle());

            // force IllegalArgumentException
            assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(new Matrix(1, 1), conf));
            assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(covarianceMatrix, -1.0));
            assertThrows(IllegalArgumentException.class, () -> new Accuracy2D(covarianceMatrix, 2.0));

            // force NonSymmetricPositiveDefiniteMatrixException
            assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> new Accuracy2D(m, conf));

            // test constructor with internal accuracy
            accuracy = new Accuracy2D(new com.irurueta.geometry.Accuracy2D(conf));

            // check default values
            assertNull(accuracy.getCovarianceMatrix());
            assertTrue(accuracy.getStandardDeviationFactor() > 0.0);
            assertEquals(expectedFactor2D(conf), accuracy.getStandardDeviationFactor(), CONFIDENCE_ERROR);
            assertEquals(conf, accuracy.getConfidence(), CONFIDENCE_ERROR);

            assertEquals(DistanceUnit.METER, accuracy.getSmallestAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracyMeters(), 0.0);

            assertEquals(DistanceUnit.METER, accuracy.getLargestAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracyMeters(), 0.0);

            assertEquals(DistanceUnit.METER, accuracy.getAverageAccuracy().getUnit());
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracy().getValue().doubleValue(), 0.0);
            assertEquals(Double.POSITIVE_INFINITY, accuracy.getAverageAccuracyMeters(), 0.0);

            assertEquals(2, accuracy.getNumberOfDimensions());
        }
    }

    @Test
    void setCovarianceMatrix_whenMatrixIsValidOrInvalid_storesItOrThrowsException() throws AlgebraException {
        final var accuracy = new Accuracy2D();

        // check default value
        assertNull(accuracy.getCovarianceMatrix());

        // set new value
        final var covarianceMatrix = Matrix.identity(2, 2);
        accuracy.setCovarianceMatrix(covarianceMatrix);

        // check
        assertSame(covarianceMatrix, accuracy.getCovarianceMatrix());

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> accuracy.setCovarianceMatrix(new Matrix(1, 1)));

        // force NonSymmetricPositiveDefiniteMatrixException
        final var m = Matrix.diagonal(new double[]{Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY});
        assertThrows(NonSymmetricPositiveDefiniteMatrixException.class, () -> accuracy.setCovarianceMatrix(m));
    }

    @Test
    void setStandardDeviationFactor_whenPositiveOrZero_updatesConfidenceOrThrowsException() {
        final var accuracy = new Accuracy2D();

        // check default value
        assertEquals(2.0, accuracy.getStandardDeviationFactor(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var factor = randomizer.nextDouble(10.0);
        accuracy.setStandardDeviationFactor(factor);

        // check
        assertEquals(factor, accuracy.getStandardDeviationFactor(), 0.0);
        assertEquals(expectedConfidence2D(factor), accuracy.getConfidence(), CONFIDENCE_ERROR);

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> accuracy.setStandardDeviationFactor(0.0));
    }

    @Test
    void setConfidence_whenInsideOrOutsideRange_updatesFactorOrThrowsException() {
        final var accuracy = new Accuracy2D();

        // check default value
        assertEquals(expectedConfidence2D(DEFAULT_FACTOR), accuracy.getConfidence(), CONFIDENCE_ERROR);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var conf = randomizer.nextDouble();
        accuracy.setConfidence(conf);

        // check
        assertEquals(conf, accuracy.getConfidence(), CONFIDENCE_ERROR);
        assertEquals(expectedFactor2D(conf), accuracy.getStandardDeviationFactor(), CONFIDENCE_ERROR);

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(2.0));
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(0.0));
        assertThrows(IllegalArgumentException.class, () -> accuracy.setConfidence(Double.NaN));
    }

    /**
     * Computes the confidence of a 2D Gaussian distribution for a standard deviation factor, using the closed
     * form of the chi-square cumulative distribution with two degrees of freedom.
     *
     * @param factor standard deviation factor.
     * @return expected confidence.
     */
    private static double expectedConfidence2D(final double factor) {
        return 1.0 - Math.exp(-factor * factor / 2.0);
    }

    /**
     * Computes the standard deviation factor of a 2D Gaussian distribution for a confidence.
     *
     * @param confidence confidence.
     * @return expected standard deviation factor.
     */
    private static double expectedFactor2D(final double confidence) {
        return Math.sqrt(-2.0 * Math.log(1.0 - confidence));
    }

    /**
     * Checks that two ellipse rotation angles are equal. Because ellipses are symmetric, angles differing by pi
     * represent the same ellipse.
     *
     * @param expected expected rotation angle expressed in radians.
     * @param actual   actual rotation angle expressed in radians.
     */
    private static void assertRotationAngleEquals(final double expected, final double actual) {
        final var diff = Math.abs(expected - actual);
        assertTrue(diff <= ABSOLUTE_ERROR || Math.abs(diff - Math.PI) <= ABSOLUTE_ERROR);
    }
}
