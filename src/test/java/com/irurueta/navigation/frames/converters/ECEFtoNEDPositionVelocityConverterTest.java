/*
 * Copyright (C) 2019 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.Quaternion;
import com.irurueta.navigation.Constants;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFFrame;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.ECEFVelocity;
import com.irurueta.navigation.frames.ECIorECEFFrame;
import com.irurueta.navigation.frames.FrameType;
import com.irurueta.navigation.frames.InvalidSourceAndDestinationFrameTypeException;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.NEDVelocity;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ECEFtoNEDPositionVelocityConverterTest {

    private static final double ABSOLUTE_ERROR = 1e-8;

    /**
     * Maximum error allowed in positions converted from ECEF to NED and back, expressed in meters.
     * Coordinates are about the Earth radius, where consecutive double values are 9.3e-10 meters apart, so that
     * rounding alone produces errors up to about 1.1e-8 meters.
     */
    private static final double POSITION_ROUND_TRIP_ERROR = 1e-7;

    private static final double MIN_ANGLE_DEGREES = -45.0;
    private static final double MAX_ANGLE_DEGREES = 45.0;

    private static final double MIN_POSITION_VALUE = Constants.EARTH_EQUATORIAL_RADIUS_WGS84 - 50.0;
    private static final double MAX_POSITION_VALUE = Constants.EARTH_EQUATORIAL_RADIUS_WGS84 + 50.0;

    private static final double MIN_VELOCITY_VALUE = -2.0;
    private static final double MAX_VELOCITY_VALUE = 2.0;

    private static final int TIMES = 100;

    @Test
    void constants_whenAccessed_matchEarthParameters() {

        assertEquals(ECEFtoNEDPositionVelocityConverter.EARTH_EQUATORIAL_RADIUS_WGS84,
                Constants.EARTH_EQUATORIAL_RADIUS_WGS84, 0.0);
        assertEquals(ECEFtoNEDPositionVelocityConverter.EARTH_ECCENTRICITY_WGS84,
                Constants.EARTH_ECCENTRICITY_WGS84, 0.0);
    }

    @Test
    void convert_whenCoordinatesOrObjects_matchesFrameConverterAndRoundTrips()
            throws InvalidRotationMatrixException, InvalidSourceAndDestinationFrameTypeException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            final var x = randomizer.nextDouble(MIN_POSITION_VALUE, MAX_POSITION_VALUE);
            final var y = randomizer.nextDouble(MIN_POSITION_VALUE, MAX_POSITION_VALUE);
            final var z = randomizer.nextDouble(MIN_POSITION_VALUE, MAX_POSITION_VALUE);

            final var vx = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);
            final var vy = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);
            final var vz = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);

            final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var q = new Quaternion(roll, pitch, yaw);

            final var m = q.asInhomogeneousMatrix();
            final var c = new CoordinateTransformation(m, FrameType.BODY_FRAME,
                    FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME);

            final var ecefFrame = new ECEFFrame(x, y, z, vx, vy, vz, c);
            final var ecefPosition1 = ecefFrame.getECEFPosition();
            final var ecefVelocity1 = ecefFrame.getECEFVelocity();

            // convert
            final var converter = new ECEFtoNEDPositionVelocityConverter();
            final var nedPosition1 = new NEDPosition();
            final var nedVelocity1 = new NEDVelocity();
            converter.convert(x, y, z, vx, vy, vz, nedPosition1, nedVelocity1);

            final var nedPosition2 = new NEDPosition();
            final var nedVelocity2 = new NEDVelocity();
            converter.convert(ecefPosition1, ecefVelocity1, nedPosition2, nedVelocity2);

            final var nedFrame = ECEFtoNEDFrameConverter.convertECEFtoNEDAndReturnNew(ecefFrame);
            final var nedPosition3 = nedFrame.getPosition();
            final var nedVelocity3 = nedFrame.getVelocity();

            // check
            assertEquals(nedPosition1, nedPosition2);
            assertEquals(nedVelocity1, nedVelocity2);
            assertTrue(nedPosition1.equals(nedPosition3, ABSOLUTE_ERROR));
            assertTrue(nedVelocity1.equals(nedVelocity3, ABSOLUTE_ERROR));

            // convert back
            final var ecefPosition2 = new ECEFPosition();
            final var ecefVelocity2 = new ECEFVelocity();
            NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(nedPosition1, nedVelocity1, ecefPosition2,
                    ecefVelocity2);

            // check
            assertTrue(ecefPosition1.equals(ecefPosition2, POSITION_ROUND_TRIP_ERROR));
            assertTrue(ecefVelocity1.equals(ecefVelocity2, ABSOLUTE_ERROR));

            numValid++;
        }

        assertEquals(TIMES, numValid);
    }

    @Test
    void convertECEFtoNED_whenCoordinatesOrObjects_matchesFrameConverterAndRoundTrips()
            throws InvalidRotationMatrixException, InvalidSourceAndDestinationFrameTypeException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            final var x = randomizer.nextDouble(MIN_POSITION_VALUE, MAX_POSITION_VALUE);
            final var y = randomizer.nextDouble(MIN_POSITION_VALUE, MAX_POSITION_VALUE);
            final var z = randomizer.nextDouble(MIN_POSITION_VALUE, MAX_POSITION_VALUE);

            final var vx = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);
            final var vy = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);
            final var vz = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);

            final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var q = new Quaternion(roll, pitch, yaw);

            final var m = q.asInhomogeneousMatrix();
            final var c = new CoordinateTransformation(m, FrameType.BODY_FRAME,
                    FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME);

            final var ecefFrame = new ECEFFrame(x, y, z, vx, vy, vz, c);
            final var ecefPosition1 = ecefFrame.getECEFPosition();
            final var ecefVelocity1 = ecefFrame.getECEFVelocity();

            // convert
            final var nedPosition1 = new NEDPosition();
            final var nedVelocity1 = new NEDVelocity();
            ECEFtoNEDPositionVelocityConverter.convertECEFtoNED(x, y, z, vx, vy, vz, nedPosition1, nedVelocity1);

            final var nedPosition2 = new NEDPosition();
            final var nedVelocity2 = new NEDVelocity();
            ECEFtoNEDPositionVelocityConverter.convertECEFtoNED(ecefPosition1, ecefVelocity1, nedPosition2,
                    nedVelocity2);

            final var nedFrame = ECEFtoNEDFrameConverter.convertECEFtoNEDAndReturnNew(ecefFrame);
            final var nedPosition3 = nedFrame.getPosition();
            final var nedVelocity3 = nedFrame.getVelocity();

            // check
            assertEquals(nedPosition1, nedPosition2);
            assertEquals(nedVelocity1, nedVelocity2);
            assertTrue(nedPosition1.equals(nedPosition3, ABSOLUTE_ERROR));
            assertTrue(nedVelocity1.equals(nedVelocity3, ABSOLUTE_ERROR));

            // convert back
            final var ecefPosition2 = new ECEFPosition();
            final var ecefVelocity2 = new ECEFVelocity();
            NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(nedPosition1, nedVelocity1, ecefPosition2,
                    ecefVelocity2);

            // check
            assertTrue(ecefPosition1.equals(ecefPosition2, POSITION_ROUND_TRIP_ERROR));
            assertTrue(ecefVelocity1.equals(ecefVelocity2, ABSOLUTE_ERROR));

            numValid++;
        }

        assertEquals(TIMES, numValid);
    }

    /**
     * Checks that velocity matches the one obtained with the ECEF to NED matrix.
     *
     * @throws AlgebraException never expected.
     */
    @Test
    void convertECEFtoNED_whenRandomVelocity_matchesMatrixComputation() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        for (var t = 0; t < TIMES; t++) {
            final var x = randomizer.nextDouble(-MAX_POSITION_VALUE, MAX_POSITION_VALUE);
            final var y = randomizer.nextDouble(-MAX_POSITION_VALUE, MAX_POSITION_VALUE);
            final var z = randomizer.nextDouble(-MAX_POSITION_VALUE, MAX_POSITION_VALUE);

            final var velocity = new Matrix(ECIorECEFFrame.NUM_VELOCITY_COORDINATES, 1);
            for (var i = 0; i < ECIorECEFFrame.NUM_VELOCITY_COORDINATES; i++) {
                velocity.setElementAtIndex(i, randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE));
            }

            final var position = new NEDPosition();
            final var result = new NEDVelocity();
            ECEFtoNEDPositionVelocityConverter.convertECEFtoNED(x, y, z, velocity.getElementAtIndex(0),
                    velocity.getElementAtIndex(1), velocity.getElementAtIndex(2), position, result);

            final var expected = CoordinateTransformation
                    .ecefToNedMatrix(position.getLatitude(), position.getLongitude())
                    .multiplyAndReturnNew(velocity);

            assertEquals(expected.getElementAtIndex(0), result.getVn(), 0.0);
            assertEquals(expected.getElementAtIndex(1), result.getVe(), 0.0);
            assertEquals(expected.getElementAtIndex(2), result.getVd(), 0.0);
        }
    }

    /**
     * Checks that position and velocity are finite on the polar axis, preserving the velocity norm.
     */
    @Test
    void convertECEFtoNED_whenOnPolarAxis_returnsFiniteResults() {
        final var randomizer = new UniformRandomizer();
        for (final var z : new double[]{MAX_POSITION_VALUE, -MAX_POSITION_VALUE, 0.0}) {
            final var vx = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);
            final var vy = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);
            final var vz = randomizer.nextDouble(MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);

            final var position = new NEDPosition();
            final var velocity = new NEDVelocity();
            ECEFtoNEDPositionVelocityConverter.convertECEFtoNED(0.0, 0.0, z, vx, vy, vz, position, velocity);

            assertTrue(Double.isFinite(position.getLatitude()));
            assertTrue(Double.isFinite(position.getLongitude()));
            assertTrue(Double.isFinite(position.getHeight()));
            assertTrue(Double.isFinite(velocity.getVn()));
            assertTrue(Double.isFinite(velocity.getVe()));
            assertTrue(Double.isFinite(velocity.getVd()));
            assertEquals(Math.sqrt(vx * vx + vy * vy + vz * vz), velocity.getNorm(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that conversions create no object.
     */
    @Test
    void convertECEFtoNED_whenCalledRepeatedly_allocatesNothing() {
        final var converter = new ECEFtoNEDPositionVelocityConverter();
        final var sourcePosition = new ECEFPosition(MIN_POSITION_VALUE, MIN_POSITION_VALUE, MIN_POSITION_VALUE);
        final var sourceVelocity = new ECEFVelocity(MAX_VELOCITY_VALUE, MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE);
        final var position = new NEDPosition();
        final var velocity = new NEDVelocity();

        AllocationMeasurer.assertNoAllocationPerCall(
                () -> converter.convert(sourcePosition, sourceVelocity, position, velocity));
        AllocationMeasurer.assertNoAllocationPerCall(() -> ECEFtoNEDPositionVelocityConverter.convertECEFtoNED(
                0.0, 0.0, MIN_POSITION_VALUE, MAX_VELOCITY_VALUE, MIN_VELOCITY_VALUE, MAX_VELOCITY_VALUE,
                position, velocity));
    }
}
