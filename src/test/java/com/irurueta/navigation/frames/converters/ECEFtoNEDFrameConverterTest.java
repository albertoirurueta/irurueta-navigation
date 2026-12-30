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

import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.RotationException;
import com.irurueta.navigation.Constants;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFFrame;
import com.irurueta.navigation.frames.FrameType;
import com.irurueta.navigation.frames.InvalidSourceAndDestinationFrameTypeException;
import com.irurueta.navigation.frames.NEDFrame;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ECEFtoNEDFrameConverterTest {

    private static final double LARGE_ABSOLUTE_ERROR = 1e-4;
    private static final double ABSOLUTE_ERROR = 1e-8;

    private static final double MIN_ANGLE_DEGREES = -45.0;
    private static final double MAX_ANGLE_DEGREES = 45.0;

    private static final double MIN_POSITION_VALUE = Constants.EARTH_EQUATORIAL_RADIUS_WGS84 - 50.0;
    private static final double MAX_POSITION_VALUE = Constants.EARTH_EQUATORIAL_RADIUS_WGS84 + 50.0;

    private static final double MIN_VELOCITY_VALUE = -2.0;
    private static final double MAX_VELOCITY_VALUE = 2.0;

    private static final int TIMES = 100;

    /**
     * Height over the pole of the frame located on the polar axis, expressed in meters (m).
     */
    private static final double POLAR_HEIGHT = 100.0;

    /**
     * Velocity along x-axis of the frame located on the polar axis, expressed in meters per second (m/s).
     */
    private static final double POLAR_VX = 1.0;

    /**
     * Velocity along y-axis of the frame located on the polar axis, expressed in meters per second (m/s).
     */
    private static final double POLAR_VY = -1.5;

    /**
     * Velocity along z-axis of the frame located on the polar axis, expressed in meters per second (m/s).
     */
    private static final double POLAR_VZ = 0.5;

    /**
     * Body attitude angle of the frame located on the polar axis, expressed in radians (rad).
     */
    private static final double POLAR_ATTITUDE_ANGLE = Math.PI / 8.0;

    @Test
    void constants_whenAccessed_matchEarthParameters() {

        assertEquals(ECEFtoNEDFrameConverter.EARTH_EQUATORIAL_RADIUS_WGS84, Constants.EARTH_EQUATORIAL_RADIUS_WGS84,
                0.0);
        assertEquals(ECEFtoNEDFrameConverter.EARTH_ECCENTRICITY_WGS84, Constants.EARTH_ECCENTRICITY_WGS84, 0.0);
    }

    @Test
    void constructor_whenInvoked_setsSourceAndDestinationFrameTypes() {
        final var converter = new ECEFtoNEDFrameConverter();

        // check
        assertEquals(FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME, converter.getSourceType());
        assertEquals(FrameType.LOCAL_NAVIGATION_FRAME, converter.getDestinationType());
    }

    @Test
    void convertAndReturnNew_whenRandomFrame_roundTripsThroughNed()
            throws InvalidRotationMatrixException, InvalidSourceAndDestinationFrameTypeException,
            RotationException {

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

            final var ecefFrame1 = new ECEFFrame(x, y, z, vx, vy, vz, c);

            final var converter1 = new ECEFtoNEDFrameConverter();

            final var nedFrame = converter1.convertAndReturnNew(ecefFrame1);

            // convert back to ECEF
            final var converter2 = new NEDtoECEFFrameConverter();

            final var ecefFrame2 = converter2.convertAndReturnNew(nedFrame);

            // check
            assertEquals(ecefFrame1.getX(), ecefFrame2.getX(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getY(), ecefFrame2.getY(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getZ(), ecefFrame2.getZ(), LARGE_ABSOLUTE_ERROR);

            assertEquals(ecefFrame1.getVx(), ecefFrame2.getVx(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getVy(), ecefFrame2.getVy(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getVz(), ecefFrame2.getVz(), LARGE_ABSOLUTE_ERROR);

            assertEquals(ecefFrame1.getCoordinateTransformation().getSourceType(),
                    ecefFrame2.getCoordinateTransformation().getSourceType());
            assertEquals(ecefFrame1.getCoordinateTransformation().getDestinationType(),
                    ecefFrame2.getCoordinateTransformation().getDestinationType());

            final var q1 = new Quaternion();
            ecefFrame1.getCoordinateTransformation().asRotation(q1);

            final var q2 = new Quaternion();
            ecefFrame2.getCoordinateTransformation().asRotation(q2);
            assertTrue(q1.equals(q2, LARGE_ABSOLUTE_ERROR));

            // velocity norm is the same either on ECEF or NED frame
            assertEquals(ecefFrame1.getVelocityNorm(), nedFrame.getVelocityNorm(), ABSOLUTE_ERROR);

            numValid++;
        }

        assertEquals(TIMES, numValid);
    }

    @Test
    void convert_whenRandomFrame_roundTripsThroughNed()
            throws InvalidRotationMatrixException, InvalidSourceAndDestinationFrameTypeException,
            RotationException {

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

            final var ecefFrame1 = new ECEFFrame(x, y, z, vx, vy, vz, c);

            final var converter1 = new ECEFtoNEDFrameConverter();

            final var nedFrame = new NEDFrame();
            converter1.convert(ecefFrame1, nedFrame);

            // convert back to ECEF
            final var converter2 = new NEDtoECEFFrameConverter();

            final var ecefFrame2 = new ECEFFrame();
            converter2.convert(nedFrame, ecefFrame2);

            // check
            assertEquals(ecefFrame1.getX(), ecefFrame2.getX(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getY(), ecefFrame2.getY(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getZ(), ecefFrame2.getZ(), LARGE_ABSOLUTE_ERROR);

            assertEquals(ecefFrame1.getVx(), ecefFrame2.getVx(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getVy(), ecefFrame2.getVy(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getVz(), ecefFrame2.getVz(), LARGE_ABSOLUTE_ERROR);

            assertEquals(ecefFrame1.getCoordinateTransformation().getSourceType(),
                    ecefFrame2.getCoordinateTransformation().getSourceType());
            assertEquals(ecefFrame1.getCoordinateTransformation().getDestinationType(),
                    ecefFrame2.getCoordinateTransformation().getDestinationType());

            final var q1 = new Quaternion();
            ecefFrame1.getCoordinateTransformation().asRotation(q1);

            final var q2 = new Quaternion();
            ecefFrame2.getCoordinateTransformation().asRotation(q2);
            assertTrue(q1.equals(q2, LARGE_ABSOLUTE_ERROR));

            // velocity norm is the same either on ECEF or NED frame
            assertEquals(ecefFrame1.getVelocityNorm(), nedFrame.getVelocityNorm(), ABSOLUTE_ERROR);

            numValid++;
        }

        assertEquals(TIMES, numValid);
    }

    @Test
    void convertECEFtoNEDAndReturnNew_whenRandomFrame_roundTripsThroughNed() throws InvalidRotationMatrixException,
            InvalidSourceAndDestinationFrameTypeException, RotationException {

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

            final var ecefFrame1 = new ECEFFrame(x, y, z, vx, vy, vz, c);

            final var nedFrame = ECEFtoNEDFrameConverter.convertECEFtoNEDAndReturnNew(ecefFrame1);

            // convert back to ECEF
            final var ecefFrame2 = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            // check
            assertEquals(ecefFrame1.getX(), ecefFrame2.getX(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getY(), ecefFrame2.getY(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getZ(), ecefFrame2.getZ(), LARGE_ABSOLUTE_ERROR);

            assertEquals(ecefFrame1.getVx(), ecefFrame2.getVx(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getVy(), ecefFrame2.getVy(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getVz(), ecefFrame2.getVz(), LARGE_ABSOLUTE_ERROR);

            assertEquals(ecefFrame1.getCoordinateTransformation().getSourceType(),
                    ecefFrame2.getCoordinateTransformation().getSourceType());
            assertEquals(ecefFrame1.getCoordinateTransformation().getDestinationType(),
                    ecefFrame2.getCoordinateTransformation().getDestinationType());

            final var q1 = new Quaternion();
            ecefFrame1.getCoordinateTransformation().asRotation(q1);

            final var q2 = new Quaternion();
            ecefFrame2.getCoordinateTransformation().asRotation(q2);
            assertTrue(q1.equals(q2, LARGE_ABSOLUTE_ERROR));

            // velocity norm is the same either on ECEF or NED frame
            assertEquals(ecefFrame1.getVelocityNorm(), nedFrame.getVelocityNorm(), ABSOLUTE_ERROR);

            numValid++;
        }

        assertEquals(TIMES, numValid);
    }

    @Test
    void convertECEFtoNED_whenRandomFrame_roundTripsThroughNed()
            throws InvalidRotationMatrixException, InvalidSourceAndDestinationFrameTypeException,
            RotationException {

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

            final var ecefFrame1 = new ECEFFrame(x, y, z, vx, vy, vz, c);

            final var nedFrame = new NEDFrame();
            ECEFtoNEDFrameConverter.convertECEFtoNED(ecefFrame1, nedFrame);

            // convert back to ECEF
            final var ecefFrame2 = new ECEFFrame();
            NEDtoECEFFrameConverter.convertNEDtoECEF(nedFrame, ecefFrame2);

            // check
            assertEquals(ecefFrame1.getX(), ecefFrame2.getX(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getY(), ecefFrame2.getY(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getZ(), ecefFrame2.getZ(), LARGE_ABSOLUTE_ERROR);

            assertEquals(ecefFrame1.getVx(), ecefFrame2.getVx(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getVy(), ecefFrame2.getVy(), LARGE_ABSOLUTE_ERROR);
            assertEquals(ecefFrame1.getVz(), ecefFrame2.getVz(), LARGE_ABSOLUTE_ERROR);

            assertEquals(ecefFrame1.getCoordinateTransformation().getSourceType(),
                    ecefFrame2.getCoordinateTransformation().getSourceType());
            assertEquals(ecefFrame1.getCoordinateTransformation().getDestinationType(),
                    ecefFrame2.getCoordinateTransformation().getDestinationType());

            final var q1 = new Quaternion();
            ecefFrame1.getCoordinateTransformation().asRotation(q1);

            final var q2 = new Quaternion();
            ecefFrame2.getCoordinateTransformation().asRotation(q2);
            assertTrue(q1.equals(q2, LARGE_ABSOLUTE_ERROR));

            // velocity norm is the same either on ECEF or NED frame
            assertEquals(ecefFrame1.getVelocityNorm(), nedFrame.getVelocityNorm(), ABSOLUTE_ERROR);

            numValid++;
        }

        assertEquals(TIMES, numValid);
    }

    /**
     * Converts a frame located on the polar axis, at either the north or the south pole, and checks that position,
     * velocity and attitude are finite and have the expected values.
     *
     * @param sign 1.0 for the north pole, -1.0 for the south pole.
     * @throws InvalidRotationMatrixException                if a rotation matrix is not valid.
     * @throws InvalidSourceAndDestinationFrameTypeException if frame types are not valid.
     * @throws WrongSizeException                            if matrix sizes are not compatible.
     */
    @ParameterizedTest
    @ValueSource(doubles = {1.0, -1.0})
    void convertECEFtoNED_whenFrameIsOnPolarAxis_returnsFinitePositionVelocityAndAttitude(final double sign)
            throws InvalidRotationMatrixException, InvalidSourceAndDestinationFrameTypeException,
            WrongSizeException {

        final var polarRadius = Constants.EARTH_EQUATORIAL_RADIUS_WGS84
                * Math.sqrt(1.0 - Constants.EARTH_ECCENTRICITY_WGS84 * Constants.EARTH_ECCENTRICITY_WGS84);
        final var q = new Quaternion(POLAR_ATTITUDE_ANGLE, POLAR_ATTITUDE_ANGLE, POLAR_ATTITUDE_ANGLE);
        final var cbe = q.asInhomogeneousMatrix();
        final var c = new CoordinateTransformation(cbe, FrameType.BODY_FRAME,
                FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME);
        final var ecefFrame = new ECEFFrame(0.0, 0.0, sign * (polarRadius + POLAR_HEIGHT),
                POLAR_VX, POLAR_VY, POLAR_VZ, c);

        final var nedFrame = new NEDFrame();
        ECEFtoNEDFrameConverter.convertECEFtoNED(ecefFrame, nedFrame);

        // check position
        assertEquals(sign * Math.PI / 2.0, nedFrame.getLatitude(), ABSOLUTE_ERROR);
        assertEquals(0.0, nedFrame.getLongitude(), ABSOLUTE_ERROR);
        assertEquals(POLAR_HEIGHT, nedFrame.getHeight(), ABSOLUTE_ERROR);

        // check velocity
        assertEquals(-sign * POLAR_VX, nedFrame.getVn(), ABSOLUTE_ERROR);
        assertEquals(POLAR_VY, nedFrame.getVe(), ABSOLUTE_ERROR);
        assertEquals(-sign * POLAR_VZ, nedFrame.getVd(), ABSOLUTE_ERROR);

        // check attitude
        final var cbn = nedFrame.getCoordinateTransformation();
        assertEquals(FrameType.BODY_FRAME, cbn.getSourceType());
        assertEquals(FrameType.LOCAL_NAVIGATION_FRAME, cbn.getDestinationType());

        final var expected = CoordinateTransformation.ecefToNedMatrix(sign * Math.PI / 2.0, 0.0);
        expected.multiply(cbe);
        assertTrue(expected.equals(cbn.getMatrix(), ABSOLUTE_ERROR));
    }
}
