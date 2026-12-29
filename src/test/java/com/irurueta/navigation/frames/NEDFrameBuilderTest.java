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
package com.irurueta.navigation.frames;

import com.irurueta.geometry.Quaternion;
import com.irurueta.units.Angle;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;
import com.irurueta.units.Speed;
import com.irurueta.units.SpeedUnit;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link NEDFrame}.
 */
class NEDFrameBuilderTest {

    /**
     * First velocity coordinate expressed in meters per second.
     */
    private static final double VX = 4.0;

    /**
     * Second velocity coordinate expressed in meters per second.
     */
    private static final double VY = 5.0;

    /**
     * Third velocity coordinate expressed in meters per second.
     */
    private static final double VZ = 6.0;

    /**
     * Value used to be overwritten by a later call.
     */
    private static final double OTHER = 7.0;

    /**
     * Roll angle expressed in radians.
     */
    private static final double ROLL = 0.1;

    /**
     * Pitch angle expressed in radians.
     */
    private static final double PITCH = 0.2;

    /**
     * Yaw angle expressed in radians.
     */
    private static final double YAW = 0.3;

    /**
     * Latitude expressed in radians.
     */
    private static final double LATITUDE = 0.4;

    /**
     * Longitude expressed in radians.
     */
    private static final double LONGITUDE = 0.5;

    /**
     * Height expressed in meters.
     */
    private static final double HEIGHT = 100.0;

    /**
     * Checks that each call creates a new builder.
     */
    @Test
    void builder_whenCalledTwice_returnsDifferentBuilders() {
        assertNotSame(NEDFrame.builder(), NEDFrame.builder());
    }

    /**
     * Checks that an empty builder builds a default frame.
     */
    @Test
    void build_whenEmpty_equalsDefaultFrame() {
        assertEquals(new NEDFrame(), NEDFrame.builder().build());
    }

    /**
     * Checks position given as doubles.
     */
    @Test
    void position_whenDoubles_setsPosition() {
        final var frame = NEDFrame.builder()
                .position(LATITUDE, LONGITUDE, HEIGHT)
                .build();

        assertEquals(LATITUDE, frame.getLatitude());
        assertEquals(LONGITUDE, frame.getLongitude());
        assertEquals(HEIGHT, frame.getHeight());
    }

    /**
     * Checks position with height as distance.
     */
    @Test
    void position_whenDoublesAndHeightDistance_setsPosition() {
        final var frame = NEDFrame.builder()
                .position(LATITUDE, LONGITUDE, new Distance(HEIGHT, DistanceUnit.METER))
                .build();

        assertEquals(LATITUDE, frame.getLatitude());
        assertEquals(LONGITUDE, frame.getLongitude());
        assertEquals(HEIGHT, frame.getHeight());
    }

    /**
     * Checks position with angles.
     */
    @Test
    void position_whenAnglesAndHeight_setsPosition() {
        final var frame = NEDFrame.builder()
                .position(new Angle(LATITUDE, AngleUnit.RADIANS),
                        new Angle(LONGITUDE, AngleUnit.RADIANS), HEIGHT)
                .build();

        assertEquals(LATITUDE, frame.getLatitude());
        assertEquals(LONGITUDE, frame.getLongitude());
        assertEquals(HEIGHT, frame.getHeight());
    }

    /**
     * Checks position with angles and distance.
     */
    @Test
    void position_whenAnglesAndHeightDistance_setsPosition() {
        final var frame = NEDFrame.builder()
                .position(new Angle(LATITUDE, AngleUnit.RADIANS),
                        new Angle(LONGITUDE, AngleUnit.RADIANS),
                        new Distance(HEIGHT, DistanceUnit.METER))
                .build();

        assertEquals(LATITUDE, frame.getLatitude());
        assertEquals(LONGITUDE, frame.getLongitude());
        assertEquals(HEIGHT, frame.getHeight());
    }

    /**
     * Checks position given as a NED position.
     */
    @Test
    void position_whenNedPosition_setsPosition() {
        final var frame = NEDFrame.builder()
                .position(new NEDPosition(LATITUDE, LONGITUDE, HEIGHT))
                .build();

        assertEquals(LATITUDE, frame.getLatitude());
        assertEquals(LONGITUDE, frame.getLongitude());
        assertEquals(HEIGHT, frame.getHeight());
    }

    /**
     * Checks velocity given as doubles.
     */
    @Test
    void velocity_whenDoubles_setsVelocity() {
        final var frame = NEDFrame.builder()
                .velocity(VX, VY, VZ)
                .build();

        assertEquals(VX, frame.getVn());
        assertEquals(VY, frame.getVe());
        assertEquals(VZ, frame.getVd());
    }

    /**
     * Checks velocity given as speeds.
     */
    @Test
    void velocity_whenSpeeds_setsVelocity() {
        final var frame = NEDFrame.builder()
                .velocity(new Speed(VX, SpeedUnit.METERS_PER_SECOND),
                        new Speed(VY, SpeedUnit.METERS_PER_SECOND), new Speed(VZ, SpeedUnit.METERS_PER_SECOND))
                .build();

        assertEquals(VX, frame.getVn());
        assertEquals(VY, frame.getVe());
        assertEquals(VZ, frame.getVd());
    }

    /**
     * Checks velocity given as a NED velocity.
     */
    @Test
    void velocity_whenNedVelocity_setsVelocity() {
        final var frame = NEDFrame.builder()
                .velocity(new NEDVelocity(VX, VY, VZ))
                .build();

        assertEquals(VX, frame.getVn());
        assertEquals(VY, frame.getVe());
        assertEquals(VZ, frame.getVd());
    }

    /**
     * Checks that the last position wins.
     */
    @Test
    void position_whenCalledTwice_lastCallWins() {
        final var frame = NEDFrame.builder()
                .position(new NEDPosition(OTHER, OTHER, OTHER))
                .position(LATITUDE, LONGITUDE, HEIGHT)
                .build();

        assertEquals(LATITUDE, frame.getLatitude());
        assertEquals(LONGITUDE, frame.getLongitude());
        assertEquals(HEIGHT, frame.getHeight());
    }

    /**
     * Checks that the last velocity wins.
     */
    @Test
    void velocity_whenCalledTwice_lastCallWins() {
        final var frame = NEDFrame.builder()
                .velocity(OTHER, OTHER, OTHER)
                .velocity(new NEDVelocity(VX, VY, VZ))
                .build();

        assertEquals(VX, frame.getVn());
        assertEquals(VY, frame.getVe());
        assertEquals(VZ, frame.getVd());
    }

    /**
     * Checks that a null position is rejected.
     */
    @Test
    void build_whenPositionIsNull_throwsNullPointerException() {
        final var builder = NEDFrame.builder().position((NEDPosition) null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks that the transformation reaches the getter as a copy.
     *
     * @throws InvalidSourceAndDestinationFrameTypeException never.
     */
    @Test
    void coordinateTransformation_whenValid_frameReceivesEqualCopy()
            throws InvalidSourceAndDestinationFrameTypeException {
        final var c = createTransformation();

        final var frame = NEDFrame.builder().coordinateTransformation(c).build();

        assertEquals(c, frame.getCoordinateTransformation());
    }

    /**
     * Checks that an invalid source type is rejected immediately.
     */
    @Test
    void coordinateTransformation_whenSourceTypeIsInvalid_throwsException() {
        final var builder = NEDFrame.builder();
        final var c = new CoordinateTransformation(FrameType.LOCAL_NAVIGATION_FRAME, FrameType.LOCAL_NAVIGATION_FRAME);

        assertThrows(InvalidSourceAndDestinationFrameTypeException.class, () -> builder.coordinateTransformation(c));
    }

    /**
     * Checks that an invalid destination type is rejected immediately.
     */
    @Test
    void coordinateTransformation_whenDestinationTypeIsInvalid_throwsException() {
        final var builder = NEDFrame.builder();
        final var c = new CoordinateTransformation(FrameType.BODY_FRAME, FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME);

        assertThrows(InvalidSourceAndDestinationFrameTypeException.class, () -> builder.coordinateTransformation(c));
    }

    /**
     * Checks that a null transformation is rejected.
     */
    @Test
    void coordinateTransformation_whenNull_throwsNullPointerException() {
        final var builder = NEDFrame.builder();

        assertThrows(NullPointerException.class, () -> builder.coordinateTransformation(null));
    }

    /**
     * Checks that the builder keeps a copy of the transformation.
     *
     * @throws InvalidSourceAndDestinationFrameTypeException never.
     */
    @Test
    void build_whenTransformationChangedAfterCall_frameIsNotAffected()
            throws InvalidSourceAndDestinationFrameTypeException {
        final var c = createTransformation();
        final var expected = createTransformation();
        final var builder = NEDFrame.builder().coordinateTransformation(c);

        c.setDestinationType(FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME);
        c.setEulerAngles(YAW, ROLL, PITCH);

        assertEquals(expected, builder.build().getCoordinateTransformation());
    }

    /**
     * Checks that every built frame has its own copy of the transformation.
     *
     * @throws InvalidSourceAndDestinationFrameTypeException never.
     */
    @Test
    void build_whenCalledTwice_framesDoNotShareTransformation() throws InvalidSourceAndDestinationFrameTypeException {
        final var builder = NEDFrame.builder().coordinateTransformation(createTransformation());

        final var frame1 = builder.build();
        final var frame2 = builder.build();
        frame1.setCoordinateTransformationRotation(new Quaternion());

        assertNotSame(frame1, frame2);
        assertEquals(createTransformation(), frame2.getCoordinateTransformation());
    }

    /**
     * Checks that the call order is irrelevant.
     *
     * @throws InvalidSourceAndDestinationFrameTypeException never.
     */
    @Test
    void build_whenCallsAreInAnyOrder_returnsEqualFrames() throws InvalidSourceAndDestinationFrameTypeException {
        final var c = createTransformation();

        final var frame1 = NEDFrame.builder()
                .position(LATITUDE, LONGITUDE, HEIGHT)
                .velocity(VX, VY, VZ)
                .coordinateTransformation(c)
                .build();
        final var frame2 = NEDFrame.builder()
                .coordinateTransformation(c)
                .velocity(VX, VY, VZ)
                .position(LATITUDE, LONGITUDE, HEIGHT)
                .build();

        assertEquals(frame1, frame2);
        assertEquals(new NEDFrame(LATITUDE, LONGITUDE, HEIGHT, VX, VY, VZ, createTransformation()), frame1);
    }

    /**
     * Creates a non-identity body to frame coordinate transformation.
     *
     * @return a coordinate transformation.
     */
    private static CoordinateTransformation createTransformation() {
        return new CoordinateTransformation(ROLL, PITCH, YAW, FrameType.BODY_FRAME, FrameType.LOCAL_NAVIGATION_FRAME);
    }
}
