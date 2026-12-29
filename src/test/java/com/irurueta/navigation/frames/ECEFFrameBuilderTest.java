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

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.navigation.gnss.ECEFPositionAndVelocity;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;
import com.irurueta.units.Speed;
import com.irurueta.units.SpeedUnit;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link ECEFFrame}.
 */
class ECEFFrameBuilderTest {

    /**
     * First position coordinate expressed in meters.
     */
    private static final double X = 1.0;

    /**
     * Second position coordinate expressed in meters.
     */
    private static final double Y = 2.0;

    /**
     * Third position coordinate expressed in meters.
     */
    private static final double Z = 3.0;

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
     * Checks that each call creates a new builder.
     */
    @Test
    void builder_whenCalledTwice_returnsDifferentBuilders() {
        assertNotSame(ECEFFrame.builder(), ECEFFrame.builder());
    }

    /**
     * Checks that an empty builder builds a default frame.
     */
    @Test
    void build_whenEmpty_equalsDefaultFrame() {
        assertEquals(new ECEFFrame(), ECEFFrame.builder().build());
    }

    /**
     * Checks position given as coordinates.
     */
    @Test
    void position_whenCoordinates_setsPosition() {
        final var frame = ECEFFrame.builder().position(X, Y, Z).build();

        assertEquals(X, frame.getX());
        assertEquals(Y, frame.getY());
        assertEquals(Z, frame.getZ());
    }

    /**
     * Checks position given as distances.
     */
    @Test
    void position_whenDistances_setsPosition() {
        final var frame = ECEFFrame.builder().position(new Distance(X, DistanceUnit.METER),
                new Distance(Y, DistanceUnit.METER), new Distance(Z, DistanceUnit.METER)).build();

        assertEquals(X, frame.getX());
        assertEquals(Y, frame.getY());
        assertEquals(Z, frame.getZ());
    }

    /**
     * Checks position given as a point.
     */
    @Test
    void position_whenPoint_setsPosition() {
        final var frame = ECEFFrame.builder().position(new InhomogeneousPoint3D(X, Y, Z)).build();

        assertEquals(X, frame.getX());
        assertEquals(Y, frame.getY());
        assertEquals(Z, frame.getZ());
    }

    /**
     * Checks velocity given as coordinates.
     */
    @Test
    void velocity_whenCoordinates_setsVelocity() {
        final var frame = ECEFFrame.builder().velocity(VX, VY, VZ).build();

        assertEquals(VX, frame.getVx());
        assertEquals(VY, frame.getVy());
        assertEquals(VZ, frame.getVz());
    }

    /**
     * Checks velocity given as speeds.
     */
    @Test
    void velocity_whenSpeeds_setsVelocity() {
        final var frame = ECEFFrame.builder().velocity(new Speed(VX, SpeedUnit.METERS_PER_SECOND),
                new Speed(VY, SpeedUnit.METERS_PER_SECOND), new Speed(VZ, SpeedUnit.METERS_PER_SECOND)).build();

        assertEquals(VX, frame.getVx());
        assertEquals(VY, frame.getVy());
        assertEquals(VZ, frame.getVz());
    }

    /**
     * Checks position given as an ECEF position.
     */
    @Test
    void position_whenEcefPosition_setsPosition() {
        final var frame = ECEFFrame.builder().position(new ECEFPosition(X, Y, Z)).build();

        assertEquals(X, frame.getX());
        assertEquals(Y, frame.getY());
        assertEquals(Z, frame.getZ());
    }

    /**
     * Checks velocity given as an ECEF velocity.
     */
    @Test
    void velocity_whenEcefVelocity_setsVelocity() {
        final var frame = ECEFFrame.builder().velocity(new ECEFVelocity(VX, VY, VZ)).build();

        assertEquals(VX, frame.getVx());
        assertEquals(VY, frame.getVy());
        assertEquals(VZ, frame.getVz());
    }

    /**
     * Checks position and velocity given together.
     */
    @Test
    void positionAndVelocity_whenProvided_setsPositionAndVelocity() {
        final var frame = ECEFFrame.builder()
                .positionAndVelocity(new ECEFPositionAndVelocity(X, Y, Z, VX, VY, VZ))
                .build();

        assertEquals(X, frame.getX());
        assertEquals(Y, frame.getY());
        assertEquals(Z, frame.getZ());
        assertEquals(VX, frame.getVx());
        assertEquals(VY, frame.getVy());
        assertEquals(VZ, frame.getVz());
    }

    /**
     * Checks that a later call replaces both values.
     */
    @Test
    void positionAndVelocity_whenCalledAfterPositionAndVelocity_replacesBoth() {
        final var frame = ECEFFrame.builder()
                .position(OTHER, OTHER, OTHER)
                .velocity(OTHER, OTHER, OTHER)
                .positionAndVelocity(new ECEFPositionAndVelocity(X, Y, Z, VX, VY, VZ))
                .build();

        assertEquals(createExpectedFrame(), frame);
    }

    /**
     * Checks that a later position keeps the velocity.
     */
    @Test
    void position_whenCalledAfterPositionAndVelocity_replacesOnlyPosition() {
        final var frame = ECEFFrame.builder()
                .positionAndVelocity(new ECEFPositionAndVelocity(OTHER, OTHER, OTHER, VX, VY, VZ))
                .position(X, Y, Z)
                .build();

        assertEquals(createExpectedFrame(), frame);
    }

    /**
     * Checks that a later velocity keeps the position.
     */
    @Test
    void velocity_whenCalledAfterPositionAndVelocity_replacesOnlyVelocity() {
        final var frame = ECEFFrame.builder()
                .positionAndVelocity(new ECEFPositionAndVelocity(X, Y, Z, OTHER, OTHER, OTHER))
                .velocity(VX, VY, VZ)
                .build();

        assertEquals(createExpectedFrame(), frame);
    }

    /**
     * Checks that null values are rejected.
     */
    @Test
    void build_whenPositionAndVelocityIsNull_throwsNullPointerException() {
        final var builder = ECEFFrame.builder().positionAndVelocity(null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks that the last position wins.
     */
    @Test
    void position_whenCalledTwice_lastCallWins() {
        final var frame = ECEFFrame.builder()
                .position(new InhomogeneousPoint3D(OTHER, OTHER, OTHER))
                .position(X, Y, Z)
                .build();

        assertEquals(X, frame.getX());
        assertEquals(Y, frame.getY());
        assertEquals(Z, frame.getZ());
    }

    /**
     * Checks that the last velocity wins.
     */
    @Test
    void velocity_whenCalledTwice_lastCallWins() {
        final var frame = ECEFFrame.builder()
                .velocity(OTHER, OTHER, OTHER)
                .velocity(VX, VY, VZ)
                .build();

        assertEquals(VX, frame.getVx());
        assertEquals(VY, frame.getVy());
        assertEquals(VZ, frame.getVz());
    }

    /**
     * Checks that a null point is rejected.
     */
    @Test
    void build_whenPointIsNull_throwsNullPointerException() {
        final var builder = ECEFFrame.builder().position((Point3D) null);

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

        final var frame = ECEFFrame.builder().coordinateTransformation(c).build();

        assertEquals(c, frame.getCoordinateTransformation());
    }

    /**
     * Checks that an invalid source type is rejected immediately.
     */
    @Test
    void coordinateTransformation_whenSourceTypeIsInvalid_throwsException() {
        final var builder = ECEFFrame.builder();
        final var c = new CoordinateTransformation(
                FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME, FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME);

        assertThrows(InvalidSourceAndDestinationFrameTypeException.class, () -> builder.coordinateTransformation(c));
    }

    /**
     * Checks that an invalid destination type is rejected immediately.
     */
    @Test
    void coordinateTransformation_whenDestinationTypeIsInvalid_throwsException() {
        final var builder = ECEFFrame.builder();
        final var c = new CoordinateTransformation(FrameType.BODY_FRAME, FrameType.LOCAL_NAVIGATION_FRAME);

        assertThrows(InvalidSourceAndDestinationFrameTypeException.class, () -> builder.coordinateTransformation(c));
    }

    /**
     * Checks that a null transformation is rejected.
     */
    @Test
    void coordinateTransformation_whenNull_throwsNullPointerException() {
        final var builder = ECEFFrame.builder();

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
        final var builder = ECEFFrame.builder().coordinateTransformation(c);

        c.setDestinationType(FrameType.LOCAL_NAVIGATION_FRAME);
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
        final var builder = ECEFFrame.builder().coordinateTransformation(createTransformation());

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

        final var frame1 = ECEFFrame.builder()
                .position(X, Y, Z)
                .velocity(VX, VY, VZ)
                .coordinateTransformation(c)
                .build();
        final var frame2 = ECEFFrame.builder()
                .coordinateTransformation(c)
                .velocity(VX, VY, VZ)
                .position(X, Y, Z)
                .build();

        assertEquals(frame1, frame2);
        assertEquals(new ECEFFrame(X, Y, Z, VX, VY, VZ, createTransformation()), frame1);
    }

    /**
     * Creates the frame expected to hold the test position and velocity, with the default transformation.
     *
     * @return the expected frame.
     */
    private static ECEFFrame createExpectedFrame() {
        final var frame = new ECEFFrame();
        frame.setCoordinates(X, Y, Z);
        frame.setVelocityCoordinates(VX, VY, VZ);
        return frame;
    }

    /**
     * Creates a non-identity body to frame coordinate transformation.
     *
     * @return a coordinate transformation.
     */
    private static CoordinateTransformation createTransformation() {
        return new CoordinateTransformation(ROLL, PITCH, YAW,
                FrameType.BODY_FRAME, FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME);
    }
}
