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
package com.irurueta.navigation.gnss;

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.ECEFVelocity;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;
import com.irurueta.units.Speed;
import com.irurueta.units.SpeedUnit;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link GNSSMeasurement}.
 */
class GNSSMeasurementBuilderTest {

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
     * Value of the first scalar property.
     */
    private static final double FIRST = 8.0;

    /**
     * Value of the second scalar property.
     */
    private static final double SECOND = 9.0;

    /**
     * Value to be overwritten by a later call.
     */
    private static final double OTHER = 7.0;

    /**
     * Checks that each call creates a new builder.
     */
    @Test
    void builder_whenCalledTwice_returnsDifferentBuilders() {
        assertNotSame(GNSSMeasurement.builder(), GNSSMeasurement.builder());
    }

    /**
     * Checks that an empty builder builds a default instance.
     */
    @Test
    void build_whenEmpty_equalsDefaultInstance() {
        assertEquals(new GNSSMeasurement(), GNSSMeasurement.builder().build());
    }

    /**
     * Checks that each build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = GNSSMeasurement.builder();

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks position given as coordinates.
     */
    @Test
    void position_whenCoordinates_setsPosition() {
        final var instance = GNSSMeasurement.builder()
                .position(X, Y, Z)
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
    }

    /**
     * Checks position given as distances.
     */
    @Test
    void position_whenDistances_setsPosition() {
        final var instance = GNSSMeasurement.builder()
                .position(new Distance(X, DistanceUnit.METER),
                        new Distance(Y, DistanceUnit.METER), new Distance(Z, DistanceUnit.METER))
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
    }

    /**
     * Checks position given as a point.
     */
    @Test
    void position_whenPoint_setsPosition() {
        final var instance = GNSSMeasurement.builder()
                .position(new InhomogeneousPoint3D(X, Y, Z))
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
    }

    /**
     * Checks position given as an ECEF position.
     */
    @Test
    void position_whenEcefPosition_setsPosition() {
        final var instance = GNSSMeasurement.builder()
                .position(new ECEFPosition(X, Y, Z))
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
    }

    /**
     * Checks velocity given as coordinates.
     */
    @Test
    void velocity_whenCoordinates_setsVelocity() {
        final var instance = GNSSMeasurement.builder()
                .velocity(VX, VY, VZ)
                .build();

        assertEquals(VX, instance.getVx());
        assertEquals(VY, instance.getVy());
        assertEquals(VZ, instance.getVz());
    }

    /**
     * Checks velocity given as speeds.
     */
    @Test
    void velocity_whenSpeeds_setsVelocity() {
        final var instance = GNSSMeasurement.builder()
                .velocity(new Speed(VX, SpeedUnit.METERS_PER_SECOND),
                        new Speed(VY, SpeedUnit.METERS_PER_SECOND), new Speed(VZ, SpeedUnit.METERS_PER_SECOND))
                .build();

        assertEquals(VX, instance.getVx());
        assertEquals(VY, instance.getVy());
        assertEquals(VZ, instance.getVz());
    }

    /**
     * Checks velocity given as an ECEF velocity.
     */
    @Test
    void velocity_whenEcefVelocity_setsVelocity() {
        final var instance = GNSSMeasurement.builder()
                .velocity(new ECEFVelocity(VX, VY, VZ))
                .build();

        assertEquals(VX, instance.getVx());
        assertEquals(VY, instance.getVy());
        assertEquals(VZ, instance.getVz());
    }

    /**
     * Checks that the last position wins.
     */
    @Test
    void position_whenCalledTwice_lastCallWins() {
        final var instance = GNSSMeasurement.builder()
                .position(OTHER, OTHER, OTHER)
                .position(new ECEFPosition(X, Y, Z))
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
    }

    /**
     * Checks that the last velocity wins.
     */
    @Test
    void velocity_whenCalledTwice_lastCallWins() {
        final var instance = GNSSMeasurement.builder()
                .velocity(new ECEFVelocity(OTHER, OTHER, OTHER))
                .velocity(VX, VY, VZ)
                .build();

        assertEquals(VX, instance.getVx());
        assertEquals(VY, instance.getVy());
        assertEquals(VZ, instance.getVz());
    }

    /**
     * Checks that a null position is rejected.
     */
    @Test
    void build_whenPositionIsNull_throwsNullPointerException() {
        final var builder = GNSSMeasurement.builder().position((Point3D) null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks that a null velocity is rejected.
     */
    @Test
    void build_whenVelocityIsNull_throwsNullPointerException() {
        final var builder = GNSSMeasurement.builder().velocity((ECEFVelocity) null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks position and velocity given together.
     */
    @Test
    void positionAndVelocity_whenProvided_setsPositionAndVelocity() {
        final var instance = GNSSMeasurement.builder()
                .positionAndVelocity(new ECEFPositionAndVelocity(X, Y, Z, VX, VY, VZ))
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
        assertEquals(VX, instance.getVx());
        assertEquals(VY, instance.getVy());
        assertEquals(VZ, instance.getVz());
    }

    /**
     * Checks that a later call replaces both values.
     */
    @Test
    void positionAndVelocity_whenCalledAfterPositionAndVelocity_replacesBoth() {
        final var instance = GNSSMeasurement.builder()
                .position(OTHER, OTHER, OTHER)
                .velocity(OTHER, OTHER, OTHER)
                .positionAndVelocity(new ECEFPositionAndVelocity(X, Y, Z, VX, VY, VZ))
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
        assertEquals(VX, instance.getVx());
        assertEquals(VY, instance.getVy());
        assertEquals(VZ, instance.getVz());
    }

    /**
     * Checks that a later position keeps the velocity.
     */
    @Test
    void position_whenCalledAfterPositionAndVelocity_replacesOnlyPosition() {
        final var instance = GNSSMeasurement.builder()
                .positionAndVelocity(new ECEFPositionAndVelocity(OTHER, OTHER, OTHER, VX, VY, VZ))
                .position(X, Y, Z)
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
        assertEquals(VX, instance.getVx());
        assertEquals(VY, instance.getVy());
        assertEquals(VZ, instance.getVz());
    }

    /**
     * Checks that a later velocity keeps the position.
     */
    @Test
    void velocity_whenCalledAfterPositionAndVelocity_replacesOnlyVelocity() {
        final var instance = GNSSMeasurement.builder()
                .positionAndVelocity(new ECEFPositionAndVelocity(X, Y, Z, OTHER, OTHER, OTHER))
                .velocity(VX, VY, VZ)
                .build();

        assertEquals(X, instance.getX());
        assertEquals(Y, instance.getY());
        assertEquals(Z, instance.getZ());
        assertEquals(VX, instance.getVx());
        assertEquals(VY, instance.getVy());
        assertEquals(VZ, instance.getVz());
    }

    /**
     * Checks that a null value is rejected.
     */
    @Test
    void build_whenPositionAndVelocityIsNull_throwsNullPointerException() {
        final var builder = GNSSMeasurement.builder().positionAndVelocity(null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks the value given as a double.
     */
    @Test
    void pseudoRange_whenDouble_setsValue() {
        final var instance = GNSSMeasurement.builder()
                .pseudoRange(FIRST)
                .build();

        assertEquals(FIRST, instance.getPseudoRange());
    }

    /**
     * Checks the value given with units.
     */
    @Test
    void pseudoRange_whenDistance_setsValue() {
        final var instance = GNSSMeasurement.builder()
                .pseudoRange(new Distance(FIRST, DistanceUnit.METER))
                .build();

        assertEquals(FIRST, instance.getPseudoRange());
    }

    /**
     * Checks that the last value wins.
     */
    @Test
    void pseudoRange_whenCalledTwice_lastCallWins() {
        final var instance = GNSSMeasurement.builder()
                .pseudoRange(new Distance(OTHER, DistanceUnit.METER))
                .pseudoRange(FIRST)
                .build();

        assertEquals(FIRST, instance.getPseudoRange());
    }

    /**
     * Checks that a null value is rejected.
     */
    @Test
    void build_whenPseudoRangeIsNull_throwsNullPointerException() {
        final var builder = GNSSMeasurement.builder().pseudoRange((Distance) null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks the value given as a double.
     */
    @Test
    void pseudoRate_whenDouble_setsValue() {
        final var instance = GNSSMeasurement.builder()
                .pseudoRate(SECOND)
                .build();

        assertEquals(SECOND, instance.getPseudoRate());
    }

    /**
     * Checks the value given with units.
     */
    @Test
    void pseudoRate_whenSpeed_setsValue() {
        final var instance = GNSSMeasurement.builder()
                .pseudoRate(new Speed(SECOND, SpeedUnit.METERS_PER_SECOND))
                .build();

        assertEquals(SECOND, instance.getPseudoRate());
    }

    /**
     * Checks that the last value wins.
     */
    @Test
    void pseudoRate_whenCalledTwice_lastCallWins() {
        final var instance = GNSSMeasurement.builder()
                .pseudoRate(new Speed(OTHER, SpeedUnit.METERS_PER_SECOND))
                .pseudoRate(SECOND)
                .build();

        assertEquals(SECOND, instance.getPseudoRate());
    }

    /**
     * Checks that a null value is rejected.
     */
    @Test
    void build_whenPseudoRateIsNull_throwsNullPointerException() {
        final var builder = GNSSMeasurement.builder().pseudoRate((Speed) null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks that the call order is irrelevant.
     */
    @Test
    void build_whenCallsAreInAnyOrder_returnsEqualInstances() {
        final var instance1 = GNSSMeasurement.builder()
                .position(X, Y, Z)
                .velocity(VX, VY, VZ)
                .pseudoRange(FIRST)
                .pseudoRate(SECOND)
                .build();
        final var instance2 = GNSSMeasurement.builder()
                .pseudoRate(SECOND)
                .pseudoRange(FIRST)
                .velocity(VX, VY, VZ)
                .position(X, Y, Z)
                .build();

        assertEquals(instance1, instance2);
        assertEquals(new GNSSMeasurement(FIRST, SECOND, X, Y, Z, VX, VY, VZ), instance1);
    }
}
