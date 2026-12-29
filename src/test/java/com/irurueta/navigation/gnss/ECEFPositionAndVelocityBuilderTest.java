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
 * Tests of the builder of {@link ECEFPositionAndVelocity}.
 */
class ECEFPositionAndVelocityBuilderTest {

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
        assertNotSame(ECEFPositionAndVelocity.builder(), ECEFPositionAndVelocity.builder());
    }

    /**
     * Checks that an empty builder builds a default instance.
     */
    @Test
    void build_whenEmpty_equalsDefaultInstance() {
        assertEquals(new ECEFPositionAndVelocity(), ECEFPositionAndVelocity.builder().build());
    }

    /**
     * Checks that each build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = ECEFPositionAndVelocity.builder();

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks position given as coordinates.
     */
    @Test
    void position_whenCoordinates_setsPosition() {
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var instance = ECEFPositionAndVelocity.builder()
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
        final var builder = ECEFPositionAndVelocity.builder().position((Point3D) null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks that a null velocity is rejected.
     */
    @Test
    void build_whenVelocityIsNull_throwsNullPointerException() {
        final var builder = ECEFPositionAndVelocity.builder().velocity((ECEFVelocity) null);

        assertThrows(NullPointerException.class, builder::build);
    }

    /**
     * Checks that the call order is irrelevant.
     */
    @Test
    void build_whenCallsAreInAnyOrder_returnsEqualInstances() {
        final var instance1 = ECEFPositionAndVelocity.builder()
                .position(X, Y, Z)
                .velocity(VX, VY, VZ)
                .build();
        final var instance2 = ECEFPositionAndVelocity.builder()
                .velocity(VX, VY, VZ)
                .position(X, Y, Z)
                .build();

        assertEquals(instance1, instance2);
        assertEquals(new ECEFPositionAndVelocity(X, Y, Z, VX, VY, VZ), instance1);
    }
}
