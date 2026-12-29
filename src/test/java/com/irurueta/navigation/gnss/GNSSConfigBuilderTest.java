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
import com.irurueta.units.Angle;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;
import com.irurueta.units.Speed;
import com.irurueta.units.SpeedUnit;
import com.irurueta.units.Time;
import com.irurueta.units.TimeUnit;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link GNSSConfig}.
 */
class GNSSConfigBuilderTest {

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
     * Value to be overwritten by a later call.
     */
    private static final double OTHER = 7.0;

    /**
     * Tolerance of unit conversions.
     */
    private static final double ERROR = 1e-9;

    /**
     * Number of satellites.
     */
    private static final int SATELLITES = 30;

    /**
     * Value of property epochInterval.
     */
    private static final double EPOCH_INTERVAL = 0.5;

    /**
     * Value of property orbitalRadiusOfSatellites.
     */
    private static final double ORBITAL_RADIUS = 2.0e7;

    /**
     * Value of property satellitesInclinationDegrees.
     */
    private static final double INCLINATION = 50.0;

    /**
     * Value of property constellationLongitudeOffsetDegrees.
     */
    private static final double LONGITUDE_OFFSET = 10.0;

    /**
     * Value of property constellationTimingOffset.
     */
    private static final double TIMING_OFFSET = 11.0;

    /**
     * Value of property maskAngleDegrees.
     */
    private static final double MASK_ANGLE = 15.0;

    /**
     * Value of property sisErrorSD.
     */
    private static final double SIS_ERROR = 1.5;

    /**
     * Value of property zenithIonosphereErrorSD.
     */
    private static final double IONOSPHERE_ERROR = 2.5;

    /**
     * Value of property zenithTroposphereErrorSD.
     */
    private static final double TROPOSPHERE_ERROR = 0.25;

    /**
     * Value of property codeTrackingErrorSD.
     */
    private static final double CODE_TRACKING_ERROR = 1.25;

    /**
     * Value of property rangeRateTrackingErrorSD.
     */
    private static final double RANGE_RATE_ERROR = 0.05;

    /**
     * Value of property initialReceiverClockOffset.
     */
    private static final double CLOCK_OFFSET = 9000.0;

    /**
     * Value of property initialReceiverClockDrift.
     */
    private static final double CLOCK_DRIFT = 90.0;

    /**
     * Checks that each call creates a new builder.
     */
    @Test
    void builder_whenCalledTwice_returnsDifferentBuilders() {
        assertNotSame(GNSSConfig.builder(), GNSSConfig.builder());
    }

    /**
     * Checks that an empty builder builds a default configuration.
     */
    @Test
    void build_whenEmpty_equalsDefaultConfig() {
        assertEquals(new GNSSConfig(), GNSSConfig.builder().build());
    }

    /**
     * Checks that each build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = GNSSConfig.builder();

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks the position given as Coordinates.
     */
    @Test
    void initialEstimatedEcefPosition_whenCoordinates_setsPosition() {
        final var config = GNSSConfig.builder()
                .initialEstimatedEcefPosition(X, Y, Z)
                .build();

        assertEquals(X, config.getInitialEstimatedEcefPositionX());
        assertEquals(Y, config.getInitialEstimatedEcefPositionY());
        assertEquals(Z, config.getInitialEstimatedEcefPositionZ());
    }

    /**
     * Checks the position given as Distances.
     */
    @Test
    void initialEstimatedEcefPosition_whenDistances_setsPosition() {
        final var config = GNSSConfig.builder()
                .initialEstimatedEcefPosition(new Distance(X, DistanceUnit.METER),
                        new Distance(Y, DistanceUnit.METER), new Distance(Z, DistanceUnit.METER))
                .build();

        assertEquals(X, config.getInitialEstimatedEcefPositionX());
        assertEquals(Y, config.getInitialEstimatedEcefPositionY());
        assertEquals(Z, config.getInitialEstimatedEcefPositionZ());
    }

    /**
     * Checks the position given as EcefPosition.
     */
    @Test
    void initialEstimatedEcefPosition_whenEcefPosition_setsPosition() {
        final var config = GNSSConfig.builder()
                .initialEstimatedEcefPosition(new ECEFPosition(X, Y, Z))
                .build();

        assertEquals(X, config.getInitialEstimatedEcefPositionX());
        assertEquals(Y, config.getInitialEstimatedEcefPositionY());
        assertEquals(Z, config.getInitialEstimatedEcefPositionZ());
    }

    /**
     * Checks the position given as Point.
     */
    @Test
    void initialEstimatedEcefPosition_whenPoint_setsPosition() {
        final var config = GNSSConfig.builder()
                .initialEstimatedEcefPosition(new InhomogeneousPoint3D(X, Y, Z))
                .build();

        assertEquals(X, config.getInitialEstimatedEcefPositionX());
        assertEquals(Y, config.getInitialEstimatedEcefPositionY());
        assertEquals(Z, config.getInitialEstimatedEcefPositionZ());
    }

    /**
     * Checks the number of satellites.
     */
    @Test
    void numberOfSatellites_whenValid_setsValue() {
        final var config = GNSSConfig.builder()
                .numberOfSatellites(SATELLITES)
                .build();

        assertEquals(SATELLITES, config.getNumberOfSatellites());
    }

    /**
     * Checks the value of epochInterval given as a double.
     */
    @Test
    void epochInterval_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .epochInterval(EPOCH_INTERVAL)
                .build();

        assertEquals(EPOCH_INTERVAL, config.getEpochInterval(), ERROR);
    }

    /**
     * Checks the value of epochInterval given with units.
     */
    @Test
    void epochInterval_whenTime_setsValue() {
        final var config = GNSSConfig.builder()
                .epochInterval(new Time(EPOCH_INTERVAL, TimeUnit.SECOND))
                .build();

        assertEquals(EPOCH_INTERVAL, config.getEpochInterval(), ERROR);
    }

    /**
     * Checks the value of orbitalRadiusOfSatellites given as a double.
     */
    @Test
    void orbitalRadiusOfSatellites_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .orbitalRadiusOfSatellites(ORBITAL_RADIUS)
                .build();

        assertEquals(ORBITAL_RADIUS, config.getOrbitalRadiusOfSatellites(), ERROR);
    }

    /**
     * Checks the value of orbitalRadiusOfSatellites given with units.
     */
    @Test
    void orbitalRadiusOfSatellites_whenDistance_setsValue() {
        final var config = GNSSConfig.builder()
                .orbitalRadiusOfSatellites(new Distance(ORBITAL_RADIUS, DistanceUnit.METER))
                .build();

        assertEquals(ORBITAL_RADIUS, config.getOrbitalRadiusOfSatellites(), ERROR);
    }

    /**
     * Checks the value of satellitesInclinationDegrees given as a double.
     */
    @Test
    void satellitesInclinationDegrees_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .satellitesInclinationDegrees(INCLINATION)
                .build();

        assertEquals(INCLINATION, config.getSatellitesInclinationDegrees(), ERROR);
    }

    /**
     * Checks the value of satellitesInclination given with units.
     */
    @Test
    void satellitesInclination_whenAngle_setsValue() {
        final var config = GNSSConfig.builder()
                .satellitesInclination(new Angle(INCLINATION, AngleUnit.DEGREES))
                .build();

        assertEquals(INCLINATION, config.getSatellitesInclinationDegrees(), ERROR);
    }

    /**
     * Checks the value of constellationLongitudeOffsetDegrees given as a double.
     */
    @Test
    void constellationLongitudeOffsetDegrees_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .constellationLongitudeOffsetDegrees(LONGITUDE_OFFSET)
                .build();

        assertEquals(LONGITUDE_OFFSET, config.getConstellationLongitudeOffsetDegrees(), ERROR);
    }

    /**
     * Checks the value of constellationLongitudeOffset given with units.
     */
    @Test
    void constellationLongitudeOffset_whenAngle_setsValue() {
        final var config = GNSSConfig.builder()
                .constellationLongitudeOffset(new Angle(LONGITUDE_OFFSET, AngleUnit.DEGREES))
                .build();

        assertEquals(LONGITUDE_OFFSET, config.getConstellationLongitudeOffsetDegrees(), ERROR);
    }

    /**
     * Checks the value of constellationTimingOffset given as a double.
     */
    @Test
    void constellationTimingOffset_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .constellationTimingOffset(TIMING_OFFSET)
                .build();

        assertEquals(TIMING_OFFSET, config.getConstellationTimingOffset(), ERROR);
    }

    /**
     * Checks the value of constellationTimingOffset given with units.
     */
    @Test
    void constellationTimingOffset_whenTime_setsValue() {
        final var config = GNSSConfig.builder()
                .constellationTimingOffset(new Time(TIMING_OFFSET, TimeUnit.SECOND))
                .build();

        assertEquals(TIMING_OFFSET, config.getConstellationTimingOffset(), ERROR);
    }

    /**
     * Checks the value of maskAngleDegrees given as a double.
     */
    @Test
    void maskAngleDegrees_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .maskAngleDegrees(MASK_ANGLE)
                .build();

        assertEquals(MASK_ANGLE, config.getMaskAngleDegrees(), ERROR);
    }

    /**
     * Checks the value of maskAngle given with units.
     */
    @Test
    void maskAngle_whenAngle_setsValue() {
        final var config = GNSSConfig.builder()
                .maskAngle(new Angle(MASK_ANGLE, AngleUnit.DEGREES))
                .build();

        assertEquals(MASK_ANGLE, config.getMaskAngleDegrees(), ERROR);
    }

    /**
     * Checks the value of sisErrorSD given as a double.
     */
    @Test
    void sisErrorSD_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .sisErrorSD(SIS_ERROR)
                .build();

        assertEquals(SIS_ERROR, config.getSISErrorSD(), ERROR);
    }

    /**
     * Checks the value of sisErrorSD given with units.
     */
    @Test
    void sisErrorSD_whenDistance_setsValue() {
        final var config = GNSSConfig.builder()
                .sisErrorSD(new Distance(SIS_ERROR, DistanceUnit.METER))
                .build();

        assertEquals(SIS_ERROR, config.getSISErrorSD(), ERROR);
    }

    /**
     * Checks the value of zenithIonosphereErrorSD given as a double.
     */
    @Test
    void zenithIonosphereErrorSD_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .zenithIonosphereErrorSD(IONOSPHERE_ERROR)
                .build();

        assertEquals(IONOSPHERE_ERROR, config.getZenithIonosphereErrorSD(), ERROR);
    }

    /**
     * Checks the value of zenithIonosphereErrorSD given with units.
     */
    @Test
    void zenithIonosphereErrorSD_whenDistance_setsValue() {
        final var config = GNSSConfig.builder()
                .zenithIonosphereErrorSD(new Distance(IONOSPHERE_ERROR, DistanceUnit.METER))
                .build();

        assertEquals(IONOSPHERE_ERROR, config.getZenithIonosphereErrorSD(), ERROR);
    }

    /**
     * Checks the value of zenithTroposphereErrorSD given as a double.
     */
    @Test
    void zenithTroposphereErrorSD_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .zenithTroposphereErrorSD(TROPOSPHERE_ERROR)
                .build();

        assertEquals(TROPOSPHERE_ERROR, config.getZenithTroposphereErrorSD(), ERROR);
    }

    /**
     * Checks the value of zenithTroposphereErrorSD given with units.
     */
    @Test
    void zenithTroposphereErrorSD_whenDistance_setsValue() {
        final var config = GNSSConfig.builder()
                .zenithTroposphereErrorSD(new Distance(TROPOSPHERE_ERROR, DistanceUnit.METER))
                .build();

        assertEquals(TROPOSPHERE_ERROR, config.getZenithTroposphereErrorSD(), ERROR);
    }

    /**
     * Checks the value of codeTrackingErrorSD given as a double.
     */
    @Test
    void codeTrackingErrorSD_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .codeTrackingErrorSD(CODE_TRACKING_ERROR)
                .build();

        assertEquals(CODE_TRACKING_ERROR, config.getCodeTrackingErrorSD(), ERROR);
    }

    /**
     * Checks the value of codeTrackingErrorSD given with units.
     */
    @Test
    void codeTrackingErrorSD_whenSpeed_setsValue() {
        final var config = GNSSConfig.builder()
                .codeTrackingErrorSD(new Speed(CODE_TRACKING_ERROR, SpeedUnit.METERS_PER_SECOND))
                .build();

        assertEquals(CODE_TRACKING_ERROR, config.getCodeTrackingErrorSD(), ERROR);
    }

    /**
     * Checks the value of rangeRateTrackingErrorSD given as a double.
     */
    @Test
    void rangeRateTrackingErrorSD_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .rangeRateTrackingErrorSD(RANGE_RATE_ERROR)
                .build();

        assertEquals(RANGE_RATE_ERROR, config.getRangeRateTrackingErrorSD(), ERROR);
    }

    /**
     * Checks the value of rangeRateTrackingErrorSD given with units.
     */
    @Test
    void rangeRateTrackingErrorSD_whenSpeed_setsValue() {
        final var config = GNSSConfig.builder()
                .rangeRateTrackingErrorSD(new Speed(RANGE_RATE_ERROR, SpeedUnit.METERS_PER_SECOND))
                .build();

        assertEquals(RANGE_RATE_ERROR, config.getRangeRateTrackingErrorSD(), ERROR);
    }

    /**
     * Checks the value of initialReceiverClockOffset given as a double.
     */
    @Test
    void initialReceiverClockOffset_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .initialReceiverClockOffset(CLOCK_OFFSET)
                .build();

        assertEquals(CLOCK_OFFSET, config.getInitialReceiverClockOffset(), ERROR);
    }

    /**
     * Checks the value of initialReceiverClockOffset given with units.
     */
    @Test
    void initialReceiverClockOffset_whenDistance_setsValue() {
        final var config = GNSSConfig.builder()
                .initialReceiverClockOffset(new Distance(CLOCK_OFFSET, DistanceUnit.METER))
                .build();

        assertEquals(CLOCK_OFFSET, config.getInitialReceiverClockOffset(), ERROR);
    }

    /**
     * Checks the value of initialReceiverClockDrift given as a double.
     */
    @Test
    void initialReceiverClockDrift_whenDouble_setsValue() {
        final var config = GNSSConfig.builder()
                .initialReceiverClockDrift(CLOCK_DRIFT)
                .build();

        assertEquals(CLOCK_DRIFT, config.getInitialReceiverClockDrift(), ERROR);
    }

    /**
     * Checks the value of initialReceiverClockDrift given with units.
     */
    @Test
    void initialReceiverClockDrift_whenSpeed_setsValue() {
        final var config = GNSSConfig.builder()
                .initialReceiverClockDrift(new Speed(CLOCK_DRIFT, SpeedUnit.METERS_PER_SECOND))
                .build();

        assertEquals(CLOCK_DRIFT, config.getInitialReceiverClockDrift(), ERROR);
    }

    /**
     * Checks that angles with units are converted to degrees.
     */
    @Test
    void satellitesInclination_whenRadians_setsDegrees() {
        final var config = GNSSConfig.builder()
                .satellitesInclination(new Angle(Math.PI, AngleUnit.RADIANS))
                .build();

        assertEquals(180.0, config.getSatellitesInclinationDegrees(), ERROR);
    }

    /**
     * Checks that the last call wins, whatever the units used.
     */
    @Test
    void build_whenPropertyProvidedTwice_lastCallWins() {
        final var config1 = GNSSConfig.builder()
                .epochInterval(OTHER)
                .epochInterval(new Time(EPOCH_INTERVAL, TimeUnit.SECOND))
                .maskAngle(new Angle(OTHER, AngleUnit.DEGREES))
                .maskAngleDegrees(MASK_ANGLE)
                .initialEstimatedEcefPosition(OTHER, OTHER, OTHER)
                .initialEstimatedEcefPosition(new ECEFPosition(X, Y, Z))
                .build();

        assertEquals(EPOCH_INTERVAL, config1.getEpochInterval(), ERROR);
        assertEquals(MASK_ANGLE, config1.getMaskAngleDegrees(), ERROR);
        assertEquals(X, config1.getInitialEstimatedEcefPositionX());
    }

    /**
     * Checks that every value rejected by a setter is rejected when building.
     */
    @Test
    void build_whenInvalidValue_throwsIllegalArgumentException() {
        assertAll(
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().epochInterval(-1.0).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().epochInterval(new Time(-1.0, TimeUnit.SECOND)).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().numberOfSatellites(GNSSConfig.MIN_SATELLITES - 1).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().orbitalRadiusOfSatellites(-1.0).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder()
                                .orbitalRadiusOfSatellites(new Distance(-1.0, DistanceUnit.METER)).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().sisErrorSD(-1.0).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().sisErrorSD(new Distance(-1.0, DistanceUnit.METER)).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().zenithIonosphereErrorSD(-1.0).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder()
                                .zenithIonosphereErrorSD(new Distance(-1.0, DistanceUnit.METER)).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().zenithTroposphereErrorSD(-1.0).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder()
                                .zenithTroposphereErrorSD(new Distance(-1.0, DistanceUnit.METER)).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().codeTrackingErrorSD(-1.0).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder()
                                .codeTrackingErrorSD(new Speed(-1.0, SpeedUnit.METERS_PER_SECOND)).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder().rangeRateTrackingErrorSD(-1.0).build()),
                () -> assertThrows(IllegalArgumentException.class,
                        () -> GNSSConfig.builder()
                                .rangeRateTrackingErrorSD(new Speed(-1.0, SpeedUnit.METERS_PER_SECOND)).build()));
    }

    /**
     * Checks that null values are rejected when building.
     */
    @Test
    void build_whenNullValue_throwsNullPointerException() {
        assertAll(
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().epochInterval((Time) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().orbitalRadiusOfSatellites((Distance) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().satellitesInclination((Angle) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().constellationLongitudeOffset((Angle) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().constellationTimingOffset((Time) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().maskAngle((Angle) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().sisErrorSD((Distance) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().zenithIonosphereErrorSD((Distance) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().zenithTroposphereErrorSD((Distance) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().codeTrackingErrorSD((Speed) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().rangeRateTrackingErrorSD((Speed) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().initialReceiverClockOffset((Distance) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().initialReceiverClockDrift((Speed) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().initialEstimatedEcefPosition((ECEFPosition) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().initialEstimatedEcefPosition((Point3D) null).build()),
                () -> assertThrows(NullPointerException.class,
                        () -> GNSSConfig.builder().initialEstimatedEcefPosition(null, null, null).build()));
    }

    /**
     * Checks that the call order is irrelevant.
     */
    @Test
    void build_whenCallsAreInAnyOrder_returnsEqualConfigs() {
        final var config1 = GNSSConfig.builder()
                .epochInterval(EPOCH_INTERVAL)
                .initialEstimatedEcefPosition(X, Y, Z)
                .numberOfSatellites(SATELLITES)
                .orbitalRadiusOfSatellites(ORBITAL_RADIUS)
                .satellitesInclinationDegrees(INCLINATION)
                .constellationLongitudeOffsetDegrees(LONGITUDE_OFFSET)
                .constellationTimingOffset(TIMING_OFFSET)
                .maskAngleDegrees(MASK_ANGLE)
                .sisErrorSD(SIS_ERROR)
                .zenithIonosphereErrorSD(IONOSPHERE_ERROR)
                .zenithTroposphereErrorSD(TROPOSPHERE_ERROR)
                .codeTrackingErrorSD(CODE_TRACKING_ERROR)
                .rangeRateTrackingErrorSD(RANGE_RATE_ERROR)
                .initialReceiverClockOffset(CLOCK_OFFSET)
                .initialReceiverClockDrift(CLOCK_DRIFT)
                .build();
        final var config2 = GNSSConfig.builder()
                .initialReceiverClockDrift(CLOCK_DRIFT)
                .initialReceiverClockOffset(CLOCK_OFFSET)
                .rangeRateTrackingErrorSD(RANGE_RATE_ERROR)
                .codeTrackingErrorSD(CODE_TRACKING_ERROR)
                .zenithTroposphereErrorSD(TROPOSPHERE_ERROR)
                .zenithIonosphereErrorSD(IONOSPHERE_ERROR)
                .sisErrorSD(SIS_ERROR)
                .maskAngleDegrees(MASK_ANGLE)
                .constellationTimingOffset(TIMING_OFFSET)
                .constellationLongitudeOffsetDegrees(LONGITUDE_OFFSET)
                .satellitesInclinationDegrees(INCLINATION)
                .orbitalRadiusOfSatellites(ORBITAL_RADIUS)
                .numberOfSatellites(SATELLITES)
                .initialEstimatedEcefPosition(X, Y, Z)
                .epochInterval(EPOCH_INTERVAL)
                .build();
        final var expected = new GNSSConfig();
        expected.setValues(
                EPOCH_INTERVAL, X, Y, Z, SATELLITES,
                ORBITAL_RADIUS, INCLINATION, LONGITUDE_OFFSET, TIMING_OFFSET, MASK_ANGLE,
                SIS_ERROR, IONOSPHERE_ERROR, TROPOSPHERE_ERROR, CODE_TRACKING_ERROR,
                RANGE_RATE_ERROR, CLOCK_OFFSET, CLOCK_DRIFT);

        assertEquals(expected, config1);
        assertEquals(expected, config2);
    }
}
