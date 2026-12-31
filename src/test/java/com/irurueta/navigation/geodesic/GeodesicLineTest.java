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
package com.irurueta.navigation.geodesic;

import org.junit.jupiter.api.Test;

import java.util.Collections;
import java.util.EnumSet;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

class GeodesicLineTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final Set<GeodesicOutput> STANDARD = Collections.unmodifiableSet(EnumSet.of(
            GeodesicOutput.LATITUDE, GeodesicOutput.LONGITUDE, GeodesicOutput.AZIMUTH, GeodesicOutput.DISTANCE));

    private static final Set<GeodesicOutput> REDUCED = Collections.unmodifiableSet(
            EnumSet.of(GeodesicOutput.LONGITUDE));

    @Test
    void constructor_whenStartPointAndAzimuthAreGiven_setsLineProperties() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);
        final var line = new GeodesicLine(Geodesic.WGS84, lat1, lon1, data1.getAzi1());

        //check
        assertEquals(lat1, line.getLatitude(), 0.0);
        assertEquals(lon1, line.getLongitude(), 0.0);
        assertEquals(data1.getAzi1(), line.getAzimuth(), 0.0);

        final var p1 = GeoMath.sincosd(GeoMath.angRound(GeoMath.angNormalize(data1.getAzi1())));
        final var p2 = line.getAzimuthCosines();

        assertEquals(p1.getFirst(), p2.getFirst(), ABSOLUTE_ERROR);
        assertEquals(p1.getSecond(), p2.getSecond(), ABSOLUTE_ERROR);

        final var p = line.getEquatorialAzimuthCosines();
        assertEquals(line.getEquatorialAzimuth(), GeoMath.atan2d(p.getFirst(), p.getSecond()), ABSOLUTE_ERROR);

        assertNotEquals(Double.NaN, line.getEquatorialArc());
        assertEquals(Geodesic.WGS84.getMajorRadius(), line.getMajorRadius(), ABSOLUTE_ERROR);
        assertEquals(Geodesic.WGS84.getFlattening(), line.getFlattening(), ABSOLUTE_ERROR);
        assertEquals(EnumSet.allOf(GeodesicOutput.class), line.getCapabilities());
    }

    @Test
    void position_whenDistanceOfInverseSolutionIsGiven_returnsSameData() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);

        final var line = new GeodesicLine(Geodesic.WGS84, lat1, lon1, data1.getAzi1());
        final var data1b = line.position(data1.getS12());

        assertEquals(data1.getLat1(), data1b.getLat1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon1(), data1b.getLon1(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi1(), data1b.getAzi1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLat2(), data1b.getLat2(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon2(), data1b.getLon2(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi2(), data1b.getAzi2(), ABSOLUTE_ERROR);
        assertEquals(data1.getS12(), data1b.getS12(), ABSOLUTE_ERROR);
        assertEquals(data1.getA12(), data1b.getA12(), ABSOLUTE_ERROR);
        assertEquals(data1.getM12(), data1b.getM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM12(), data1b.getScaleM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM21(), data1b.getScaleM21(), ABSOLUTE_ERROR);
        assertEquals(data1.getAreaS12(), data1b.getAreaS12(), ABSOLUTE_ERROR);

        final var data1c = line.position(data1.getS12(), STANDARD);

        assertEquals(data1.getLat1(), data1c.getLat1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon1(), data1c.getLon1(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi1(), data1c.getAzi1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLat2(), data1c.getLat2(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon2(), data1c.getLon2(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi2(), data1c.getAzi2(), ABSOLUTE_ERROR);
        assertEquals(data1.getS12(), data1c.getS12(), ABSOLUTE_ERROR);
        assertEquals(data1.getA12(), data1c.getA12(), ABSOLUTE_ERROR);
        assertEquals(data1.getM12(), data1c.getM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM12(), data1c.getScaleM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM21(), data1c.getScaleM21(), ABSOLUTE_ERROR);
        assertEquals(data1.getAreaS12(), data1c.getAreaS12(), ABSOLUTE_ERROR);

        final var data1d = line.genPosition(false, data1.getS12(), GeodesicMask.STANDARD);

        assertEquals(data1.getLat1(), data1d.getLat1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon1(), data1d.getLon1(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi1(), data1d.getAzi1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLat2(), data1d.getLat2(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon2(), data1d.getLon2(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi2(), data1d.getAzi2(), ABSOLUTE_ERROR);
        assertEquals(data1.getS12(), data1d.getS12(), ABSOLUTE_ERROR);
        assertEquals(data1.getA12(), data1d.getA12(), ABSOLUTE_ERROR);
        assertEquals(data1.getM12(), data1d.getM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM12(), data1d.getScaleM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM21(), data1d.getScaleM21(), ABSOLUTE_ERROR);
        assertEquals(data1.getAreaS12(), data1d.getAreaS12(), ABSOLUTE_ERROR);
    }

    @Test
    void arcPosition_whenArcOfInverseSolutionIsGiven_returnsSameData() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);

        final var line = new GeodesicLine(Geodesic.WGS84, lat1, lon1, data1.getAzi1());
        final var data1b = line.arcPosition(data1.getA12());

        assertEquals(data1.getLat1(), data1b.getLat1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon1(), data1b.getLon1(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi1(), data1b.getAzi1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLat2(), data1b.getLat2(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon2(), data1b.getLon2(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi2(), data1b.getAzi2(), ABSOLUTE_ERROR);
        assertEquals(data1.getS12(), data1b.getS12(), ABSOLUTE_ERROR);
        assertEquals(data1.getA12(), data1b.getA12(), ABSOLUTE_ERROR);
        assertEquals(data1.getM12(), data1b.getM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM12(), data1b.getScaleM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM21(), data1b.getScaleM21(), ABSOLUTE_ERROR);
        assertEquals(data1.getAreaS12(), data1b.getAreaS12(), ABSOLUTE_ERROR);

        final var data1c = line.arcPosition(data1.getA12(), STANDARD);

        assertEquals(data1.getLat1(), data1c.getLat1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon1(), data1c.getLon1(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi1(), data1c.getAzi1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLat2(), data1c.getLat2(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon2(), data1c.getLon2(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi2(), data1c.getAzi2(), ABSOLUTE_ERROR);
        assertEquals(data1.getS12(), data1c.getS12(), ABSOLUTE_ERROR);
        assertEquals(data1.getA12(), data1c.getA12(), ABSOLUTE_ERROR);
        assertEquals(data1.getM12(), data1c.getM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM12(), data1c.getScaleM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM21(), data1c.getScaleM21(), ABSOLUTE_ERROR);
        assertEquals(data1.getAreaS12(), data1c.getAreaS12(), ABSOLUTE_ERROR);

        final var data1d = line.genPosition(true, data1.getA12(), GeodesicMask.STANDARD);

        assertEquals(data1.getLat1(), data1d.getLat1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon1(), data1d.getLon1(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi1(), data1d.getAzi1(), ABSOLUTE_ERROR);
        assertEquals(data1.getLat2(), data1d.getLat2(), ABSOLUTE_ERROR);
        assertEquals(data1.getLon2(), data1d.getLon2(), ABSOLUTE_ERROR);
        assertEquals(data1.getAzi2(), data1d.getAzi2(), ABSOLUTE_ERROR);
        assertEquals(data1.getS12(), data1d.getS12(), ABSOLUTE_ERROR);
        assertEquals(data1.getA12(), data1d.getA12(), ABSOLUTE_ERROR);
        assertEquals(data1.getM12(), data1d.getM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM12(), data1d.getScaleM12(), ABSOLUTE_ERROR);
        assertEquals(data1.getScaleM21(), data1d.getScaleM21(), ABSOLUTE_ERROR);
        assertEquals(data1.getAreaS12(), data1d.getAreaS12(), ABSOLUTE_ERROR);
    }

    @Test
    void setDistance_whenDistanceOfInverseSolutionIsGiven_updatesDistanceAndArc() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);

        final var line = new GeodesicLine(Geodesic.WGS84, lat1, lon1, data1.getAzi1());
        line.setDistance(data1.getS12());

        //check
        assertEquals(line.genDistance(false), data1.getS12(), ABSOLUTE_ERROR);
        assertEquals(line.getDistance(), data1.getS12(), ABSOLUTE_ERROR);

        assertEquals(line.genDistance(true), data1.getA12(), ABSOLUTE_ERROR);
        assertEquals(line.getArc(), data1.getA12(), ABSOLUTE_ERROR);
    }

    @Test
    void setArc_whenArcOfInverseSolutionIsGiven_updatesArcAndDistance() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);

        final var line = new GeodesicLine(Geodesic.WGS84, lat1, lon1, data1.getAzi1());
        line.setArc(data1.getA12());

        //check
        assertEquals(line.genDistance(true), data1.getA12(), ABSOLUTE_ERROR);
        assertEquals(line.getArc(), data1.getA12(), ABSOLUTE_ERROR);

        assertEquals(line.genDistance(false), data1.getS12(), ABSOLUTE_ERROR);
        assertEquals(line.getDistance(), data1.getS12(), ABSOLUTE_ERROR);
    }

    @Test
    void genSetDistance_whenDistanceOrArcModeIsUsed_updatesDistanceAndArc() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);

        final var line = new GeodesicLine(Geodesic.WGS84, lat1, lon1, data1.getAzi1());
        line.genSetDistance(false, data1.getS12());

        //check
        assertEquals(line.genDistance(false), data1.getS12(), ABSOLUTE_ERROR);
        assertEquals(line.getDistance(), data1.getS12(), ABSOLUTE_ERROR);

        assertEquals(line.genDistance(true), data1.getA12(), ABSOLUTE_ERROR);
        assertEquals(line.getArc(), data1.getA12(), ABSOLUTE_ERROR);


        line.genSetDistance(true, data1.getA12());

        //check
        assertEquals(line.genDistance(false), data1.getS12(), ABSOLUTE_ERROR);
        assertEquals(line.getDistance(), data1.getS12(), ABSOLUTE_ERROR);

        assertEquals(line.genDistance(true), data1.getA12(), ABSOLUTE_ERROR);
        assertEquals(line.getArc(), data1.getA12(), ABSOLUTE_ERROR);
    }

    @Test
    void capabilities_whenLineUsesDefaultMask_includesExpectedCapabilities() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);
        final var line = new GeodesicLine(Geodesic.WGS84, lat1, lon1, data1.getAzi1());

        assertEquals(EnumSet.allOf(GeodesicOutput.class), line.getCapabilities());

        assertTrue(line.capabilities(EnumSet.complementOf(EnumSet.of(GeodesicOutput.LONG_UNROLL))));
        assertTrue(line.capabilities(Set.of(GeodesicOutput.LATITUDE)));
        assertTrue(line.capabilities(Set.of(GeodesicOutput.AZIMUTH)));
        assertTrue(line.capabilities(Set.of(GeodesicOutput.LONG_UNROLL)));
    }

    @Test
    void getCapabilities_whenLineUsesReducedSet_addsDefaultCapabilities() {
        final var line = new GeodesicLine(Geodesic.WGS84, 41.382643, 2.176700, 45.0, REDUCED);

        assertEquals(EnumSet.of(GeodesicOutput.LATITUDE, GeodesicOutput.LONGITUDE, GeodesicOutput.AZIMUTH,
                GeodesicOutput.LONG_UNROLL), line.getCapabilities());
        assertTrue(line.capabilities(REDUCED));
        assertFalse(line.capabilities(Set.of(GeodesicOutput.DISTANCE)));
        final var capabilities = line.getCapabilities();
        assertThrows(UnsupportedOperationException.class, () -> capabilities.add(GeodesicOutput.AREA));
    }

    @Test
    void position_whenOutputsExceedCapabilities_throwsIllegalArgumentException() {
        final var line = new GeodesicLine(Geodesic.WGS84, 41.382643, 2.176700, 45.0, REDUCED);
        final var outputs = EnumSet.of(GeodesicOutput.LONGITUDE, GeodesicOutput.AREA,
                GeodesicOutput.REDUCED_LENGTH);

        final var exception = assertThrows(IllegalArgumentException.class, () -> line.position(1000.0, outputs));

        assertTrue(exception.getMessage().contains("REDUCED_LENGTH, AREA"));
        assertFalse(exception.getMessage().contains("LONGITUDE"));
    }

    @Test
    void arcPosition_whenOutputsExceedCapabilities_throwsIllegalArgumentException() {
        final var line = new GeodesicLine(Geodesic.WGS84, 41.382643, 2.176700, 45.0, REDUCED);
        final var outputs = Set.of(GeodesicOutput.DISTANCE);

        final var exception = assertThrows(IllegalArgumentException.class, () -> line.arcPosition(1.0, outputs));

        assertTrue(exception.getMessage().contains("DISTANCE"));
    }

    @Test
    void position_whenLineUsesReducedSet_acceptsDistance() {
        final var line = new GeodesicLine(Geodesic.WGS84, 41.382643, 2.176700, 45.0, REDUCED);
        final var expected = Geodesic.WGS84.direct(41.382643, 2.176700, 45.0, 1000.0);

        final var result = line.position(1000.0, REDUCED);

        assertEquals(expected.getLon2(), result.getLon2(), ABSOLUTE_ERROR);
        assertEquals(1000.0, result.getS12(), 0.0);
        assertTrue(Double.isNaN(result.getLat2()));
    }

    @Test
    void position_whenNoOutputsAreRequestedOnReducedLine_returnsSupportedOutputs() {
        final var line = new GeodesicLine(Geodesic.WGS84, 41.382643, 2.176700, 45.0, REDUCED);
        final var expected = Geodesic.WGS84.direct(41.382643, 2.176700, 45.0, 1000.0);

        final var result = assertDoesNotThrow(() -> line.position(1000.0));
        final var arcResult = assertDoesNotThrow(() -> line.arcPosition(expected.getA12()));

        assertEquals(expected.getLat2(), result.getLat2(), ABSOLUTE_ERROR);
        assertEquals(expected.getLon2(), result.getLon2(), ABSOLUTE_ERROR);
        assertEquals(expected.getAzi2(), result.getAzi2(), ABSOLUTE_ERROR);
        assertEquals(expected.getLon2(), arcResult.getLon2(), ABSOLUTE_ERROR);
        assertTrue(Double.isNaN(arcResult.getS12()));
    }

    @Test
    void inverseLine_whenReducedSetIsGiven_includesDistance() {
        final var line = Geodesic.WGS84.inverseLine(41.382643, 2.176700, 41.382524, 2.176861, REDUCED);

        assertTrue(line.capabilities(Set.of(GeodesicOutput.DISTANCE)));
        assertEquals(Geodesic.WGS84.inverse(41.382643, 2.176700, 41.382524, 2.176861).getS12(),
                line.getDistance(), ABSOLUTE_ERROR);
    }

    @Test
    void directLine_whenReducedSetIsGiven_acceptsDistanceAndArc() {
        final var line = Geodesic.WGS84.directLine(41.382643, 2.176700, 45.0, 1000.0, REDUCED);
        final var arcLine = Geodesic.WGS84.arcDirectLine(41.382643, 2.176700, 45.0, 1.0, REDUCED);
        final var other = Geodesic.WGS84.line(41.382643, 2.176700, 45.0, REDUCED);

        assertEquals(1000.0, line.getDistance(), 0.0);
        assertEquals(1.0, arcLine.getArc(), 0.0);
        assertEquals(1000.0, arcLine.position(1000.0, REDUCED).getS12(), 0.0);
        assertEquals(1000.0, other.position(1000.0, REDUCED).getS12(), 0.0);
    }

    @Test
    void position_whenNoOutputsAreInTheSet_returnsOnlyInputsAndLength() {
        final var line = new GeodesicLine(Geodesic.WGS84, 41.382643, 2.176700, 45.0);

        final var result = line.position(1000.0, Set.of());

        assertEquals(1000.0, result.getS12(), 0.0);
        assertFalse(Double.isNaN(result.getA12()));
        assertTrue(Double.isNaN(result.getLat2()));
        assertTrue(Double.isNaN(result.getLon2()));
        assertTrue(Double.isNaN(result.getAzi2()));
        assertTrue(Double.isNaN(result.getM12()));
        assertTrue(Double.isNaN(result.getScaleM12()));
        assertTrue(Double.isNaN(result.getAreaS12()));
    }

    @Test
    void position_whenFlatteningIsLarge_matchesDirectAndArcPosition() {
        final var geodesic = new Geodesic(6.4e6, 0.1);
        final var line = new GeodesicLine(geodesic, 41.382643, 2.176700, 45.0);
        final var expected = geodesic.direct(41.382643, 2.176700, 45.0, 1e6);

        final var result = line.position(1e6);
        final var arcResult = line.arcPosition(result.getA12());

        assertEquals(expected.getLat2(), result.getLat2(), ABSOLUTE_ERROR);
        assertEquals(expected.getLon2(), result.getLon2(), ABSOLUTE_ERROR);
        assertEquals(result.getLat2(), arcResult.getLat2(), ABSOLUTE_ERROR);
        assertEquals(1e6, arcResult.getS12(), 1e-3);
    }

    @Test
    void genPosition_whenLineHasNoDistanceCapability_onlyAcceptsArcLength() {
        final var line = new GeodesicLine(Geodesic.WGS84, 41.382643, 2.176700, 45.0, GeodesicMask.LATITUDE);

        final var distanceResult = line.genPosition(false, 1000.0, GeodesicMask.LATITUDE);
        final var arcResult = line.genPosition(true, 1.0, GeodesicMask.LATITUDE);

        assertTrue(Double.isNaN(distanceResult.getLat2()));
        assertEquals(Geodesic.WGS84.arcDirect(41.382643, 2.176700, 45.0, 1.0).getLat2(), arcResult.getLat2(),
                ABSOLUTE_ERROR);
    }

    @Test
    void position_whenAzimuthIsZeroAndLongitudeIsUnrolled_returnsPositiveLongitudeBeyondPole() {
        // a positive zero azimuth is northwards with east on its right, so the longitude increases at the pole
        final var line = Geodesic.WGS84.line(0.0, 0.0, 0.0);
        final var outputs = EnumSet.of(GeodesicOutput.LONGITUDE, GeodesicOutput.LONG_UNROLL);

        // a quarter of a meridian is about 10 001 966 m
        assertEquals(0.0, line.position(5.0e6, outputs).getLon2(), 0.0);
        assertEquals(180.0, line.position(1.5e7, outputs).getLon2(), 0.0);
        assertEquals(360.0, line.position(3.5e7, outputs).getLon2(), 0.0);
    }
}
