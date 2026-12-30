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

import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

class GeodesicDataTest {

    /**
     * Latitude of point 1 (degrees).
     */
    private static final double LAT1 = 41.3851;

    /**
     * Longitude of point 1 (degrees).
     */
    private static final double LON1 = 2.1734;

    /**
     * Azimuth at point 1 (degrees).
     */
    private static final double AZI1 = 33.5;

    /**
     * Latitude of point 2 (degrees).
     */
    private static final double LAT2 = 48.8566;

    /**
     * Longitude of point 2 (degrees).
     */
    private static final double LON2 = -2.3522;

    /**
     * Azimuth at point 2 (degrees).
     */
    private static final double AZI2 = -36.75;

    /**
     * Distance (meters).
     */
    private static final double S12 = 831000.5;

    /**
     * Arc length (degrees).
     */
    private static final double A12 = 7.48;

    /**
     * Reduced length (meters).
     */
    private static final double M12 = 828000.25;

    /**
     * Forward scale.
     */
    private static final double SCALE_M12 = 0.991;

    /**
     * Backward scale.
     */
    private static final double SCALE_M21 = 0.992;

    /**
     * Area (square meters).
     */
    private static final double AREA_S12 = 1.5e12;

    /**
     * Initial height of result positions (meters).
     */
    private static final double HEIGHT = 100.0;

    @Test
    void constructor_whenNoArguments_setsAllValuesToNaN() {
        final var data = new GeodesicData();

        //check default values
        assertEquals(Double.NaN, data.getLat1(), 0.0);
        assertEquals(Double.NaN, data.getLon1(), 0.0);
        assertEquals(Double.NaN, data.getAzi1(), 0.0);
        assertEquals(Double.NaN, data.getLat2(), 0.0);
        assertEquals(Double.NaN, data.getLon2(), 0.0);
        assertEquals(Double.NaN, data.getAzi2(), 0.0);
        assertEquals(Double.NaN, data.getS12(), 0.0);
        assertEquals(Double.NaN, data.getA12(), 0.0);
        assertEquals(Double.NaN, data.getM12(), 0.0);
        assertEquals(Double.NaN, data.getScaleM12(), 0.0);
        assertEquals(Double.NaN, data.getScaleM21(), 0.0);
        assertEquals(Double.NaN, data.getAreaS12(), 0.0);
    }

    @Test
    void setLat1_whenValid_getLat1ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getLat1(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setLat1(value);

        //check
        assertEquals(value, data.getLat1(), 0.0);
    }

    @Test
    void setLon1_whenValid_getLon1ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getLon1(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setLon1(value);

        //check
        assertEquals(value, data.getLon1(), 0.0);
    }

    @Test
    void setAzi1_whenValid_getAzi1ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getAzi1(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setAzi1(value);

        //check
        assertEquals(value, data.getAzi1(), 0.0);
    }

    @Test
    void setLat2_whenValid_getLat2ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getLat2(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setLat2(value);

        //check
        assertEquals(value, data.getLat2(), 0.0);
    }

    @Test
    void setLon2_whenValid_getLon2ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getLon2(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setLon2(value);

        //check
        assertEquals(value, data.getLon2(), 0.0);
    }

    @Test
    void setAzi2_whenValid_getAzi2ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getAzi2(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setAzi2(value);

        //check
        assertEquals(value, data.getAzi2(), 0.0);
    }

    @Test
    void setS12_whenValid_getS12ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getS12(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setS12(value);

        //check
        assertEquals(value, data.getS12(), 0.0);
    }

    @Test
    void setA12_whenValid_getA12ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getA12(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setA12(value);

        //check
        assertEquals(value, data.getA12(), 0.0);
    }

    @Test
    void setM12_whenValid_getM12ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getM12(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setM12(value);

        //check
        assertEquals(value, data.getM12(), 0.0);
    }

    @Test
    void setScaleM12_whenValid_getScaleM12ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getScaleM12(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setScaleM12(value);

        //check
        assertEquals(value, data.getScaleM12(), 0.0);
    }

    @Test
    void setScaleM21_whenValid_getScaleM21ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getScaleM21(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setScaleM21(value);

        //check
        assertEquals(value, data.getScaleM21(), 0.0);
    }

    @Test
    void setAreaS12_whenValid_getAreaS12ReturnsSameValue() {
        final var data = new GeodesicData();

        //check default value
        assertEquals(Double.NaN, data.getAreaS12(), 0.0);

        //set new value
        final var value = new Random().nextDouble();
        data.setAreaS12(value);

        //check
        assertEquals(value, data.getAreaS12(), 0.0);
    }

    /**
     * The descriptive getter returns the symbolic value converted to radians.
     */
    @Test
    void getStartLatitude_whenComputed_returnsSymbolicValueInRadians() {
        final var data = createData();

        assertEquals(Math.toRadians(data.getLat1()), data.getStartLatitude(), 0.0);
    }

    /**
     * The descriptive getter returns the symbolic value converted to radians.
     */
    @Test
    void getStartLongitude_whenComputed_returnsSymbolicValueInRadians() {
        final var data = createData();

        assertEquals(Math.toRadians(data.getLon1()), data.getStartLongitude(), 0.0);
    }

    /**
     * The descriptive getter returns the symbolic value converted to radians.
     */
    @Test
    void getEndLatitude_whenComputed_returnsSymbolicValueInRadians() {
        final var data = createData();

        assertEquals(Math.toRadians(data.getLat2()), data.getEndLatitude(), 0.0);
    }

    /**
     * The descriptive getter returns the symbolic value converted to radians.
     */
    @Test
    void getEndLongitude_whenComputed_returnsSymbolicValueInRadians() {
        final var data = createData();

        assertEquals(Math.toRadians(data.getLon2()), data.getEndLongitude(), 0.0);
    }

    /**
     * The descriptive getter returns the symbolic value converted to radians.
     */
    @Test
    void getInitialAzimuth_whenComputed_returnsSymbolicValueInRadians() {
        final var data = createData();

        assertEquals(Math.toRadians(data.getAzi1()), data.getInitialAzimuth(), 0.0);
    }

    /**
     * The descriptive getter returns the symbolic value converted to radians.
     */
    @Test
    void getFinalAzimuth_whenComputed_returnsSymbolicValueInRadians() {
        final var data = createData();

        assertEquals(Math.toRadians(data.getAzi2()), data.getFinalAzimuth(), 0.0);
    }

    /**
     * The descriptive getter returns the symbolic value converted to radians.
     */
    @Test
    void getArcLength_whenComputed_returnsSymbolicValueInRadians() {
        final var data = createData();

        assertEquals(Math.toRadians(data.getA12()), data.getArcLength(), 0.0);
    }

    /**
     * The descriptive getter returns the same value as the symbolic one.
     */
    @Test
    void getDistanceMeters_whenComputed_returnsSymbolicValue() {
        final var data = createData();

        assertEquals(data.getS12(), data.getDistanceMeters(), 0.0);
    }

    /**
     * The descriptive getter returns the same value as the symbolic one.
     */
    @Test
    void getReducedLength_whenComputed_returnsSymbolicValue() {
        final var data = createData();

        assertEquals(data.getM12(), data.getReducedLength(), 0.0);
    }

    /**
     * The descriptive getter returns the same value as the symbolic one.
     */
    @Test
    void getForwardScale_whenComputed_returnsSymbolicValue() {
        final var data = createData();

        assertEquals(data.getScaleM12(), data.getForwardScale(), 0.0);
    }

    /**
     * The descriptive getter returns the same value as the symbolic one.
     */
    @Test
    void getBackwardScale_whenComputed_returnsSymbolicValue() {
        final var data = createData();

        assertEquals(data.getScaleM21(), data.getBackwardScale(), 0.0);
    }

    /**
     * The descriptive getter returns the same value as the symbolic one.
     */
    @Test
    void getArea_whenComputed_returnsSymbolicValue() {
        final var data = createData();

        assertEquals(data.getAreaS12(), data.getArea(), 0.0);
    }

    /**
     * The angle getter returns the symbolic value as an angle in radians.
     */
    @Test
    void getInitialAzimuthAngle_whenComputed_returnsAngleInRadians() {
        final var data = createData();

        final var angle = data.getInitialAzimuthAngle();

        assertEquals(Math.toRadians(data.getAzi1()), angle.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, angle.getUnit());
    }

    /**
     * The angle getter returns the symbolic value as an angle in radians.
     */
    @Test
    void getFinalAzimuthAngle_whenComputed_returnsAngleInRadians() {
        final var data = createData();

        final var angle = data.getFinalAzimuthAngle();

        assertEquals(Math.toRadians(data.getAzi2()), angle.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, angle.getUnit());
    }

    /**
     * The angle getter returns the symbolic value as an angle in radians.
     */
    @Test
    void getArcLengthAngle_whenComputed_returnsAngleInRadians() {
        final var data = createData();

        final var angle = data.getArcLengthAngle();

        assertEquals(Math.toRadians(data.getA12()), angle.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, angle.getUnit());
    }

    /**
     * The distance getter returns the symbolic value as a distance in meters.
     */
    @Test
    void getDistance_whenComputed_returnsDistanceInMeters() {
        final var data = createData();

        final var distance = data.getDistance();

        assertEquals(data.getS12(), distance.getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, distance.getUnit());
    }

    /**
     * The distance getter fills and returns the provided instance in meters.
     */
    @Test
    void getDistance_whenResultProvided_fillsAndReturnsSameInstance() {
        final var data = createData();
        final var result = new Distance(0.0, DistanceUnit.KILOMETER);

        final var distance = data.getDistance(result);

        assertSame(result, distance);
        assertEquals(data.getS12(), distance.getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, distance.getUnit());
    }

    /**
     * The position getter fills and returns the provided instance with radians and zero height.
     */
    @Test
    void getStartPosition_whenResultProvided_fillsAndReturnsSameInstance() {
        final var data = createData();
        final var result = new NEDPosition(0.0, 0.0, HEIGHT);

        final var position = data.getStartPosition(result);

        assertSame(result, position);
        assertEquals(Math.toRadians(data.getLat1()), position.getLatitude(), 0.0);
        assertEquals(Math.toRadians(data.getLon1()), position.getLongitude(), 0.0);
        assertEquals(0.0, position.getHeight(), 0.0);
    }

    /**
     * The position getter fills and returns the provided instance with radians and zero height.
     */
    @Test
    void getEndPosition_whenResultProvided_fillsAndReturnsSameInstance() {
        final var data = createData();
        final var result = new NEDPosition(0.0, 0.0, HEIGHT);

        final var position = data.getEndPosition(result);

        assertSame(result, position);
        assertEquals(Math.toRadians(data.getLat2()), position.getLatitude(), 0.0);
        assertEquals(Math.toRadians(data.getLon2()), position.getLongitude(), 0.0);
        assertEquals(0.0, position.getHeight(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getStartLatitude_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getStartLatitude(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getStartLongitude_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getStartLongitude(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getEndLatitude_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getEndLatitude(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getEndLongitude_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getEndLongitude(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getInitialAzimuth_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getInitialAzimuth(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getFinalAzimuth_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getFinalAzimuth(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getDistanceMeters_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getDistanceMeters(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getArcLength_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getArcLength(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getReducedLength_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getReducedLength(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getForwardScale_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getForwardScale(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getBackwardScale_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getBackwardScale(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getArea_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getArea(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getInitialAzimuthAngle_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getInitialAzimuthAngle().getValue().doubleValue(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getFinalAzimuthAngle_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getFinalAzimuthAngle().getValue().doubleValue(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getArcLengthAngle_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getArcLengthAngle().getValue().doubleValue(), 0.0);
    }

    /**
     * A value that was not computed is NaN.
     */
    @Test
    void getDistance_whenNotComputed_returnsNaN() {
        assertEquals(Double.NaN, new GeodesicData().getDistance().getValue().doubleValue(), 0.0);
    }

    /**
     * The provided distance receives NaN when the distance was not computed.
     */
    @Test
    void getDistance_whenNotComputedAndResultProvided_setsNaN() {
        final var result = new Distance(0.0, DistanceUnit.METER);

        new GeodesicData().getDistance(result);

        assertEquals(Double.NaN, result.getValue().doubleValue(), 0.0);
    }

    /**
     * The provided position receives NaN coordinates when they were not computed.
     */
    @Test
    void getStartPosition_whenNotComputed_setsNaNCoordinates() {
        final var position = new GeodesicData().getStartPosition(new NEDPosition());

        assertEquals(Double.NaN, position.getLatitude(), 0.0);
        assertEquals(Double.NaN, position.getLongitude(), 0.0);
        assertEquals(0.0, position.getHeight(), 0.0);
    }

    /**
     * The provided position receives NaN coordinates when they were not computed.
     */
    @Test
    void getEndPosition_whenNotComputed_setsNaNCoordinates() {
        final var position = new GeodesicData().getEndPosition(new NEDPosition());

        assertEquals(Double.NaN, position.getLatitude(), 0.0);
        assertEquals(Double.NaN, position.getLongitude(), 0.0);
        assertEquals(0.0, position.getHeight(), 0.0);
    }

    /**
     * Creates data with every field set to a distinct value.
     *
     * @return a new instance with all fields set.
     */
    private static GeodesicData createData() {
        final var data = new GeodesicData();
        data.setLat1(LAT1);
        data.setLon1(LON1);
        data.setAzi1(AZI1);
        data.setLat2(LAT2);
        data.setLon2(LON2);
        data.setAzi2(AZI2);
        data.setS12(S12);
        data.setA12(A12);
        data.setM12(M12);
        data.setScaleM12(SCALE_M12);
        data.setScaleM21(SCALE_M21);
        data.setAreaS12(AREA_S12);
        return data;
    }
}
