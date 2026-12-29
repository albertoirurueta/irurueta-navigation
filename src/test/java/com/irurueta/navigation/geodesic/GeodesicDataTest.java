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

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;

class GeodesicDataTest {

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
}
