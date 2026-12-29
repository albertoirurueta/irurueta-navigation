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
package com.irurueta.navigation.frames;

import com.irurueta.navigation.SerializationHelper;
import com.irurueta.statistics.UniformRandomizer;
import com.irurueta.units.Angle;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.io.ObjectStreamClass;

import static org.junit.jupiter.api.Assertions.*;

class NEDPositionTest {

    /**
     * Value set on the original instance in clone tests.
     */
    private static final double ORIGINAL_VALUE = 1.0;

    /**
     * Value set on the cloned instance in clone tests.
     */
    private static final double MODIFIED_VALUE = 2.0;

    /**
     * Pinned serial version UID of {@link NEDPosition}.
     */
    private static final long SERIAL_VERSION_UID = -7785939931247378996L;

    private static final double THRESHOLD = 1e-6;

    private static final double MIN_ANGLE_DEGREES = -45.0;
    private static final double MAX_ANGLE_DEGREES = 45.0;

    private static final double MIN_HEIGHT = -50.0;
    private static final double MAX_HEIGHT = 50.0;

    @Test
    void constructor_whenValidArguments_initializesCoordinates() {

        // test empty constructor
        var position = new NEDPosition();

        // check
        assertEquals(0.0, position.getLatitude(), 0.0);
        assertEquals(0.0, position.getLongitude(), 0.0);
        assertEquals(0.0, position.getHeight(), 0.0);

        assertEquals(0.0, position.getLatitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(0.0, position.getLongitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(0.0, position.getHeightDistance().getValue().doubleValue(), 0.0);


        // test constructor with coordinates
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        position = new NEDPosition(latitude, longitude, height);

        // check
        assertEquals(latitude, position.getLatitude(), 0.0);
        assertEquals(longitude, position.getLongitude(), 0.0);
        assertEquals(height, position.getHeight(), 0.0);

        assertEquals(latitude, position.getLatitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position.getLatitudeAngle().getUnit());

        assertEquals(longitude, position.getLongitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position.getLongitudeAngle().getUnit());

        assertEquals(height, position.getHeightDistance().getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, position.getHeightDistance().getUnit());


        // test constructor with angles and distance coordinates
        final var latitudeAngle = new Angle(latitude, AngleUnit.RADIANS);
        final var longitudeAngle = new Angle(longitude, AngleUnit.RADIANS);
        final var heightDistance = new Distance(height, DistanceUnit.METER);

        position = new NEDPosition(latitudeAngle, longitudeAngle, heightDistance);

        // check
        assertEquals(latitude, position.getLatitude(), 0.0);
        assertEquals(longitude, position.getLongitude(), 0.0);
        assertEquals(height, position.getHeight(), 0.0);

        assertEquals(latitude, position.getLatitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position.getLatitudeAngle().getUnit());

        assertEquals(longitude, position.getLongitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position.getLongitudeAngle().getUnit());

        assertEquals(height, position.getHeightDistance().getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, position.getHeightDistance().getUnit());


        // test copy constructor
        final var position2 = new NEDPosition(position);

        // check
        assertEquals(latitude, position2.getLatitude(), 0.0);
        assertEquals(longitude, position2.getLongitude(), 0.0);
        assertEquals(height, position2.getHeight(), 0.0);

        assertEquals(latitude, position2.getLatitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position2.getLatitudeAngle().getUnit());

        assertEquals(longitude, position2.getLongitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position2.getLongitudeAngle().getUnit());

        assertEquals(height, position2.getHeightDistance().getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, position2.getHeightDistance().getUnit());
    }

    @Test
    void setLatitude_whenValid_getLatitudeReturnsSameValue() {
        final var position = new NEDPosition();

        // check default value
        assertEquals(0.0, position.getLatitude(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        position.setLatitude(latitude);

        // check
        assertEquals(latitude, position.getLatitude(), 0.0);
    }

    @Test
    void setLongitude_whenValid_getLongitudeReturnsSameValue() {
        final var position = new NEDPosition();

        // check default value
        assertEquals(0.0, position.getLongitude(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        position.setLongitude(longitude);

        // check
        assertEquals(longitude, position.getLongitude(), 0.0);
    }

    @Test
    void setHeight_whenValid_getHeightReturnsSameValue() {
        final var position = new NEDPosition();

        // check default value
        assertEquals(0.0, position.getHeight(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        position.setHeight(height);

        // check
        assertEquals(height, position.getHeight(), 0.0);
    }

    @Test
    void setCoordinates_whenRadiansAndMeters_updatesGeodeticCoordinates() {
        final var position = new NEDPosition();

        // check default values
        assertEquals(0.0, position.getLatitude(), 0.0);
        assertEquals(0.0, position.getLongitude(), 0.0);
        assertEquals(0.0, position.getHeight(), 0.0);

        // set new values
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        position.setCoordinates(latitude, longitude, height);

        // check
        assertEquals(latitude, position.getLatitude(), 0.0);
        assertEquals(longitude, position.getLongitude(), 0.0);
        assertEquals(height, position.getHeight(), 0.0);
    }

    @Test
    void setLatitudeAngle_whenValid_getLatitudeAngleReturnsSameValue() {
        final var position = new NEDPosition();

        // check default values
        assertEquals(0.0, position.getLatitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position.getLatitudeAngle().getUnit());

        // set new value
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var latitudeAngle1 = new Angle(latitude, AngleUnit.RADIANS);
        position.setLatitudeAngle(latitudeAngle1);

        // check
        final var latitudeAngle2 = new Angle(0.0, AngleUnit.DEGREES);
        position.getLatitudeAngle(latitudeAngle2);
        final var latitudeAngle3 = position.getLatitudeAngle();

        assertEquals(latitude, latitudeAngle2.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, latitudeAngle2.getUnit());
        assertEquals(latitudeAngle2, latitudeAngle3);
    }

    @Test
    void setLongitudeAngle_whenValid_getLongitudeAngleReturnsSameValue() {
        final var position = new NEDPosition();

        // check default values
        assertEquals(0.0, position.getLongitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position.getLongitudeAngle().getUnit());

        // set new value
        final var randomizer = new UniformRandomizer();
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var longitudeAngle1 = new Angle(longitude, AngleUnit.RADIANS);
        position.setLongitudeAngle(longitudeAngle1);

        // check
        final var longitudeAngle2 = new Angle(0.0, AngleUnit.DEGREES);
        position.getLongitudeAngle(longitudeAngle2);
        final var longitudeAngle3 = position.getLongitudeAngle();

        assertEquals(longitude, longitudeAngle2.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, longitudeAngle2.getUnit());
        assertEquals(longitudeAngle2, longitudeAngle3);
    }

    @Test
    void setHeightDistance_whenValid_getHeightDistanceReturnsSameValue() {
        final var position = new NEDPosition();

        // check default values
        assertEquals(0.0, position.getHeightDistance().getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, position.getHeightDistance().getUnit());

        // set new value
        final var randomizer = new UniformRandomizer();
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var heightDistance1 = new Distance(height, DistanceUnit.METER);
        position.setHeightDistance(heightDistance1);

        // check
        final var heightDistance2 = new Distance(0.0, DistanceUnit.KILOMETER);
        position.getHeightDistance(heightDistance2);
        final var heightDistance3 = position.getHeightDistance();

        assertEquals(height, heightDistance2.getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, heightDistance2.getUnit());
        assertEquals(heightDistance2, heightDistance3);
    }

    @Test
    void setCoordinates_whenAnglesAndDistance_updatesGeodeticCoordinates() {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var latitudeAngle = new Angle(latitude, AngleUnit.RADIANS);
        final var longitudeAngle = new Angle(longitude, AngleUnit.RADIANS);
        final var heightDistance = new Distance(height, DistanceUnit.METER);

        final var position = new NEDPosition();

        // check default values
        assertEquals(0.0, position.getLatitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position.getLatitudeAngle().getUnit());
        assertEquals(0.0, position.getLongitudeAngle().getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, position.getLongitudeAngle().getUnit());
        assertEquals(0.0, position.getHeightDistance().getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, position.getHeightDistance().getUnit());

        // set new values
        position.setCoordinates(latitudeAngle, longitudeAngle, heightDistance);

        // check
        final var latitudeAngle2 = position.getLatitudeAngle();
        final var longitudeAngle2 = position.getLongitudeAngle();
        final var heightDistance2 = position.getHeightDistance();

        assertEquals(latitude, latitudeAngle2.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, latitudeAngle2.getUnit());
        assertEquals(longitude, longitudeAngle2.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, longitudeAngle2.getUnit());
        assertEquals(height, heightDistance2.getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, heightDistance2.getUnit());
        assertEquals(latitudeAngle, latitudeAngle2);
        assertEquals(longitudeAngle, longitudeAngle2);
        assertEquals(heightDistance, heightDistance2);
    }

    @Test
    void copyTo_whenOutputProvided_copiesAllValues() {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var position1 = new NEDPosition(latitude, longitude, height);
        final var position2 = new NEDPosition();
        position1.copyTo(position2);

        // check
        assertEquals(position1.getLatitude(), position2.getLatitude(), 0.0);
        assertEquals(position1.getLongitude(), position2.getLongitude(), 0.0);
        assertEquals(position1.getHeight(), position2.getHeight(), 0.0);
    }

    @Test
    void copyFrom_whenInputProvided_copiesAllValues() {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var position1 = new NEDPosition(latitude, longitude, height);
        final var position2 = new NEDPosition();
        position2.copyFrom(position1);

        // check
        assertEquals(position1.getLatitude(), position2.getLatitude(), 0.0);
        assertEquals(position1.getLongitude(), position2.getLongitude(), 0.0);
        assertEquals(position1.getHeight(), position2.getHeight(), 0.0);
    }

    @Test
    void hashCode_whenInstancesAreEqualOrDifferent_matchesEquality() {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var position1 = new NEDPosition(latitude, longitude, height);
        final var position2 = new NEDPosition(latitude, longitude, height);
        final var position3 = new NEDPosition();

        assertEquals(position1.hashCode(), position2.hashCode());
        assertNotEquals(position1.hashCode(), position3.hashCode());
    }

    @Test
    void equals_whenSameEqualDifferentOrNull_returnsExpectedResult() {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var position1 = new NEDPosition(latitude, longitude, height);
        final var position2 = new NEDPosition(latitude, longitude, height);
        final var position3 = new NEDPosition();

        //noinspection ConstantConditions,SimplifiableJUnitAssertion
        assertTrue(position1.equals((Object) position1));
        //noinspection EqualsWithItself
        assertTrue(position1.equals(position1));
        assertTrue(position1.equals(position2));
        assertFalse(position1.equals(position3));
        //noinspection SimplifiableJUnitAssertion,ConstantConditions
        assertFalse(position1.equals((Object) null));
        assertFalse(position1.equals(null));
        //noinspection SimplifiableJUnitAssertion
        assertNotEquals(new Object(), position1);
    }

    @Test
    void equals_whenThresholdProvided_returnsTrueOnlyForMatchingValues() {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var position1 = new NEDPosition(latitude, longitude, height);
        final var position2 = new NEDPosition(latitude, longitude, height);
        final var position3 = new NEDPosition();

        assertTrue(position1.equals(position1, THRESHOLD));
        assertTrue(position1.equals(position2, THRESHOLD));
        assertFalse(position1.equals(position3, THRESHOLD));
        assertFalse(position1.equals(null, THRESHOLD));
    }

    @Test
    void clone_whenInvoked_returnsEqualInstance() throws CloneNotSupportedException {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var position1 = new NEDPosition(latitude, longitude, height);

        final var position2 = position1.clone();

        assertEquals(position1, position2);
    }

    @Test
    void equals_whenSerializedAndDeserialized_returnsTrueForCopy() throws IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        final var position1 = new NEDPosition(latitude, longitude, height);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(position1);
        final var position2 = SerializationHelper.<NEDPosition>deserialize(bytes);

        // check
        assertEquals(position1, position2);
        assertNotSame(position1, position2);
    }

    /**
     * Checks that the serial version UID of {@link NEDPosition} keeps its pinned value.
     */
    @Test
    void serialVersionUID_whenLookedUp_returnsPinnedValue() {
        assertEquals(SERIAL_VERSION_UID, ObjectStreamClass.lookup(NEDPosition.class).getSerialVersionUID());
    }

    /**
     * Checks that a clone equals the original instance and that modifying it does not modify the original.
     *
     * @throws CloneNotSupportedException if the test cannot be set up.
     */
    @Test
    void clone_whenCloneIsModified_leavesOriginalUnchanged() throws CloneNotSupportedException {
        final var original = new NEDPosition();
        original.setHeight(ORIGINAL_VALUE);

        final var clone = (NEDPosition) original.clone();
        assertNotSame(original, clone);
        assertEquals(original, clone);

        clone.setHeight(MODIFIED_VALUE);

        assertEquals(ORIGINAL_VALUE, original.getHeight(), 0.0);
    }
}
