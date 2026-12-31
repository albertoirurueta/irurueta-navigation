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
package com.irurueta.navigation.clustering;

import com.irurueta.navigation.averaging.WeightedPosition;
import com.irurueta.navigation.frames.NEDPosition;

import java.util.Iterator;

/**
 * Input checks and adapters shared by the position clusterers.
 */
final class ClusteringUtils {

    /**
     * Constructor. Prevents instantiation.
     */
    private ClusteringUtils() {
    }

    /**
     * Checks that positions are provided.
     *
     * @param positions positions to be checked.
     * @throws IllegalArgumentException if they are null.
     */
    static void checkPositions(final Iterable<?> positions) {
        if (positions == null) {
            throw new IllegalArgumentException("positions cannot be null");
        }
    }

    /**
     * Checks that a setting is finite and positive.
     *
     * @param value   value to be checked.
     * @param message message of the exception.
     * @throws IllegalArgumentException if it is not finite and positive.
     */
    static void checkFiniteAndPositive(final double value, final String message) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(message);
        }
    }

    /**
     * Presents positions as weighted positions of unit weight.
     *
     * @param positions positions.
     * @return the weighted positions, read from the given iterable on every iteration.
     */
    static Iterable<WeightedPosition> unitWeighted(final Iterable<NEDPosition> positions) {
        return () -> {
            final var iterator = positions.iterator();
            return new Iterator<>() {
                @Override
                public boolean hasNext() {
                    return iterator.hasNext();
                }

                @Override
                public WeightedPosition next() {
                    return new WeightedPosition(iterator.next(), 1.0);
                }
            };
        };
    }
}
