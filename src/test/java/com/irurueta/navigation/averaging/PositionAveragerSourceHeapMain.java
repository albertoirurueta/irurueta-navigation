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
package com.irurueta.navigation.averaging;

import com.irurueta.navigation.frames.NEDPosition;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.NoSuchElementException;

/**
 * Program run by {@link PositionAveragerSourceHeapTest} in a virtual machine with a restricted heap. It averages
 * generated positions with the geodesic method, either from a source or from a list holding all of them.
 */
public final class PositionAveragerSourceHeapMain {

    /**
     * Argument selecting the source.
     */
    static final String SOURCE_MODE = "source";

    /**
     * Argument selecting the list.
     */
    static final String LIST_MODE = "list";

    /**
     * Number of generated positions.
     */
    private static final int SIZE = 1_000_000;

    /**
     * Number of different offsets of the positions along each axis.
     */
    private static final int PERIOD = 1000;

    /**
     * Constructor. Prevents instantiation.
     */
    private PositionAveragerSourceHeapMain() {
    }

    /**
     * Averages the positions.
     *
     * @param args mode: {@link #SOURCE_MODE} or {@link #LIST_MODE}.
     * @throws Exception if the average cannot be computed.
     */
    public static void main(final String[] args) throws Exception {
        final Iterable<NEDPosition> source = PositionAveragerSourceHeapMain::generate;
        final var averager = new PositionAverager();
        if (LIST_MODE.equals(args[0])) {
            final var positions = new ArrayList<NEDPosition>();
            source.forEach(positions::add);
            averager.setPositions(positions);
        } else {
            averager.setPositionSource(source);
        }

        averager.estimate();

        if (averager.getPasses() != averager.getIterations() + 1) {
            throw new IllegalStateException("unexpected number of passes");
        }
    }

    /**
     * Generates the positions, always the same ones.
     *
     * @return a new iteration of positions.
     */
    private static Iterator<NEDPosition> generate() {
        return new Iterator<>() {
            private int index;

            @Override
            public boolean hasNext() {
                return index < SIZE;
            }

            @Override
            public NEDPosition next() {
                if (!hasNext()) {
                    throw new NoSuchElementException();
                }
                final var latitude = 0.72 + 1e-7 * (index % PERIOD);
                final var longitude = 0.04 + 1e-7 * (index / PERIOD);
                index++;
                return new NEDPosition(latitude, longitude, 100.0);
            }
        };
    }
}
