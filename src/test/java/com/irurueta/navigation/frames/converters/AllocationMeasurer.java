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
package com.irurueta.navigation.frames.converters;

import java.lang.management.ManagementFactory;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Test helper measuring the bytes allocated on the current thread by repeated calls.
 */
final class AllocationMeasurer {

    /**
     * Number of measured calls.
     */
    static final int CALLS = 100_000;

    /**
     * Number of calls executed before measuring, so that class loading and lazy initialization are excluded.
     */
    private static final int WARM_UP_CALLS = 20_000;

    /**
     * Constructor. Prevents instantiation.
     */
    private AllocationMeasurer() {
    }

    /**
     * Measures bytes allocated by the current thread while running a call {@link #CALLS} times.
     * The test is skipped if the JVM does not support the measurement.
     *
     * @param call call to be measured.
     * @return total allocated bytes.
     */
    static long measureAllocatedBytes(final Runnable call) {
        final var bean = ManagementFactory.getThreadMXBean();
        assumeTrue(bean instanceof com.sun.management.ThreadMXBean);
        final var threadBean = (com.sun.management.ThreadMXBean) bean;
        assumeTrue(threadBean.isThreadAllocatedMemorySupported());
        assumeTrue(threadBean.isThreadAllocatedMemoryEnabled());

        run(call, WARM_UP_CALLS);
        final var before = threadBean.getCurrentThreadAllocatedBytes();
        run(call, CALLS);
        return threadBean.getCurrentThreadAllocatedBytes() - before;
    }

    /**
     * Asserts that a call allocates less than one byte per call, so that no object is created by it.
     *
     * @param call call to be measured.
     */
    static void assertNoAllocationPerCall(final Runnable call) {
        final var allocated = measureAllocatedBytes(call);
        assertTrue(allocated < CALLS, "Allocated " + allocated + " bytes in " + CALLS + " calls");
    }

    /**
     * Runs a call a number of times.
     *
     * @param call  call to be run.
     * @param times number of times.
     */
    private static void run(final Runnable call, final int times) {
        for (var i = 0; i < times; i++) {
            call.run();
        }
    }
}
