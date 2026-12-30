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

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Checks, in a child virtual machine with a restricted heap, that {@link PositionAverager} does not hold in memory the
 * positions of a source.
 */
class PositionAveragerSourceHeapTest {

    /**
     * Maximum time given to the child virtual machine, in seconds.
     */
    private static final long TIMEOUT_SECONDS = 300;

    /**
     * Directory where the output of the child virtual machine is written.
     */
    @TempDir
    Path directory;

    /**
     * One million positions of a source are averaged with a heap too small to hold them.
     */
    @Test
    void estimate_whenSourceAndSmallHeap_succeeds() throws Exception {
        final var output = directory.resolve("source.txt").toFile();

        final var exitValue = run(PositionAveragerSourceHeapMain.SOURCE_MODE, output);

        assertEquals(0, exitValue, () -> read(output));
    }

    /**
     * The same positions do not fit in the heap as a list, which shows that the heap is small enough.
     */
    @Test
    void estimate_whenListAndSmallHeap_runsOutOfMemory() throws Exception {
        final var output = directory.resolve("list.txt").toFile();

        final var exitValue = run(PositionAveragerSourceHeapMain.LIST_MODE, output);

        assertNotEquals(0, exitValue);
        assertTrue(read(output).contains("OutOfMemoryError"), () -> read(output));
    }

    /**
     * Runs the program in a child virtual machine.
     *
     * @param mode   argument of the program.
     * @param output file where the output is written.
     * @return the exit value of the program.
     * @throws IOException          if the program cannot be started.
     * @throws InterruptedException if waiting is interrupted.
     */
    private static int run(final String mode, final File output) throws IOException, InterruptedException {
        final var java = Path.of(System.getProperty("java.home"), "bin", "java").toString();
        final var process = new ProcessBuilder(java, "-Xmx24m", "-XX:+UseSerialGC", "-cp",
                System.getProperty("java.class.path"), PositionAveragerSourceHeapMain.class.getName(), mode)
                .redirectErrorStream(true)
                .redirectOutput(output)
                .start();
        try {
            assertTrue(process.waitFor(TIMEOUT_SECONDS, TimeUnit.SECONDS), "child virtual machine timed out");
            return process.exitValue();
        } finally {
            process.destroyForcibly();
        }
    }

    /**
     * Reads the output of the child virtual machine.
     *
     * @param output file to be read.
     * @return its contents, or the error found while reading it.
     */
    private static String read(final File output) {
        try {
            return Files.readString(output.toPath());
        } catch (final IOException e) {
            return e.toString();
        }
    }
}
