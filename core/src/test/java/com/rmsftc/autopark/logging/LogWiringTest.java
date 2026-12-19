package com.rmsftc.autopark.logging;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * Covers the wiring helpers on {@link Log}: the {@code wireLogging}
 * handle (restore-on-close, no clobbering a newer sink) and the
 * minimum-level filter. The sink hook itself and the planner WARN
 * paths are covered by {@code LogTest}.
 */
class LogWiringTest {

    @AfterEach
    void resetLog() {
        Log.clearSink();
        Log.setMinLevel(null);
    }

    @Test
    void wireLoggingCloseRestoresPreviousSink() throws Exception {
        List<String> first = new ArrayList<>();
        List<String> second = new ArrayList<>();
        Log.setSink((level, caption, message) -> first.add(message));

        AutoCloseable handle = Log.wireLogging(
                (level, caption, message) -> second.add(message));
        Log.warn("AutoPark", "while wired");
        handle.close();
        Log.warn("AutoPark", "after close");

        assertEquals(1, second.size());
        assertEquals(1, first.size());
        assertEquals("after close", first.get(0));
    }

    @Test
    void wireLoggingCloseWithNoPreviousSinkClears() throws Exception {
        AutoCloseable handle = Log.wireLogging((caption, message) -> { });
        assertTrue(Log.isEnabled());
        handle.close();
        assertFalse(Log.isEnabled());
        assertNull(Log.sink());
        // Closing again is harmless.
        handle.close();
        assertNull(Log.sink());
    }

    @Test
    void wireLoggingCloseDoesNotClobberNewerSink() throws Exception {
        AutoCloseable handle = Log.wireLogging(
                (level, caption, message) -> { });
        Log.Sink newer = (level, caption, message) -> { };
        Log.setSink(newer);
        handle.close();
        assertSame(newer, Log.sink());
    }

    @Test
    void minLevelDropsDebugButKeepsWarn() {
        List<Log.Level> seen = new ArrayList<>();
        Log.setSink((level, caption, message) -> seen.add(level));
        Log.setMinLevel(Log.Level.WARN);

        assertFalse(Log.isEnabled(Log.Level.DEBUG));
        assertTrue(Log.isEnabled(Log.Level.WARN));
        Log.debug("AutoPark", "plan summary");
        Log.info("AutoPark", "note");
        Log.warn("AutoPark", "no route");
        Log.error("AutoPark", "failed");

        assertEquals(2, seen.size());
        assertEquals(Log.Level.WARN, seen.get(0));
        assertEquals(Log.Level.ERROR, seen.get(1));
    }

    @Test
    void minLevelNullResetsToDebug() {
        Log.setMinLevel(Log.Level.ERROR);
        Log.setMinLevel(null);
        assertEquals(Log.Level.DEBUG, Log.minLevel());
    }

    @Test
    void isEnabledLevelNeedsSink() {
        Log.clearSink();
        assertFalse(Log.isEnabled());
        assertFalse(Log.isEnabled(Log.Level.ERROR));
    }
}
