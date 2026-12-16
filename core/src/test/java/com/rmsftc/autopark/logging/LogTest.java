package com.rmsftc.autopark.logging;

import com.rmsftc.autopark.algorithms.AStarParkAlgorithm;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class LogTest {

    @AfterEach
    void tearDown() {
        Log.clearSink();
    }

    @Test
    void noSinkIsNoOp() {
        assertFalse(Log.isEnabled());
        Log.warn("Test", "dropped"); // must not throw
    }

    @Test
    void sinkReceivesLevelCaptionMessage() {
        List<String> lines = new ArrayList<>();
        Log.setSink((level, caption, message) -> lines.add(level + " " + caption + ": " + message));
        assertTrue(Log.isEnabled());
        Log.debug("Test", "hello");
        Log.warn("Test", "careful");
        assertEquals(2, lines.size());
        assertEquals("DEBUG Test: hello", lines.get(0));
        assertEquals("WARN Test: careful", lines.get(1));
    }

    @Test
    void plainConsumerSinkDropsLevels() {
        List<String> lines = new ArrayList<>();
        Log.setSink((caption, message) -> lines.add(caption + ": " + message));
        Log.error("Test", "boom");
        assertEquals(1, lines.size());
        assertEquals("Test: boom", lines.get(0));
    }

    @Test
    void throwingSinkDoesNotBreakCaller() {
        Log.setSink((level, caption, message) -> {
            throw new RuntimeException("sink bug");
        });
        Log.warn("Test", "still fine"); // must not throw
    }

    @Test
    void plannerWarnsWithReasonWhenStartInsideObstacle() {
        List<String> lines = new ArrayList<>();
        Log.setSink((level, caption, message) -> lines.add(level + " " + caption + ": " + message));
        // (46.75, 72) is inside the west hive base, so no route can start there.
        new AStarParkAlgorithm().calculatePathToPark(new RobotConfig(),
                new Waypoint(46.75, 72, 0), new Waypoint(10, 10, 0),
                BiobuzzField.obstacles());
        assertEquals(1, lines.size());
        assertTrue(lines.get(0).startsWith("WARN AStarParkAlgorithm: no park route"),
                lines.get(0));
        assertTrue(lines.get(0).contains("start is inside an inflated obstacle"), lines.get(0));
    }
}
