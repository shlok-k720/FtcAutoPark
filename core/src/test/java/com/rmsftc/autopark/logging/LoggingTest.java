package com.rmsftc.autopark.logging;

import com.rmsftc.autopark.algorithms.AStarParkAlgorithm;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.utils.logger.LogLevel;
import com.rmsftc.utils.logger.Logger;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Planners log straight to FTCUtils' Logger under
 * {@link LogType#AUTOPARK} — no autopark Log wrapper. WARN passes even
 * when the type was never enabled; DEBUG summaries stay quiet until
 * {@code Logger.enableType(LogType.AUTOPARK)}.
 */
class LoggingTest {

    private final List<String> lines = new ArrayList<>();

    @BeforeEach
    void capture() {
        Logger.reset();
        Logger.attachSink((type, level, caption, message) -> {
            assertEquals(LogType.AUTOPARK, type);
            lines.add(level + " " + caption + ": " + message);
        });
    }

    @AfterEach
    void restore() {
        Logger.reset();
    }

    @Test
    void warnPassesWithoutEnablingTheType() {
        assertFalse(Logger.isTypeEnabled(LogType.AUTOPARK));
        // (46.75, 72) is inside the west hive base, so no route can start there.
        new AStarParkAlgorithm().calculatePathToPark(new RobotConfig(),
                new Waypoint(46.75, 72, 0), new Waypoint(10, 10, 0),
                BiobuzzField.obstacles());
        assertEquals(1, lines.size());
        assertTrue(lines.get(0).startsWith("WARN AStarParkAlgorithm: no park route"),
                lines.get(0));
        assertTrue(lines.get(0).contains("start is inside an inflated obstacle"), lines.get(0));
    }

    @Test
    void debugSummaryQuietUntilTypeEnabled() {
        AStarParkAlgorithm algorithm = new AStarParkAlgorithm();
        algorithm.calculatePathToPark(new RobotConfig(),
                new Waypoint(64, 120, 0), new Waypoint(10, 108, 0),
                BiobuzzField.obstacles());
        assertTrue(lines.isEmpty(), lines.toString());

        Logger.enableType(LogType.AUTOPARK);
        algorithm.calculatePathToPark(new RobotConfig(),
                new Waypoint(64, 120, 0), new Waypoint(10, 108, 0),
                BiobuzzField.obstacles());
        assertEquals(1, lines.size());
        assertTrue(lines.get(0).startsWith("DEBUG AStarParkAlgorithm: park route"),
                lines.get(0));
    }

    @Test
    void minimumLevelSilencesDebugSummaries() {
        Logger.enableType(LogType.AUTOPARK);
        Logger.setMinimumLevel(LogType.AUTOPARK, LogLevel.WARN);
        new AStarParkAlgorithm().calculatePathToPark(new RobotConfig(),
                new Waypoint(64, 120, 0), new Waypoint(10, 108, 0),
                BiobuzzField.obstacles());
        assertTrue(lines.isEmpty(), lines.toString());
    }
}
