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
 * {@link AutoParkLogType#AUTOPARK} — no autopark Log wrapper. WARN
 * bypasses the type filter (passes never-enabled and after
 * {@code disableType}); DEBUG summaries stay quiet until
 * {@code Logger.enableType(AutoParkLogType.AUTOPARK)}. A minimum
 * level above WARN is the one filter WARN does not bypass.
 */
class LoggingTest {

    private final List<String> lines = new ArrayList<>();

    @BeforeEach
    void capture() {
        Logger.reset();
        Logger.attachSink((type, level, caption, message) -> {
            assertEquals(AutoParkLogType.AUTOPARK, type);
            lines.add(level + " " + caption + ": " + message);
        });
    }

    @AfterEach
    void restore() {
        Logger.reset();
    }

    @Test
    void warnPassesWithoutEnablingTheType() {
        assertFalse(Logger.isTypeEnabled(AutoParkLogType.AUTOPARK));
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

        Logger.enableType(AutoParkLogType.AUTOPARK);
        algorithm.calculatePathToPark(new RobotConfig(),
                new Waypoint(64, 120, 0), new Waypoint(10, 108, 0),
                BiobuzzField.obstacles());
        assertEquals(1, lines.size());
        assertTrue(lines.get(0).startsWith("DEBUG AStarParkAlgorithm: park route"),
                lines.get(0));
    }

    @Test
    void minimumLevelSilencesDebugSummaries() {
        Logger.enableType(AutoParkLogType.AUTOPARK);
        Logger.setMinimumLevel(AutoParkLogType.AUTOPARK, LogLevel.WARN);
        new AStarParkAlgorithm().calculatePathToPark(new RobotConfig(),
                new Waypoint(64, 120, 0), new Waypoint(10, 108, 0),
                BiobuzzField.obstacles());
        assertTrue(lines.isEmpty(), lines.toString());
    }
    @Test
    void warnPassesEvenAfterDisableType() {
        Logger.enableType(AutoParkLogType.AUTOPARK);
        Logger.disableType(AutoParkLogType.AUTOPARK);
        assertFalse(Logger.isTypeEnabled(AutoParkLogType.AUTOPARK));
        new AStarParkAlgorithm().calculatePathToPark(new RobotConfig(),
                new Waypoint(46.75, 72, 0), new Waypoint(10, 10, 0),
                BiobuzzField.obstacles());
        assertEquals(1, lines.size(), lines.toString());
        assertTrue(lines.get(0).startsWith("WARN AStarParkAlgorithm: no park route"),
                lines.get(0));
    }

    @Test
    void minimumLevelAboveWarnDropsWarnings() {
        // The WARN bypass is only the type filter: a per-type floor
        // of ERROR still silences WARN.
        Logger.setMinimumLevel(AutoParkLogType.AUTOPARK, LogLevel.ERROR);
        new AStarParkAlgorithm().calculatePathToPark(new RobotConfig(),
                new Waypoint(46.75, 72, 0), new Waypoint(10, 10, 0),
                BiobuzzField.obstacles());
        assertTrue(lines.isEmpty(), lines.toString());
    }
}
