/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverUnvisitedTargetsTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Arrays;
import java.util.Collections;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests the unvisited targets reported for repeated targets.
 */
public class WeaverUnvisitedTargetsTest {

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    @Test
    public void generate_sameTargetTwiceWithLimit_reportsEveryUnvisitedEntry() {
        // Arrange
        Waypoint repeated = new Waypoint(30, 0, Double.NaN);
        Waypoint other = new Waypoint(60, 0, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .targets(repeated, repeated, other)
                .maxTargets(1);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(Collections.singletonList(repeated), actual.getVisitedTargets());
        assertEquals(Arrays.asList(repeated, other), actual.getUnvisitedTargets());
    }
}
