/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/TargetOrdererAngleTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import java.util.concurrent.TimeUnit;

/**
 * Tests that target ordering handles very large headings.
 */
public class TargetOrdererAngleTest {

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    @Test
    @Timeout(value = 2000, unit = TimeUnit.MILLISECONDS)
    public void generate_hugeTargetHeading_returnsPromptly() {
        // Arrange: wrapping 1e10 rad by repeated subtraction takes over a billion steps.
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(10, 0, 1e10), HeadingPolicy.LOCKED)
                .addTarget(new Waypoint(20, 0, Double.NaN), HeadingPolicy.FREE);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(2, actual.getVisitedTargets().size());
    }
}
