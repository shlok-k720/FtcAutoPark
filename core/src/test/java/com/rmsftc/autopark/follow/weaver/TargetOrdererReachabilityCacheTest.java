/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/TargetOrdererReachabilityCacheTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Tests that target selection asks the reachability check about each pair only once.
 */
public class TargetOrdererReachabilityCacheTest {

    @Test
    public void select_exhaustiveSearch_checksEachPairOnce() {
        // Arrange
        List<Waypoint> targets = new ArrayList<>();

        for (int i = 0; i < 7; i++) {
            targets.add(new Waypoint(10 * i, (i * 7) % 5 * 10, Double.NaN));
        }

        int[] calls = {0};

        // Act
        List<Waypoint> actual = TargetOrderer.select(new Waypoint(0, 0, Double.NaN), 0, targets, 7, new PathConfig(), (from, target) -> {
            calls[0]++;
            return true;
        });

        // Assert: at most one call per (from, target) pair.
        assertEquals(7, actual.size());
        assertTrue(calls[0] <= 8 * 7, "calls=" + calls[0]);
    }

    @Test
    public void select_blockedTargets_areStillLeftOut() {
        // Arrange
        Waypoint blocked = new Waypoint(50, 50, Double.NaN);
        List<Waypoint> targets = new ArrayList<>();
        targets.add(new Waypoint(10, 0, Double.NaN));
        targets.add(blocked);
        targets.add(new Waypoint(20, 0, Double.NaN));

        // Act
        List<Waypoint> actual = TargetOrderer.select(
                new Waypoint(0, 0, Double.NaN), 0, targets, 3, new PathConfig(), (from, target) -> target != blocked);

        // Assert
        assertEquals(2, actual.size());
        assertTrue(!actual.contains(blocked));
    }
}
