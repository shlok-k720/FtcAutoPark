package com.rmsftc.autopark.algorithms;

import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

@FunctionalInterface
public interface ParkAlgorithm {
    PathResult calculatePathToPark(RobotConfig config, Waypoint start, Waypoint end, Obstacle[] obstacles);
}
