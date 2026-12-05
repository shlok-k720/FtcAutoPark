package com.rmsftc.autopark.leave.algorithms;

import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

@FunctionalInterface
public interface LeaveAlgorithm {
    PathResult calculatePathToLeave(RobotConfig config, Waypoint start, FieldPerimeter fieldPerimeter);
}
