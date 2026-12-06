package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.algorithms.ParkAlgorithm;
import com.rmsftc.autopark.follow.FollowAlgorithm;
import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.leave.algorithms.LeaveAlgorithm;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import java.util.function.Supplier;

public class AutoPark {
    public final ParkAlgorithm parkAlgorithm;
    public final LeaveAlgorithm leaveAlgorithm;
    public final FollowAlgorithm followAlgorithm;
    public FieldPerimeter fieldPerimeter;
    public Obstacle[] obstacles;
    public RobotConfig robotConfig;
    public Supplier<Waypoint> localizer;

    public AutoPark(Supplier<Waypoint> localizer, ParkAlgorithm parkAlgorithm, LeaveAlgorithm leaveAlgorithm, FollowAlgorithm followAlgorithm, FieldPerimeter fieldPerimeter, Obstacle[] obstacles, RobotConfig robotConfig) {
        this.localizer = localizer;
        this.parkAlgorithm = parkAlgorithm;
        this.leaveAlgorithm = leaveAlgorithm;
        this.followAlgorithm = followAlgorithm;
        this.fieldPerimeter = fieldPerimeter;
        this.obstacles = obstacles;
        this.robotConfig = robotConfig;
    }
    //other methods

    public PathResult generatePathToPark(double innerVal) {
        return parkAlgorithm.calculatePathToPark(
                robotConfig,
                localizer.get(),
                localizer.get(),//end todo, find the closest point using innerVal
                obstacles
        );
    }
}
