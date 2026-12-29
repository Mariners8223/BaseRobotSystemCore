// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.List;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import com.ctre.phoenix6.SignalLogger;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.net.WebServer;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.system.Filesystem;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.CommandScheduler;
import frc.util.Elastic;


public class Robot extends LoggedRobot {
    public static boolean isRedAlliance = false;

    /**
     * +X points at the blue wall since 2027, so the driving of blue drivers has to be flipped (it used to be red).
     * false until the alliance is known
     */
    public static boolean isBlueAlliance = false;

    private static final Field2d field = new Field2d();


    public Robot() {
        Logger.recordMetadata("ProjectName", "MyProject");

        //fix: CHANGE: three cases instead of two (real / sim / replay).
        // REASON: before, anything that wasn't the real robot went into log REPLAY and asked for a log file, so a
        // normal simulation could not run. Now replay only happens when Constants.ROBOT_TYPE == REPLAY.
        if (isReal()) {
            //fix: PREVIOUS VERSION (before the fix):
            //    Logger.addDataReceiver(new WPILOGWriter()); 
            //    Logger.addDataReceiver(new NT4Publisher()); 
            Logger.setVendorLogDirectory("/home/systemcore/logs/");
            Logger.addDataReceiver(new WPILOGWriter());
            Logger.addDataReceiver(new NT4Publisher());
        }
        else if (frc.robot.Constants.ROBOT_TYPE != frc.robot.Constants.RobotType.REPLAY) {
            Logger.addDataReceiver(new NT4Publisher()); // plain simulation: publish to NetworkTables for AdvantageScope
        }
        else {
            setUseTiming(false); 
            String logPath = LogFileUtil.findReplayLog(); 
            Logger.setReplaySource(new WPILOGReader(logPath)); 
            Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")).withNoCompression());
        }

        SignalLogger.enableAutoLogging(false);
        DataLogManager.stop();

        updateAlliance();

        Logger.start();
        new RobotContainer();

        Tunables.publish("Command Scheduler", CommandScheduler.getInstance());

        WebServer.start(5800, Filesystem.getDeployDirectory().getPath()); // lets Elastic download its layout

        Elastic.selectTab(1);
    }


    private static void updateAlliance() {
        Alliance alliance = MatchState.getAlliance().orElse(null);

        isRedAlliance = alliance == Alliance.RED;
        isBlueAlliance = alliance == Alliance.BLUE;
    }

    public static void clearObjectPoseField(String name) {
        field.getObject(name).setPoses();
    }

    public static void setTrajectoryField(String name, List<Pose2d> poses) {
        field.getObject(name).setPoses(poses);
    }

    public static void setRobotPoseOnField(Pose2d pose) {
        field.setRobotPose(pose);
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
        Telemetry.log("Field", field);

        // RobotContainer.pollAlerts();
        // RobotContainer.updateElastic();
    }

    @Override
    public void disabledPeriodic() {
        updateAlliance();
    }


}
