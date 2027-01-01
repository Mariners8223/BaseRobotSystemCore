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
import com.ctre.phoenix6.StatusCode;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.net.WebServer;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.system.Filesystem;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.CommandScheduler;
import frc.util.CanConfig;
import frc.util.Elastic;


public class Robot extends LoggedRobot {
    private static final Field2d field = new Field2d();


    public Robot() {
        // has to stay first: the speed of the bus can't change after a CAN device was created
        if (isReal()) {
            StatusCode canFdStatus = CanConfig.enableCtreCanFd();
            Logger.recordMetadata("CAN FD on " + CanConfig.CTRE_PORT, canFdStatus.getName());
            if (!canFdStatus.isOK()) {
                DriverStationErrors.reportError(
                        "CAN FD didn't start on " + CanConfig.CTRE_PORT + ": " + canFdStatus.getName(), false);
            }
        }

        Logger.recordMetadata("ProjectName", "MyProject");

        // the real robot writes a log file, simulation only publishes, and replay runs an existing log file again
        if (isReal()) {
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

        Logger.start();
        new RobotContainer();

        Tunables.publish("Command Scheduler", CommandScheduler.getInstance());

        WebServer.start(5800, Filesystem.getDeployDirectory().getPath()); // lets Elastic download its layout

        Elastic.selectTab(1);
    }


    /**
     * +X points at the blue wall since 2027, so the driving of blue drivers has to be flipped (it used to be red).
     * Always ask again instead of saving the answer: the alliance can change until the match starts.
     *
     * @return false until the alliance is known
     */
    public static boolean isBlueAlliance() {
        return MatchState.getAlliance().orElse(Alliance.RED) == Alliance.BLUE;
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

}
