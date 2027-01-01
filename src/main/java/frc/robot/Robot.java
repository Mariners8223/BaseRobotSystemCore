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

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.util.Elastic;


public class Robot extends LoggedRobot {
    private static final Field2d field = new Field2d();


    public Robot() {
        Logger.recordMetadata("ProjectName", "MyProject");

        // the real robot writes a log file, simulation only publishes, and replay runs an existing log file again
        if (isReal()) {
            Logger.addDataReceiver(new WPILOGWriter()); // on the roboRIO it writes to a USB drive (/U/logs)
            Logger.addDataReceiver(new NT4Publisher());
        }
        else if (frc.robot.Constants.ROBOT_TYPE != frc.robot.Constants.RobotType.REPLAY) {
            Logger.addDataReceiver(new NT4Publisher()); // plain simulation: publish to NetworkTables for AdvantageScope
        }
        else {
            setUseTiming(false); 
            String logPath = LogFileUtil.findReplayLog(); 
            Logger.setReplaySource(new WPILOGReader(logPath)); 
            Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        }

        SignalLogger.enableAutoLogging(false);
        DataLogManager.stop();

        Logger.start();
        new RobotContainer();

        SmartDashboard.putData("Field", field);
        SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());

        WebServer.start(5800, Filesystem.getDeployDirectory().getPath()); // lets Elastic download its layout

        Elastic.selectTab(1);
    }


    /**
     * +X points at the red wall, so the driving of red drivers has to be flipped.
     * Always ask again instead of saving the answer: the alliance can change until the match starts.
     *
     * @return false until the alliance is known
     */
    public static boolean isRedAlliance() {
        return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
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

        // RobotContainer.pollAlerts();
        // RobotContainer.updateElastic();
    }

}
