package frc;

import frc.util.MarinersController.ControllerMaster;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;

/**
 * The base of every test that needs motors, commands or the driver station.
 * The clock is paused and only moves inside {@link #step}, so tests are fast and always give the same result.
 */
public abstract class SimTest {
    private static final double LOOP_SECONDS = 0.02;

    @BeforeEach
    void startSimulation() {
        HAL.initialize(500, 0);
        SimHooks.pauseTiming();

        // updates the motors. It registers itself only when it is first created, so it is registered again below
        ControllerMaster controllerMaster = ControllerMaster.getInstance();

        CommandScheduler scheduler = CommandScheduler.getInstance();
        scheduler.cancelAll();
        scheduler.unregisterAllSubsystems();
        scheduler.getDefaultButtonLoop().clear();
        scheduler.registerSubsystem(controllerMaster);

        DriverStationSim.resetData();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAutonomous(false); // not autonomous and not test is teleop
        DriverStationSim.setTest(false);
        setAlliance(AllianceStationID.Blue1);
        enable();
    }

    @AfterEach
    void stopSimulation() {
        disable();
        step(LOOP_SECONDS);
        CommandScheduler.getInstance().cancelAll();
    }

    protected static void enable() {
        DriverStationSim.setEnabled(true);
        sendDriverStationData();
    }

    protected static void disable() {
        DriverStationSim.setEnabled(false);
        sendDriverStationData();
    }

    /** UNKNOWN is what the robot sees before the driver station connects */
    protected static void setAlliance(AllianceStationID alliance) {
        DriverStationSim.setAllianceStationId(alliance);
        sendDriverStationData();
    }

    /** makes the robot see what was changed in DriverStationSim or in a simulated controller */
    protected static void sendDriverStationData() {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    /** runs the robot for this many simulated seconds: the motor loops, every periodic() and the commands */
    protected static void step(double seconds) {
        long loops = Math.round(seconds / LOOP_SECONDS);
        for (int i = 0; i < loops; i++) {
            SimHooks.stepTiming(LOOP_SECONDS);
            CommandScheduler.getInstance().run();
        }
    }
}
