package frc.util.MarinersController;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.Notifier;

import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CopyOnWriteArrayList;

/**
 * runs all the controllers
 * controllers in the same location share one thread, instead of every motor waking up a thread of its own
 */
public class ControllerMaster extends SubsystemBase {

    private static ControllerMaster instance;

    /** the frequency of controllers that calculate the pid on the robot controller (roboRIO) */
    public static final double ON_RIO_CONTROLLER_HZ = 100;

    /** the frequency of controllers that calculate the pid on the motor controller */
    public static final double MOTOR_CONTROLLER_HZ = 100;

    /** a thread that runs a group of controllers at the same frequency */
    private static final class ControlLoop {
        // written by the main thread while the notifier thread goes over it
        private final List<MarinersController> controllers = new CopyOnWriteArrayList<>();
        private final Notifier notifier;

        private ControlLoop(String name, double hz) {
            notifier = new Notifier(this::run);
            notifier.setName(name);
            notifier.startPeriodic(1 / hz);
        }

        private void run() {
            for (MarinersController controller : controllers) {
                try {
                    controller.runController();
                } catch (RuntimeException e) {
                    // the thread is shared, so a problem in one motor must not stop the others
                    controller.reportError("Controller loop crashed", e.toString());
                }
            }
        }
    }

    private final Map<MarinersController.ControllerLocation, ControlLoop> loops =
            new EnumMap<>(MarinersController.ControllerLocation.class);

    public static synchronized ControllerMaster getInstance(){
        if(instance == null){
            instance = new ControllerMaster();
        }
        return instance;
    }

    private ControllerMaster(){

    }

    private static double getHz(MarinersController.ControllerLocation location) {
        return switch (location){
            case MOTOR -> MOTOR_CONTROLLER_HZ;
            case RIO -> ON_RIO_CONTROLLER_HZ;
        };
    }

    /**
     * adds a controller to the loop of its location
     *
     * @return the frequency the controller will run at
     */
    public double addController(MarinersController controller, MarinersController.ControllerLocation location){
        double runningHZ = getHz(location);

        loops.computeIfAbsent(location, key -> new ControlLoop("Mariners " + key + " Controllers", runningHZ))
                .controllers.add(controller);

        return runningHZ;
    }

    public void stopLoop(){
        for(ControlLoop loop : loops.values()){
            loop.notifier.stop();
        }
    }

    @Override
    public void periodic() {
        for(ControlLoop loop : loops.values()){
            for(MarinersController controller : loop.controllers){
                controller.update();
            }
        }
    }
}
