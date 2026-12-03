package first.robot.commands;

import static org.wpilib.units.Units.Seconds;

import java.util.Set;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

import first.robot.Robot;
import first.robot.mechanisms.ExampleTurret;
import first.robot.mechanisms.Shooter;

public class TurnThenShoot implements Command{

    private ExampleTurret turret = Robot.getInstance().turret;
    private Shooter shooter = Robot.getInstance().shooter;

    @Override
    public void run(Coroutine coroutine) {
        Logger.recordOutput("TurnThenShoot", "IDK");
        coroutine.fork(turret.setGoalAndWait(6));
    }

    @Override
    public String name() {
        return "Turn Then Shoot";
    }

    @Override
    public Set<Mechanism> requirements() {
        return Set.of(turret);
        return Set.of(shooter);
    }

    
}
