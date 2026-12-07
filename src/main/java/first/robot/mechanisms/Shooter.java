package first.robot.mechanisms;

import static org.wpilib.units.Units.derive;
import first.robot.mechanisms.Shooter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.FlywheelSim;
import org.littletonrobotics.junction.Logger;

@SuppressWarnings("unused")
public class Shooter implements Mechanism {
    @SuppressWarnings("unused")
    private double voltage; 
    @SuppressWarnings("unused")
    private double velocity;

    private FlywheelSim shooterSim = 
        new FlywheelSim(
            Models.flywheelFromPhysicalConstants(DCMotor.getKrakenX60(2), 0.002, 0.7), 
            DCMotor.getKrakenX60(2));

    public Shooter() {}
     public Command setVoltage(double volts) {
         return run(coroutine -> {
            shooterSim.setInputVoltage(volts);
        }).named("Shooter/setVoltage");
       
 
    
         

        /* 1a. Finish this command!
        Write a command to set the voltage of the simulated shooter.
         */
       
    }

    @SuppressWarnings("unused")
    private void run(Command setVoltage) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'run'");
    }

    public void periodic() {
        double velocityRPM = shooterSim.getAngularVelocity();
        double appliedVolts = shooterSim.getInputVoltage();
        shooterSim.update(0.02);
        shooterSim.getAngularVelocity(); 
        shooterSim.setInput(appliedVolts); 
         Logger.recordOutput("Shooter/VelocityRPM",velocityRPM);
     Logger.recordOutput("Shooter/Voltage", appliedVolts);
    
        

        /* 1b. Logging
        Update the shooter's velocity and voltage,
        then log them so that you can see it moving in Advantagescope
        Hint: Use Logger (the Littleton Robotics one).
         */
    }
}