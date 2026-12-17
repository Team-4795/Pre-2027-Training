package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;

public class Shooter implements Mechanism {
    private double voltage;
    private double velocity;

    private FlywheelSim shooterSim = 
        new FlywheelSim(
            Models.flywheelFromPhysicalConstants(DCMotor.getKrakenX60(2), 0.002, 0.7), 
            DCMotor.getKrakenX60(2));

    public Shooter() {}

    public Command setVoltage(double volts) {
        return Command.runOnce(
            () -> {
                voltage = volts;
                shooterSim.setInputVoltage(volts); 

            }
        ).withName("Set Voltage");
    }

    public void periodic() {
        shooterSim.update(0.02);

        shooterSim.setInputVoltage(voltage); 
        shooterSim.update(0.02);
        velocity = shooterSim.getAngularVelocityRadPerSec(); 

        Logger.recordOutput("ShooterVoltage", voltage); 
        Logger.recordOutput("ShooterVelocity", velocity); 

        /* 1b. Logging
        Update the shooter's velocity and voltage,
        then log them so that you can see it moving in Advantagescope
        Hint: Use Logger (the Littleton Robotics one).
         */
    }
}