package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class LauncherSubsystem extends SubsystemBase {
    private static final int SHOOTER_CAN_ID = 14;
    private static final int INTAKE_CAN_ID = 15;
    private static final double TRIGGER_DEADBAND = 0.05;

    private final SparkMax shooterMotor = new SparkMax(SHOOTER_CAN_ID, MotorType.kBrushed);
    private final SparkMax intakeMotor = new SparkMax(INTAKE_CAN_ID, MotorType.kBrushed);

    public LauncherSubsystem() {
        stop();
    }

    public void runFromTriggers(double leftTrigger, double rightTrigger) {
        leftTrigger = MathUtil.applyDeadband(leftTrigger, TRIGGER_DEADBAND);
        rightTrigger = MathUtil.applyDeadband(rightTrigger, TRIGGER_DEADBAND);

        double shooterOutput = 0.0;
        double intakeOutput = 0.0;

        if (rightTrigger > 0.0) {
            // Right trigger:
            // shooter positive
            // intake negative
            shooterOutput = rightTrigger;
            intakeOutput = -rightTrigger;
        } else if (leftTrigger > 0.0) {
            // Left trigger:
            // shooter positive
            // intake positive
            shooterOutput = leftTrigger*0.5; // slower so it doesn't overshoot and accidentally launch instead
            intakeOutput = leftTrigger*0.5;
        }

        shooterMotor.set(shooterOutput);
        intakeMotor.set(intakeOutput);
    }

    public void shoot(double speed) {
        shooterMotor.set(speed);
        intakeMotor.set(-speed);
    }

    public void stop() {
        shooterMotor.set(0.0);
        intakeMotor.set(0.0);
    }

    public Command fireForSeconds(double speed, double seconds) {
        return Commands.startEnd(
            () -> shoot(speed),
            () -> stop(),
            this
        ).withTimeout(seconds);
    }
}