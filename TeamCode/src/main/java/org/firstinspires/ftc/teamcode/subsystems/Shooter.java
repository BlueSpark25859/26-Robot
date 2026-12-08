package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Constants.SubsystemsConstants;

public class Shooter {

    private final DcMotorEx shooterR;
    private final Servo gate;

    private static final double GATE_OPEN = 0.0;
    private static final double GATE_CLOSED = 0.4;

    private static final double VELOCITY_TOLERANCE = 100.0;
    double targetVelocity = 0;

    public Shooter(HardwareMap hardwareMap) {

        shooterR = hardwareMap.get(DcMotorEx.class, "shooter");
        gate = hardwareMap.get(Servo.class, "servo_one");

        shooterR.setDirection(SubsystemsConstants.ShooterConstants.kShooterDirection);

        shooterR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(32, 0, 0, 14);

        shooterR.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        shooterR.setVelocity(0);
    }

    //Start reaching velocity
    public void start() {
        closeGate();

        setVelocity(SubsystemsConstants.ShooterConstants.kShooterSpeed);
    }

    public void setVelocity(double velocity) {
        targetVelocity = velocity;
        shooterR.setVelocity(targetVelocity);
    }

    public void stop() {
        closeGate();
        setVelocity(0);
    }

    public void openGate() {gate.setPosition(GATE_OPEN);}

    public void closeGate() {gate.setPosition(GATE_CLOSED);}

    public double getVelocity() {return shooterR.getVelocity();}

    public double getTargetVelocity() {return targetVelocity;}

    public double getVelocityError() {return targetVelocity - getVelocity();}

    public boolean isAtSpeed() {
        return targetVelocity > 0 && Math.abs(getVelocityError()) <= VELOCITY_TOLERANCE;
    }
}
