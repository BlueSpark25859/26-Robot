package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants.SubsystemsConstants;
import org.firstinspires.ftc.teamcode.Constants.SubsystemsConstants.*;

public class Intake {

    private final DcMotorEx intake;
    private final CRServo servoBall;

    private static final double INTAKE_POWER = IntakeConstants.kIntakePower;
    private static final double LOW_INTAKE_POWER = IntakeConstants.kLowIntakePower;
    private static final double SERVO_POWER = 0.5;

    public Intake(HardwareMap hardwareMap) {

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        servoBall = hardwareMap.get(CRServo.class, "servoball");

        intake.setDirection(SubsystemsConstants.IntakeConstants.kIntakeDirection);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        servoBall.getController().pwmEnable();

        stop();
    }

    public void collect() {
        intake.setPower(INTAKE_POWER);
        servoBall.setPower(-SERVO_POWER);
    }

    public void reverse() {
        intake.setPower(-INTAKE_POWER);
        servoBall.setPower(SERVO_POWER);
    }

    public void feed() {
        intake.setPower(LOW_INTAKE_POWER);
        servoBall.setPower(0);
    }

    public void stop() {
        intake.setPower(0);
        servoBall.setPower(0);
    }
}
