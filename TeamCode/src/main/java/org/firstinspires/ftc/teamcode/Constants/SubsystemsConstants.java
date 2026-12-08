package org.firstinspires.ftc.teamcode.Constants;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class SubsystemsConstants {

    //Shooter
    public static final class ShooterConstants {
        public static final DcMotorSimple.Direction kShooterDirection= DcMotorSimple.Direction.REVERSE;

        public static final int kShooterSpeed = 1440;
    }

    public static final class IntakeConstants {
        public static final DcMotorSimple.Direction kIntakeDirection = DcMotorSimple.Direction.FORWARD;

        public static final double kIntakePower = 0.8;
        public static final double kLowIntakePower = 0.5;
    }
}
