package org.firstinspires.ftc.teamcode.TeleOps;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.concurrent.TimeUnit;

@TeleOp(name = "1MecanumTeleop")

public class MecanumTeleOp extends LinearOpMode {
    public int servoCount = 0;
    private double lastAngle = 0;
    private double totalAngle = 0;
    private double target = 0;
    boolean isCorrecting;
    public int i = 0;
    private double error;

    DcMotorEx strafePod, drivePod;

    private static final double TICKS_PER_REV = 2000.0;
    private static final double WHEEL_DIAMETER_MM = 32.0;

    DcMotorEx shooter, intake;

    Servo servoOne;

    CRServo servoBall;
    //servoOne.setPosition(0.5);
    //limit the servo movement to a certain range

    final double kpYawAprilTag = 30;          // Ganancia Proporcional
    // Límite máximo de corrección de giro
    final double ANGLE_TOLERANCE = 2.0;

    // Configuración de cámara y filtros de Tags
    private final boolean USE_WEBCAM = true;
    private final int DESIRED_TAG_ID = -1; // -1 = Cualquier Tag individual
    private final String DESIRED_CLUSTER_NAME = null; // null = Cualquier Cluster

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    // Variables del objetivo detectado
    private boolean targetFound = false;
    private double targetBearing = 0;


    public void initAprilTag() {

        aprilTag = new AprilTagProcessor.Builder().build();
        aprilTag.setDecimation(2);

        if (USE_WEBCAM) {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(aprilTag)
                    .build();
        } else {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(BuiltinCameraDirection.BACK)
                    .addProcessor(aprilTag)
                    .build();
        }
    }

    public void setManualExposure(int exposureMS, int gain) {
        if (visionPortal == null) return;

        while (!isStopRequested() && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            sleep(20);
        }

        if (!isStopRequested()) {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl != null) {
                if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                    exposureControl.setMode(ExposureControl.Mode.Manual);
                    sleep(50);
                }
                exposureControl.setExposure((long) exposureMS, TimeUnit.MILLISECONDS);
                sleep(20);
            }

            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            if (gainControl != null) {
                gainControl.setGain(gain);
                sleep(20);
            }
        }
    }
    public void runOpMode() throws InterruptedException {

        initAprilTag();
        setManualExposure(200, 100);

        waitForStart();


        telemetry.addData("Status", "Started");
        telemetry.update();


        DcMotorEx leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        DcMotorEx leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        DcMotorEx rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        DcMotorEx rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");


        servoOne = hardwareMap.get(Servo.class, "servo_one");

        servoBall = hardwareMap.get(CRServo.class, "servoball");
        servoBall.getController().pwmEnable();


        leftFront.setDirection(DcMotorEx.Direction.FORWARD);
        leftBack.setDirection(DcMotorEx.Direction.FORWARD);
        rightFront.setDirection(DcMotorEx.Direction.REVERSE);
        rightBack.setDirection(DcMotorEx.Direction.REVERSE);

        leftFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        leftFront.setVelocityPIDFCoefficients(15, 3, 0, 12);
        leftBack.setVelocityPIDFCoefficients(15, 3, 0, 12);
        rightFront.setVelocityPIDFCoefficients(15, 3, 0, 12);
        rightBack.setVelocityPIDFCoefficients(15, 3, 0, 12);


        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        strafePod = hardwareMap.get(DcMotorEx.class, "intake");
        drivePod = hardwareMap.get(DcMotorEx.class, "podSide");


        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        shooter.setVelocityPIDFCoefficients(32, 0, 0, 14);
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        intake.setDirection(DcMotorEx.Direction.REVERSE);


        IMU IMU = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);

        IMU.initialize(new IMU.Parameters(RevOrientation));

        int initialFrontTicks = drivePod.getCurrentPosition();
        int initialSideTicks = strafePod.getCurrentPosition();

        //Set max und min scale for servo
        // 3. Calcular la corrección usando solo la P del PID
        double pCorrection;

        // 4. Sumar la corrección al giro base para permitir movimiento simultáneo

        waitForStart();


        while (opModeIsActive()) {

            targetFound = false;
            List<AprilTagDetection> currentDetections = aprilTag.getDetections();

            for (AprilTagDetection detection : currentDetections) {
                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                    if (single.metadata != null && single.ftcPose != null) {
                        targetBearing = single.ftcPose.bearing;
                        targetFound = true;
                        break;
                    }
                } else if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                    if (cluster.metadata != null && cluster.ftcPose != null) {
                        targetBearing = cluster.ftcPose.bearing;
                        targetFound = true;
                        break;
                    }
                }
            }


            //IMU ==========================================================================================================================

            /*double orientation = IMU.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double deltaAngle = orientation - lastAngle;

            if (deltaAngle < -180) {
                deltaAngle += 360;
            } else if (deltaAngle > 180) {
                deltaAngle -= 360;
            }

            totalAngle += deltaAngle;
            lastAngle = orientation;

             */

            int ticksSide = strafePod.getCurrentPosition() - initialFrontTicks;
            int ticksFront = drivePod.getCurrentPosition() - initialSideTicks;

            double distanceMMFront = (ticksFront / TICKS_PER_REV) * Math.PI * WHEEL_DIAMETER_MM;
            double distanceMMSide = (ticksSide / TICKS_PER_REV) * Math.PI * WHEEL_DIAMETER_MM;

            //DRIVER CODE ==================================================================================================================

            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_trigger - gamepad1.left_trigger;

            boolean slowmode = gamepad1.a;
            double maxPower = slowmode ? 500 : 1500;

            double frontLeftInputVel = Range.clip((drive + strafe + turn), -1, 1);
            double backLeftInputVel = Range.clip((drive - strafe + turn), -1, 1);
            double frontRightInputVel = Range.clip((drive - strafe - turn), -1, 1);
            double backRightInputVel = Range.clip((drive + strafe - turn), -1, 1);

            frontLeftInputVel = frontLeftInputVel * maxPower;
            frontRightInputVel = frontRightInputVel * maxPower;
            backLeftInputVel = backLeftInputVel * maxPower;
            backRightInputVel = backRightInputVel * maxPower;


            double lFPower = frontLeftInputVel;
            double rFPower = frontRightInputVel;
            double lBPower = backLeftInputVel;
            double rBPower = backRightInputVel;

            double YawAprilTagError = targetBearing * kpYawAprilTag;

            if (gamepad1.right_bumper && targetFound) {
                lFPower = frontLeftInputVel - YawAprilTagError;
                rFPower = frontRightInputVel + YawAprilTagError;
                lBPower = backLeftInputVel - YawAprilTagError;
                rBPower = backRightInputVel + YawAprilTagError;
                isCorrecting = true;
                if(!gamepad2.isRumbling()){gamepad2.rumble(500);}
            } else {isCorrecting = false;}

            leftFront.setVelocity(lFPower);
            leftBack.setVelocity(lBPower);
            rightFront.setVelocity(rFPower);
            rightBack.setVelocity(rBPower);


            //OPERATOR CODE=================================================================================================================

            int shooterSpeed = 1440;
            boolean isOpen = shooter.getVelocity() >= shooterSpeed - 100;

            if (gamepad2.a) {
                intake.setPower(0.85);
                servoBall.setPower(0.5);
            } else {
                intake.setPower(0);
                servoBall.setPower(0);
            }

            if (gamepad2.y) {
                intake.setPower(-0.85);
                servoBall.setPower(-0.5);
            }


            if (isOpen) {
                intake.setPower(-0.85);
                servoOne.setPosition(0.0);
            }



            if (gamepad2.left_bumper) {
                shooter.setVelocity(shooterSpeed);

            } else {
                shooter.setVelocity(0);
                servoOne.setPosition(0.4);
            }
            //Comment this

            //Change logic to servo positions instead of using power per servoCount

            //Telemetry ====================================================================================================================

            telemetry.addData("Servo: ", isOpen);

            telemetry.addLine("DRIVER TELEMETRY");
            telemetry.addData("leftFront", leftFront.getVelocity());
            telemetry.addData("leftBack", leftBack.getVelocity());
            telemetry.addData("rightFront", rightFront.getVelocity());
            telemetry.addData("rightBack", rightBack.getVelocity());

            telemetry.addLine("OPERATOR TELEMETRY");
            telemetry.addData("shooter velocity: ", shooter.getVelocity());
            telemetry.addData("intake power", intake.getPower());
            telemetry.addData("Servo count", servoCount);

            telemetry.addLine("Odometry");
            telemetry.addData("Total Angle", totalAngle);
            telemetry.addData("Encoder Front ticks", ticksFront);
            telemetry.addData("Encoder Side ticks", ticksSide);
            telemetry.addData("Distance Front (mm)", distanceMMFront);
            telemetry.addLine();
            telemetry.addData("Distance Front (cm)", distanceMMFront / 10.0);
            telemetry.addData("Distance Side (cm)", distanceMMSide / 10.0);

            telemetry.addData("Tag Encontrado", targetFound);
            telemetry.addData("Error (Bearing)", "%.2f grados", targetBearing);
            telemetry.addData("isCorrecting", isCorrecting);
            telemetry.addData("correction", YawAprilTagError);
            telemetry.update();
        }
    }
}