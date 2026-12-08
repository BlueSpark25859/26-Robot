package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants.SubsystemsConstants;

@Autonomous(name = "Autoshooter2")
public class AutoShooter2 extends LinearOpMode {



    //Variables globales
    DcMotorEx leftFront, leftBack, rightFront, rightBack;
    DcMotor intake;

    DcMotorEx shooter;



    public IMU IMU;

    @Override
    public void runOpMode() throws InterruptedException {
        //Creación de motores e IMU
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        IMU = hardwareMap.get(IMU.class, "imu");
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);


        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotor.class, "intake");

        shooter.setDirection(SubsystemsConstants.ShooterConstants.kShooterDirection);
        intake.setDirection(SubsystemsConstants.IntakeConstants.kIntakeDirection);

        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);



        //Configuración para que los motores funcionen con encoder
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Configure encoders
        leftFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);


        //Inicializar IMU
        IMU.initialize(
                new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD))
        );

        IMU.resetYaw(); //Resetamos el angulo


        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("Heading1", obtenerAngulo()); //usamos telemetria para saber que angulo estamos observando

            telemetry.update();
            IMU.resetYaw();


            izquierda(0.8, 140);
            sleep(2000);


            break; //se acaba
        }
    }


// Creación de funciones adicionales //



    //funcion para esperar
    public void esperarAuto (double seconds) {
        double currentTime = getRuntime();
        while (getRuntime() < currentTime + seconds) {
            sleep(0);
            telemetry.addData("HEADING", obtenerAngulo());
            telemetry.update();
        }
    }

    //Función para giro preciso
    public void giroAngulo (double angulo) {
        double kp = 0.008;       // Ganancia proporcional (ajustable)
        double minPower = 0.07;  // Potencia mínima para vencer fricción estática
        double tolerancia = 0.3; // Error aceptable en grados

        while (opModeIsActive()) {
            double error = obtenerError(angulo);

            // Si el error es suficientemente pequeño, terminamos el giro
            if (Math.abs(error) <= tolerancia) break;

            // Calcular potencia proporcional
            double power = kp * error;

            // Asegurarse de que la potencia no sea demasiado baja
            if (Math.abs(power) < minPower) {
                power = minPower * Math.signum(error);
            }

            leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
            leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
            rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
            rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

            // Aplicar giro
            leftFront.setPower(power);
            leftBack.setPower(power);
            rightFront.setPower(-power);
            rightBack.setPower(-power);


            telemetry.addData("Ángulo actual", obtenerAngulo());
            telemetry.addData("Error", error);
            telemetry.addData("Potencia", power);
            telemetry.update();
        }

        // Detener motores al final del giro
        poderMotor(0);
    }



    //Función para obtener ángulo
    public double obtenerAngulo() {
        return -(IMU.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
    }


    //Funcionar para calcular error (posición objetivo - posición actual)
    public double obtenerError(double anguloObjetivo) {
        //Calcular el error (distancia al ángulo objetivo)
        double error = anguloObjetivo - obtenerAngulo();
        if (error > 180) error -= 360;
        if (error < -180) error += 360;
        return error;
    }

    //Función para avanzar recto (SIN CAMBIOS)
    public void avanzarRecto(double poder, double distanciaCM) {
        double targetAngle = obtenerAngulo();
        double kp = 0.015;
        // Calcular ticks necesarios (ajusta según tus motores y ruedas)
        double ticksPorVuelta = 280;
        double diametroRuedaCM = 9.2;
        double ticksPorCM = ticksPorVuelta / (Math.PI * diametroRuedaCM);
        int ticksObjetivo = (int) (distanciaCM * ticksPorCM);

        // Resetear encoders y configurar modo
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setTargetPosition(ticksObjetivo);
        leftBack.setTargetPosition(ticksObjetivo);
        rightFront.setTargetPosition(ticksObjetivo);
        rightBack.setTargetPosition(ticksObjetivo);

        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        leftFront.setPower(poder);
        leftBack.setPower(poder);
        rightFront.setPower(poder);
        rightBack.setPower(poder);

        leftFront.getCurrentPosition();
        leftFront.getDirection();
        rightFront.getDirection();

        while (opModeIsActive() &&
                (leftFront.isBusy() ||  rightFront.isBusy() ||
                        leftBack.isBusy()  ||  rightBack.isBusy())) {

            double error = obtenerError(targetAngle);
            double correction = error * kp;

            // Limitar la corrección para evitar sobresaturación
            correction = Math.max(Math.min(correction, 0.3), -0.3);

            // Aplicar corrección (izquierda o derecha)
            leftFront.setPower(poder + correction);
            leftBack.setPower(poder + correction);
            rightFront.setPower(poder - correction);
            rightBack.setPower(poder - correction);

            telemetry.addData("Angulo", leftFront.getCurrentPosition());
            telemetry.addData("DireccionMotorIzquierdo", leftFront.getDirection());
            telemetry.addData("DireccionMotorDerecho", rightFront.getDirection());
            telemetry.addData("Error", error);
            telemetry.addData("Corrección", correction);
            telemetry.addData("Heading: ", obtenerAngulo());
            telemetry.addData("LeftFront", leftFront.getCurrentPosition());
            telemetry.addData("LeftBack", leftBack.getCurrentPosition());
            telemetry.addData("R", rightFront.getCurrentPosition());
            telemetry.update();
        }

        poderMotor(0);
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // Retroceder en centímetros con encoders.
    // Antes avanzaba: ahora las direcciones se invierten dentro del método
    // y el target queda positivo (en la dirección "lógica" de cada motor).
    public void retrocederRecto(double poder, double distanciaCM) {
        double targetAngle = obtenerAngulo();
        double kp = 0.015;
        // Calcular ticks necesarios (ajusta según tus motores y ruedas)
        double ticksPorVuelta = 280;
        double diametroRuedaCM = 9.2;
        double ticksPorCM = ticksPorVuelta / (Math.PI * diametroRuedaCM);
        int ticksObjetivo = (int) (distanciaCM * ticksPorCM);

        // Resetear encoders y configurar modo
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Todas las ruedas al revés de las de avanzar
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        leftFront.setTargetPosition(ticksObjetivo);
        leftBack.setTargetPosition(ticksObjetivo);
        rightFront.setTargetPosition(ticksObjetivo);
        rightBack.setTargetPosition(ticksObjetivo);

        leftFront.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        leftBack.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        rightFront.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        rightBack.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);

        // En RUN_TO_POSITION la potencia siempre va positiva
        leftFront.setPower(Math.abs(poder));
        leftBack.setPower(Math.abs(poder));
        rightFront.setPower(Math.abs(poder));
        rightBack.setPower(Math.abs(poder));

        leftFront.getCurrentPosition();
        leftFront.getDirection();
        rightFront.getDirection();

        while (opModeIsActive() &&
                (leftFront.isBusy() ||  rightFront.isBusy() ||
                        leftBack.isBusy()  ||  rightBack.isBusy())) {

            double error = obtenerError(targetAngle);
            double correction = error * kp;

            // Limitar la corrección para evitar sobresaturación
            correction = Math.max(Math.min(correction, 0.3), -0.3);

            // Al ir en reversa la corrección va al revés que en avanzarRecto
            leftFront.setPower(Range.clip(Math.abs(poder) - correction, 0, 1));
            leftBack.setPower(Range.clip(Math.abs(poder) - correction, 0, 1));
            rightFront.setPower(Range.clip(Math.abs(poder) + correction, 0, 1));
            rightBack.setPower(Range.clip(Math.abs(poder) + correction, 0, 1));

            telemetry.addData("Angulo", leftFront.getCurrentPosition());
            telemetry.addData("DireccionMotorIzquierdo", leftFront.getDirection());
            telemetry.addData("DireccionMotorDerecho", rightFront.getDirection());
            telemetry.addData("Error", error);
            telemetry.addData("Corrección", correction);
            telemetry.addData("Heading: ", obtenerAngulo());
            telemetry.addData("L", leftFront.getCurrentPosition());
            telemetry.addData("R", rightFront.getCurrentPosition());
            telemetry.update();
        }

        poderMotor(0);
        leftFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    //Funcion de intake
    public void intake(double poderIntake) {
        intake.setPower(poderIntake);
    }


    public void shooter(double shooterVelocity) {


        shooter.setVelocity(shooterVelocity);

        //double diference = soltureL - soltureR;

        //Falta telemetria
        telemetry.addData("Poder shooters", shooterVelocity);
        telemetry.addData("Velocidad shooter derecho", shooterVelocity);
        telemetry.update();
    }



    //Funciones de giro
    public void enfrente(double velocidad){
        double minPower = 100;
        double maxPower = 2500;

        velocidad = Range.clip((velocidad),minPower, maxPower);


        leftFront.setVelocity(velocidad);
        rightFront.setVelocity(velocidad);
        leftBack.setVelocity(velocidad);
        rightBack.setVelocity(velocidad);

        telemetry.addData("FI Velocidad",leftFront.getVelocity());
        telemetry.addData("FD Velocidad", rightFront.getVelocity());
        telemetry.addData("AI Velocidad", leftBack.getVelocity());
        telemetry.addData("AD Velocidad", rightBack.getVelocity());
        telemetry.update();
    }
    public void atras(double poder){
        leftFront.setPower(-poder);
        rightFront.setPower(-poder);
        leftBack.setPower(-poder);
        rightBack.setPower(-poder);
    }

    // Derecha en centímetros con encoders (strafe mecanum).
    // Físicamente: LF adelante, RF atrás, LB atrás, RB adelante.
    // Con las direcciones base (LF/LB FORWARD, RF/RB REVERSE = adelante),
    // las ruedas que deben ir atrás (RF y LB) se invierten, y así todos
    // los targets quedan positivos.
    public void derecha(double poder, double distanciaCM){
        double targetAngle = obtenerAngulo();
        double kp = 0.015;
        double factorStrafe = 1.15; // calibrar
        double ticksPorVuelta = 280;
        double diametroRuedaCM = 9.2;
        double ticksPorCM = ticksPorVuelta / (Math.PI * diametroRuedaCM);
        int ticksObjetivo = (int) (distanciaCM * ticksPorCM * factorStrafe);

        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        leftFront.setTargetPosition(ticksObjetivo);
        rightFront.setTargetPosition(ticksObjetivo);
        leftBack.setTargetPosition(ticksObjetivo);
        rightBack.setTargetPosition(ticksObjetivo);

        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // En RUN_TO_POSITION la potencia siempre va positiva
        leftFront.setPower(Math.abs(poder));
        rightFront.setPower(Math.abs(poder));
        leftBack.setPower(Math.abs(poder));
        rightBack.setPower(Math.abs(poder));

        while (opModeIsActive() &&
                (leftFront.isBusy() ||  rightFront.isBusy() ||
                        leftBack.isBusy()  ||  rightBack.isBusy())) {

            double error = obtenerError(targetAngle);
            double correction = error * kp;
            correction = Math.max(Math.min(correction, 0.3), -0.3);

            leftFront.setPower(Range.clip(Math.abs(poder) + correction, 0, 1));
            rightFront.setPower(Range.clip(Math.abs(poder) + correction, 0, 1));
            leftBack.setPower(Range.clip(Math.abs(poder) - correction, 0, 1));
            rightBack.setPower(Range.clip(Math.abs(poder) - correction, 0, 1));

            telemetry.addData("Error", error);
            telemetry.addData("Corrección", correction);
            telemetry.addData("Heading: ", obtenerAngulo());
            telemetry.update();
        }

        poderMotor(0);
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // Izquierda en centímetros con encoders (strafe mecanum).
    // Físicamente: LF atrás, RF adelante, LB adelante, RB atrás.
    public void izquierda(double poder, double distanciaCM){
        double targetAngle = obtenerAngulo();
        double kp = 0.015;
        double factorStrafe = 2; // calibrar
        double ticksPorVuelta = 280;
        double diametroRuedaCM = 9.2;
        double ticksPorCM = ticksPorVuelta / (Math.PI * diametroRuedaCM);
        int ticksObjetivo = (int) (distanciaCM * ticksPorCM * factorStrafe);

        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setTargetPosition(ticksObjetivo);
        rightFront.setTargetPosition(ticksObjetivo);
        leftBack.setTargetPosition(ticksObjetivo);
        rightBack.setTargetPosition(ticksObjetivo);

        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // En RUN_TO_POSITION la potencia siempre va positiva
        leftFront.setPower(Math.abs(poder));
        rightFront.setPower(Math.abs(poder));
        leftBack.setPower(Math.abs(poder));
        rightBack.setPower(Math.abs(poder));

        while (opModeIsActive() &&
                (leftFront.isBusy() ||  rightFront.isBusy() ||
                        leftBack.isBusy()  ||  rightBack.isBusy())) {

            double error = obtenerError(targetAngle);
            double correction = error * kp;
            correction = Math.max(Math.min(correction, 0.3), -0.3);

            leftFront.setPower(Range.clip(Math.abs(poder) - correction, 0, 1));
            rightFront.setPower(Range.clip(Math.abs(poder) + correction, 0, 1));
            leftBack.setPower(Range.clip(Math.abs(poder) + correction, 0, 1));
            rightBack.setPower(Range.clip(Math.abs(poder) - correction, 0, 1));

            telemetry.addData("Error", error);
            telemetry.addData("Corrección", correction);
            telemetry.addData("Heading: ", obtenerAngulo());
            telemetry.update();
        }

        poderMotor(0);
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void poderMotor(double poder) {
        leftFront.setPower(poder);
        leftBack.setPower(poder);
        rightFront.setPower(poder);
        rightBack.setPower(poder);
    }}
