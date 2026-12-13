package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.AprilTagLimelightTest;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.DriveToPoint;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.Vision;
import org.firstinspires.ftc.teamcode.Util.AllianceColor;
import org.firstinspires.ftc.teamcode.Util.Vector;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.Vision;

import java.util.HashMap;
import java.util.List;


@TeleOp(name = "ShooterTest")
public class ShooterTest extends LinearOpMode{
    double deltaT;
    double timeCurrent;
    double timePre;
    double shootMotorConstant = 0.0;
    ElapsedTime timer;
    private Robot robot;
    DcMotor frontLeftMotor;
    DcMotor backLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backRightMotor;
    double ShootMotorPower = 0.55;
    double angleTolerance = 10.0;

    Servo kicker;

    private VoltageSensor battery;
    private ElapsedTime timer2;

    // Motor constants
    // 6000 RPM × 28 / 60 ≈ 2800 ticks/sec
    private static final double TICKS_PER_REV = 28.0;
    private static final double TARGET_RPM_FAR = 3800.0;
    private static final double TARGET_RPM_NEAR = 2900.0;

    // Voltage compensation constants
    private static final double REFERENCE_VOLTAGE = 12.0;

    private static final double BASE_P = 20.0;
    private static final double BASE_I = 0.0;
    private static final double BASE_D = 2.0;
    private static final double BASE_F = 11.7;


    private void initOpMode() {
        // Initialize DC motor objects
        timer = new ElapsedTime();
        HashMap<String, Boolean> flags = new HashMap<>();
        flags.put("web", true);
        flags.put("vision", false);
        DriveToPoint nav = new DriveToPoint(this);
        this.robot = new Robot(hardwareMap, telemetry, timer, nav, AllianceColor.BLUE, gamepad1, gamepad2, flags);
        timeCurrent = timer.nanoseconds();
        timePre = timeCurrent;

        telemetry.addData("Waiting for start", "...");
    }

    public void runShootMotor(double rpm){
        double tps = -(rpm * 28)/60; // 28 points per rotation
        robot.control.shootMotor.setVelocity(tps);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initOpMode();

        // Activates bulk reading, a faster way of reading data
        // IMPORTANT: Caches have to be cleared every loop
        List<LynxModule> allHubs = robot.hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        ElapsedTime timer = new ElapsedTime();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        telemetry.log().add("Initialized, ready to start");
        waitForStart();

        battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.clearAll();
        timeCurrent = timer.nanoseconds();
        timePre = timeCurrent;

        //==== Motor Initialization ====
        frontLeftMotor = hardwareMap.dcMotor.get("fl"); //1 port
        backLeftMotor = hardwareMap.dcMotor.get("rl");  //0
        frontRightMotor = hardwareMap.dcMotor.get("fr");    //3
        backRightMotor = hardwareMap.dcMotor.get("rr"); //2

        DcMotorEx shootMotor = hardwareMap.get(DcMotorEx.class, "shootMotor"); // ext 0
        DcMotor intakeMotorR = hardwareMap.dcMotor.get("intakeMotorR"); // ext 3
        DcMotor intakeMotorG = hardwareMap.dcMotor.get("intakeMotorG");
        Servo kicker = hardwareMap.servo.get("kicker");
        Servo pollenGate = hardwareMap.servo.get("pollenGate");
        Servo lastPollen = hardwareMap.servo.get("lastPollen");

        shootMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shootMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shootMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shootMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(BASE_P, BASE_I, BASE_D, BASE_F));
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        kicker.setDirection(Servo.Direction.REVERSE);
        pollenGate.setDirection(Servo.Direction.REVERSE);
        lastPollen.setDirection(Servo.Direction.REVERSE);

        double shooterRPM = 2700;
        double intakePower = 1;
        double kickerPos = 0;
        boolean intakeOn = false;
        boolean shooterOn = false;
        boolean pollenBlockOn = false;
        boolean kickerOn = false;
        boolean lastPollenOn = false;

        Vision camera = new Vision(telemetry, hardwareMap, AllianceColor.BLUE);
        camera.initDetectionPipelinePublic();

        while (opModeIsActive()){
            // Clears cache to refresh data
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }

            // update data from gamepads
            Robot.updateGamepads();

            intakeOn = gamepad1.a;

            if (gamepad1.yWasPressed()){
                pollenBlockOn = !pollenBlockOn;
            }

            if (gamepad1.xWasPressed()){
                kickerOn = !kickerOn;
            }

            if (gamepad1.leftBumperWasPressed()){
                lastPollenOn = !lastPollenOn;
            }

            if (intakeOn){
                intakeMotorR.setPower(-intakePower);
                intakeMotorG.setPower(intakePower);
                telemetry.addLine("Intake is ON");
            } else {
                intakeMotorR.setPower(0);
                intakeMotorG.setPower(0);
                telemetry.addLine("Intake is OFF");
            }

            if (Robot.gamepad1.dPadRight.isPressed()){
                kickerPos = kickerPos + 0.05;
            }

            if (Robot.gamepad1.dPadLeft.isPressed()){
                kickerPos = kickerPos - 0.05;
            }

            if (Robot.gamepad1.dPadUp.isPressed()){
                shooterRPM = shooterRPM + 10;
            }

            if (Robot.gamepad1.dPadDown.isPressed()){
                shooterRPM = shooterRPM - 10;
            }

            if (Robot.gamepad1.bButton.isPressed()){
                shooterOn = !shooterOn;
            }

            if (shooterOn){
                runShootMotor(shooterRPM);
                telemetry.addLine("Shooter ON");
            } else {
                runShootMotor(0);
                telemetry.addLine("Shooter OFF");
            }

            if (gamepad1.right_trigger >= 0.5){
                lastPollen.setPosition(0);
            }

            if (gamepad1.left_trigger >= 0.5){
                lastPollen.setPosition(kickerPos);
            }

            if (pollenBlockOn){
                pollenGate.setPosition(0.075);
            } else {
                pollenGate.setPosition(0.2);
            }

            if (kickerOn){
                kicker.setPosition(0.4);
            } else{
                kicker.setPosition(0.05);
            }

            if (lastPollenOn){
                lastPollen.setPosition(0);
            } else{
                lastPollen.setPosition(0.4);
            }

            telemetry.addData("Servo Position: ", kickerPos);

            telemetry.addData("Intake Power: ", intakePower);
            telemetry.addData("Shooter RPM: ", shooterRPM);
            telemetry.addData("Measured RPM: ", "%.0f", shootMotor.getVelocity() * 60 / TICKS_PER_REV);

            // for vision testing
            robot.limelight.loop();
            if(robot.limelight.detectMotif){
                telemetry.addLine("In the land of the blind, the robot with one eye is king");
            }
            else{
                telemetry.addLine("Thou hath been smited with blindness");
            }

            double tagBearing = camera.getRobotPosition(); // if it doesn't detect anything it returns 0 and is always within tolerance
            if(gamepad1.rightBumperWasPressed()){
                telemetry.addData("READ THIS --> Current tag bearing: ", tagBearing);
                // Last year's shooting code to reference when the turret is finished (rotate turret based upon the bearing with the autocorrect; bot might be moving but still applicable [citation needed])
                // https://github.com/The-Knights-of-Ni/Decode/blob/main/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/AutoFolsomBlueFar.java#L123

                // placeholder that isn't useful rn, drive train is unfinished as of this writing
//                if(tagBearing<angleTolerance && tagBearing>-angleTolerance){
//                    // for future me: make this using odometry or some other method that will not age like milk when the bot is aiming whilst moving normally
//                    frontLeftMotor.setPower(0);
//                    frontRightMotor.setPower(0);
//                    backLeftMotor.setPower(0);
//                    backRightMotor.setPower(0);
//                }
//                else{
//                    double sign = 1;
//                    if(tagBearing<0) sign = -1;
//                    frontLeftMotor.setPower(100*sign);
//                    frontRightMotor.setPower(-100*sign);
//                    backLeftMotor.setPower(100*sign);
//                    backRightMotor.setPower(-100*sign);
//                }
            }

            telemetry.update();
        }

        camera.stop();
    }
}
