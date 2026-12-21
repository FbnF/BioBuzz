package org.firstinspires.ftc.teamcode.NewTeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.NewTeleOp.Services.RobotHardware;
import org.firstinspires.ftc.teamcode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

// gp1: left/right sticks = drive
// gp1: a/b = intake forward/reverse
// gp1: x/y = intake helper forward/reverse
// gp1: left/right bumpers = side servo forward/reverse
// gp2: a = toggle front servo up/down
// gp2: b/x = flower servo forward/reverse
// gp2: y = feed servo
// gp2: left trigger = block servo open/close
// gp2: right trigger = shooter launch motor test tps
@Configurable
@TeleOp(name = "IndividualSystemsTest", group = "Diagnostics")
public class IndividualSystemsTest extends LinearOpMode {

    private RobotHardware robot = RobotHardware.getInstance();
    private Follower follower;

    private boolean prevG2A = false;
    private boolean frontServoDown = false;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        robot.init(hardwareMap);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(0, 0, 0));
        follower.startTeleopDrive(true);

        robot.launchMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(500, 3, 0, 4));

        waitForStart();

        while (opModeIsActive()) {
            follower.update();

            double axial = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;
            follower.setTeleOpDrive(axial, lateral, turn, true);

            double intakePower = 0.0;
            if (gamepad1.a) {
                intakePower = 0.8;
            } else if (gamepad1.b) {
                intakePower = -0.8;
            }
            robot.intakeMotor.setPower(intakePower);

            double intakeHelperPos = ShooterConfig.INTAKE_HELPER_INIT_POS;
            if (gamepad1.x) {
                intakeHelperPos = ShooterConfig.INTAKE_HELPER_INTAKE_POS;
            } else if (gamepad1.y) {
                intakeHelperPos = ShooterConfig.INTAKE_HELPER_INIT_POS;
            }
            robot.intakeHelper.setPosition(intakeHelperPos);

            double sideServoPower = 0.0;
            if (gamepad1.left_bumper) {
                sideServoPower = 1.0;
            } else if (gamepad1.right_bumper) {
                sideServoPower = -1.0;
            }
            robot.sideServo.setPower(sideServoPower);

            boolean aPressed = gamepad2.a;
            if (aPressed && !prevG2A) {
                frontServoDown = !frontServoDown;
            }
            prevG2A = aPressed;
            double frontPos = frontServoDown ? ShooterConfig.FRONT_SERVO_FLOWER_POS : ShooterConfig.FRONT_SERVO_INIT_POS;
            robot.frontServo.setPosition(frontPos);

            double flowerPower = 0.0;
            if (gamepad2.b) {
                flowerPower = 1.0;
            } else if (gamepad2.x) {
                flowerPower = -1.0;
            }
            robot.flowerServo.setPower(flowerPower);

            double feedPower = 0.0;
            if (gamepad2.y) {
                feedPower = ShooterConfig.FEED_DEFAULT;
            }
            robot.feedServo.setPower(feedPower);

            if (gamepad2.left_trigger > 0.5) {
                robot.blockServo.setPosition(0.38);
            } else {
                robot.blockServo.setPosition(0.26);
            }

            if (gamepad2.right_trigger > 0.5) {
                robot.launchMotor.setVelocity(1145.0);
            } else {
                robot.launchMotor.setVelocity(0.0);
            }

            telemetry.addLine("=== INDIVIDUAL SYSTEMS TEST ===");
            telemetry.addData("Intake Motor Power", intakePower);
            telemetry.addData("Intake Helper Position", intakeHelperPos);
            telemetry.addData("Side Servo Power", sideServoPower);
            telemetry.addData("Flower Servo Power", flowerPower);
            telemetry.addData("Front Servo Position", frontPos);
            telemetry.addData("Feed Servo Power", feedPower);
            telemetry.addData("Block Servo Position", robot.blockServo.getPosition());
            telemetry.addData("Shooter Target TPS", gamepad2.right_trigger > 0.5 ? 1145.0 : 0.0);
            telemetry.addData("Shooter Actual TPS", robot.launchMotor.getVelocity());
            telemetry.addData("Distance Sensor (MM)", robot.rangeSensor.getDistance(DistanceUnit.MM));
            telemetry.update();
        }

        robot.launchMotor.setPower(0);
        robot.intakeMotor.setPower(0);
        robot.feedServo.setPower(0);
        robot.sideServo.setPower(0);
        robot.intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS);
        robot.flowerServo.setPower(0);
    }
}
