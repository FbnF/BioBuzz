package org.firstinspires.ftc.teamcode.BiobuzzAuto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.configs.HardwareConfig;
import org.firstinspires.ftc.teamcode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous(name = "Tip2P1", group = "Autonomous")
public class Tip2P1 extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private DcMotorEx shooter;
    private CRServo feed;
    private CRServo sideServo;
    private CRServo intakeHelper;
    private CRServo flowerServo;
    private Servo frontServo;
    private Servo blockServo;
    private DistanceSensor rangeSensor;

    private final double shooter_Vel = 1145.0;
    private final double shooter_Vel_2 = 1155.0;

    public static double startX = 54.8604;
    public static double startY = 8.6331;
    public static double startRotation = 90;

    public static double path1X = 13.5;
    public static double path1Y = 44.8;
    public static double path1Rotation = 158;

    public static double point2Control1X = 31.4384;
    public static double point2Control1Y = 63.5877;
    public static double point2Control1Rotation = 0;

    public static double point2X = 33.5318;
    public static double point2Y = 129.346;
    public static double point2Rotation = 304;

    public static double point3X = 27.1744;
    public static double point3Y = 115.9469;
    public static double point3Rotation = 250;

    public static double point4X = 40;
    public static double point4Y = 120;
    public static double point4Rotation = 100;

    public static double point5X = 40.3;
    public static double point5Y = 131.5;
    public static double point5Rotation = 73;

    public static double point6X = 33.5318;
    public static double point6Y = 129.346;
    public static double point6Rotation = 310;

    public static double point7Control1X = 51.44;
    public static double point7Control1Y = 111.2;
    public static double point7Control1Rotation = 0;

    public static double point7Control2X = 38.02;
    public static double point7Control2Y = 113;
    public static double point7Control2Rotation = 0;

    public static double point7X = 16;
    public static double point7Y = 100;
    public static double point7Rotation = 290;

    private final Pose startPose = new Pose(startX, startY, Math.toRadians(startRotation));
    private final Pose path1Pose = new Pose(path1X, path1Y, Math.toRadians(path1Rotation));
    private final Pose point2Control1 = new Pose(point2Control1X, point2Control1Y, Math.toRadians(point2Control1Rotation));
    private final Pose point2Pose = new Pose(point2X, point2Y, Math.toRadians(point2Rotation));
    private final Pose point3Pose = new Pose(point3X, point3Y, Math.toRadians(point3Rotation));
    private final Pose point4Pose = new Pose(point4X, point4Y, Math.toRadians(point4Rotation));
    private final Pose point5Pose = new Pose(point5X, point5Y, Math.toRadians(point5Rotation));
    private final Pose point6Pose = new Pose(point6X, point6Y, Math.toRadians(point6Rotation));
    private final Pose point7Control1 = new Pose(point7Control1X, point7Control1Y, Math.toRadians(point7Control1Rotation));
    private final Pose point7Control2 = new Pose(point7Control2X, point7Control2Y, Math.toRadians(point7Control2Rotation));
    private final Pose point7Pose = new Pose(point7X, point7Y, Math.toRadians(point7Rotation));

    private PathChain path1Chain, path2Chain, path3Chain, path4Chain, path5Chain, path6Chain, path7Chain;

    public void buildPaths() {
        path1Chain = follower.pathBuilder()
                .addPath(new BezierLine(startPose, path1Pose))
                .setLinearHeadingInterpolation(startPose.getHeading(), path1Pose.getHeading())
                .setGlobalDeceleration()
                .build();

        path2Chain = follower.pathBuilder()
                .addPath(new BezierCurve(path1Pose, point2Control1, point2Pose))
                .setLinearHeadingInterpolation(path1Pose.getHeading(), point2Pose.getHeading())
                .setGlobalDeceleration()
                .build();

        path3Chain = follower.pathBuilder()
                .addPath(new BezierLine(point2Pose, point3Pose))
                .setLinearHeadingInterpolation(point2Pose.getHeading(), point3Pose.getHeading())
                .setGlobalDeceleration()
                .build();

        path4Chain = follower.pathBuilder()
                .addPath(new BezierLine(point3Pose, point4Pose))
                .setLinearHeadingInterpolation(point3Pose.getHeading(), point4Pose.getHeading())
                .setGlobalDeceleration()
                .build();

        path5Chain = follower.pathBuilder()
                .addPath(new BezierLine(point4Pose, point5Pose))
                .setLinearHeadingInterpolation(point4Pose.getHeading(), point5Pose.getHeading())
                .setGlobalDeceleration()
                .build();

        path6Chain = follower.pathBuilder()
                .addPath(new BezierLine(point5Pose, point6Pose))
                .setLinearHeadingInterpolation(point5Pose.getHeading(), point6Pose.getHeading())
                .setGlobalDeceleration()
                .build();
        path7Chain = follower.pathBuilder()
                .addPath(new BezierCurve(point6Pose, point7Control1, point7Control2, point7Pose))
                .setLinearHeadingInterpolation(point6Pose.getHeading(), point7Pose.getHeading())
                .setGlobalDeceleration()
                .build();
    }

    public Command combinedShootLogic(double targetVel) {
        return sequential(
                waitUntil(() -> Math.abs(shooter.getVelocity() - targetVel) < ShooterConfig.TPS_TOL),
                parallel(
                        instant(() -> feed.setPower(ShooterConfig.FEED_DEFAULT)),
                        instant(() -> blockServo.setPosition(0.38)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS)),
                        instant(() -> flowerServo.setPower(0.0))
                ),
                waitMs(3500),
                instant(() -> {
                    feed.setPower(0);
                    blockServo.setPosition(0.26);
                    shooter.setVelocity(0);
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPower(0);
                    flowerServo.setPower(0);
                    frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS);
                })
        );
    }

    public Command autoRoutine() {
        return sequential(
                instant(() -> shooter.setVelocity(shooter_Vel)),
                combinedShootLogic(shooter_Vel), //shoot preloaded
                parallel(
                        follow(follower, path1Chain, true).raceWith(waitMs(2000)), //head to flower for collection
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> flowerServo.setPower(1.0)),
                        instant(() -> shooter.setVelocity(800))
                ),
                parallel(
                        waitMs(2000),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> flowerServo.setPower(1.0)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS))
                ),
                instant(() -> {
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPower(0);
                    flowerServo.setPower(0);
                }),
                parallel(
                        follow(follower, path2Chain, true), //head to shoot collected
                        instant(() -> shooter.setVelocity(shooter_Vel_2)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS)),
                        instant(() -> flowerServo.setPower(0.0))
                ),
                combinedShootLogic(shooter_Vel_2), // shoot collected
                follow(follower, path3Chain, true), //weird movements
                follow(follower, path4Chain, true), //  more weird movements
                parallel(
                        follow(follower, path5Chain, true).raceWith(waitMs(2000)), // head to flower for collection
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> flowerServo.setPower(1.0))
                ),
                parallel(
                        waitMs(2000),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> flowerServo.setPower(1.0)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS))
                ),
                instant(() -> {
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPower(0);
                    flowerServo.setPower(0);
                }),
                parallel(
                        follow(follower, path6Chain, true),//head to shooter pose
                        instant(() -> shooter.setVelocity(shooter_Vel_2)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS)),
                        instant(() -> flowerServo.setPower(0.0))
                ),
                combinedShootLogic(shooter_Vel_2), //shoot collected
                follow(follower, path7Chain, true),// park
                instant(() -> {
                    feed.setPower(0);
                    blockServo.setPosition(0.26);
                    shooter.setVelocity(0);
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPower(0);
                    flowerServo.setPower(0);
                    frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS);
                })
        );
    }

    @Override
    public void runOpMode() {
        follower = Constants.createFollower(hardwareMap);
        intake = hardwareMap.get(DcMotor.class, HardwareConfig.INTAKE_MOTOR);
        shooter = (DcMotorEx) hardwareMap.get(DcMotor.class, HardwareConfig.SHOOTER_MOTOR);
        feed = hardwareMap.get(CRServo.class, HardwareConfig.FEED_SERVO);
        sideServo = hardwareMap.get(CRServo.class, HardwareConfig.SIDE_SERVO);
        intakeHelper = hardwareMap.get(CRServo.class, HardwareConfig.INTAKE_HELPER);
        flowerServo = hardwareMap.get(CRServo.class, HardwareConfig.FLOWER_SERVO);
        frontServo = hardwareMap.get(Servo.class, HardwareConfig.FRONT_SERVO);
        blockServo = hardwareMap.get(Servo.class, HardwareConfig.BLOCK_SERVO);
        rangeSensor = hardwareMap.get(DistanceSensor.class, HardwareConfig.RANGE_SENSOR);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(500, 3, 0, 4));

        blockServo.setPosition(0.26);
        frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS);
        intakeHelper.setPower(0.0);
        flowerServo.setPower(0.0);

        Scheduler.reset();
        buildPaths();
        follower.setStartingPose(startPose);

        telemetry.addLine("2F28P1 Ready.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", follower.getPose().getY());
            telemetry.addData("Heading", Math.toDegrees(follower.getPose().getHeading()));
            telemetry.update();
        }
    }
}
