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
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.NewTeleOp.Services.VisionService;
import org.firstinspires.ftc.teamcode.configs.HardwareConfig;
import org.firstinspires.ftc.teamcode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous(name = "Tip1BLUEP2", group = "Autonomous")
public class Tip1BlueP2 extends LinearOpMode {

    private Follower follower;
    private final Timer pathTimer = new Timer();
    private DcMotor intake;
    private DcMotorEx shooter;
    private CRServo feed;
    private CRServo sideServo;
    private Servo intakeHelper;
    private CRServo flowerServo;
    private Servo frontServo;
    private Servo blockServo;
    private DistanceSensor rangeSensor;
    private VisionService vision;

    private final double shooter_Vel = 1145.0;

    public static double startPoseX = 62.2006;
    public static double startPoseY = 133.218;
    public static double startPoseRotation = 270;

    public static double path1X = 58.9873;
    public static double path1Y = 106.9488;
    public static double path1Rotation = 89;

    public static double point2X = 44.5065;
    public static double point2Y = 120.0519;
    public static double point2Rotation = 90;

    public static double point3X = 50;
    public static double point3Y = 125.0;
    public static double point3Rotation = 90;

    public static double point4X = 33.5318;
    public static double point4Y = 125.346;
    public static double point4Rotation = 306;

    public static double parkPoseX = 15.884;
    public static double parkPoseY = 119.9909;
    public static double parkPoseRotation = 270;

    public static double emPath1X = 63;
    public static double emPath1Y = 35.0;
    public static double emPath1Rotation = 270;

    public static double emPath2X = 48.2768;
    public static double emPath2Y = 35.1998;
    public static double emPath2Rotation = 270;

    public static double emPath3X = 55.0;
    public static double emPath3Y = 10.0;
    public static double emPath3Rotation = 90;

    public static double emPath4X = 30.9509;
    public static double emPath4Y = 34.9163;
    public static double emPath4Rotation = 90;

    public static double emPath5X = 34.0063;
    public static double emPath5Y = 121.5004;
    public static double emPath5Rotation = 270;

    public static double emParkX = 14.6747;
    public static double emParkY = 119;
    public static double emParkRotation = 270;

    private boolean isEmAutoRoutine = false;

    private final Pose startPose = new Pose(startPoseX, startPoseY, Math.toRadians(startPoseRotation));
    private final Pose path1Pose = new Pose(path1X, path1Y, Math.toRadians(path1Rotation));
    private final Pose point2Pose = new Pose(point2X, point2Y, Math.toRadians(point2Rotation));
    private final Pose point3Pose = new Pose(point3X, point3Y, Math.toRadians(point3Rotation));
    private final Pose point4Pose = new Pose(point4X, point4Y, Math.toRadians(point4Rotation));
    private final Pose parkPose = new Pose(parkPoseX, parkPoseY, Math.toRadians(parkPoseRotation));

    private final Pose emP1 = new Pose(emPath1X, emPath1Y, Math.toRadians(emPath1Rotation));
    private final Pose emP2 = new Pose(emPath2X, emPath2Y, Math.toRadians(emPath2Rotation));
    private final Pose emP3 = new Pose(emPath3X, emPath3Y, Math.toRadians(emPath3Rotation));
    private final Pose emP4 = new Pose(emPath4X, emPath4Y, Math.toRadians(emPath4Rotation));
    private final Pose emP5 = new Pose(emPath5X, emPath5Y, Math.toRadians(emPath5Rotation));
    private final Pose emP6 = new Pose(emParkX, emParkY, Math.toRadians(emParkRotation));

    private PathChain path1Chain, path2Chain, path3Chain, path4Chain, path5Chain, emPath1Chain, emPath2Chain, emPath3Chain, emPath4Chain, emPath5Chain, emParkChain;

    public void buildPaths() {
        path1Chain = follower.pathBuilder()
                .addPath(new BezierLine(startPose, path1Pose))
                .setLinearHeadingInterpolation(startPose.getHeading(), path1Pose.getHeading())
                .setGlobalDeceleration()
                .build();

        path2Chain = follower.pathBuilder()
                .addPath(new BezierLine(path1Pose, point2Pose))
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
                .addPath(new BezierLine(point4Pose, parkPose))
                .setLinearHeadingInterpolation(point4Pose.getHeading(), parkPose.getHeading())
                .setGlobalDeceleration()
                .build();

        emPath1Chain = follower.pathBuilder()
                .addPath(new BezierLine(startPose, emP1))
                .setLinearHeadingInterpolation(startPose.getHeading(), emP1.getHeading())
                .setGlobalDeceleration()
                .build();

        emPath2Chain = follower.pathBuilder()
                .addPath(new BezierLine(emP1, emP2))
                .setLinearHeadingInterpolation(emP1.getHeading(), emP2.getHeading())
                .setGlobalDeceleration()
                .build();

        emPath3Chain = follower.pathBuilder()
                .addPath(new BezierLine(emP2, emP3))
                .setLinearHeadingInterpolation(emP2.getHeading(), emP3.getHeading())
                .setGlobalDeceleration()
                .build();

        emPath4Chain = follower.pathBuilder()
                .addPath(new BezierLine(emP3, emP4))
                .setLinearHeadingInterpolation(emP3.getHeading(), emP4.getHeading())
                .setGlobalDeceleration()
                .build();

        emPath5Chain = follower.pathBuilder()
                .addPath(new BezierLine(emP4, emP5))
                .setLinearHeadingInterpolation(emP4.getHeading(), emP5.getHeading())
                .setGlobalDeceleration()
                .build();

        emParkChain = follower.pathBuilder()
                .addPath(new BezierLine(emP5, emP6))
                .setLinearHeadingInterpolation(emP5.getHeading(), emP6.getHeading())
                .setGlobalDeceleration()
                .build();
    }

    public Command combinedShootLogic(double feedPower) {
        return sequential(
                waitUntil(() -> Math.abs(shooter.getVelocity() - shooter_Vel) < ShooterConfig.TPS_TOL),
                parallel(
                        instant(() -> feed.setPower(feedPower)),
                        instant(() -> blockServo.setPosition(0.38)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_UP_POS)),
                        instant(() -> flowerServo.setPower(0.0))
                ),
                waitMs(4000),
                instant(() -> {
                    feed.setPower(0);
                    blockServo.setPosition(0.26);
                    shooter.setVelocity(0);
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS);
                    flowerServo.setPower(0);
                    frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS);
                })
        );
    }

    public Command combinedShootLogic() {
        return combinedShootLogic(ShooterConfig.FEED_DEFAULT);
    }

    public Command autoRoutine() {
        return sequential(
                parallel(
                        waitUntil(() -> vision.isCurrentlySeeing()),
                        instant(() -> shooter.setVelocity(shooter_Vel)),
                        instant(() -> blockServo.setPosition(0.26))
                ),
                combinedShootLogic(), // first shoot (uses FEED_DEFAULT)
                follow(follower, path1Chain, true),
                parallel(
                        follow(follower, path2Chain, true),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)),
                        instant(() -> flowerServo.setPower(-1.0))
                ),
                parallel(
                        follow(follower, path3Chain, true).raceWith(waitMs(1000)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)),
                        instant(() -> flowerServo.setPower(-1.0))
                ),
                parallel(
                        waitMs(1000),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)),
                        instant(() -> flowerServo.setPower(-1.0)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS))
                ),
                instant(() -> {
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS);
                    flowerServo.setPower(0);
                }),
                parallel(
                        follow(follower, path4Chain, true),
                        instant(() -> shooter.setVelocity(shooter_Vel)),
                        instant(() -> blockServo.setPosition(0.26)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS))
                ),
                combinedShootLogic(-0.9), // second shoot on normal path (uses -.9)
                parallel(
                        follow(follower, path5Chain, true),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS))
                ),
                instant(() -> {
                    feed.setPower(0);
                    blockServo.setPosition(0.26);
                    shooter.setVelocity(0);
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS);
                    flowerServo.setPower(0);
                    frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS);
                })
        );
    }

    public Command emAutoRoutine() {
        isEmAutoRoutine = true;
        return sequential(
                parallel(
                        waitUntil(() -> !vision.isCurrentlySeeing()),
                        instant(() -> shooter.setVelocity(shooter_Vel)),
                        instant(() -> blockServo.setPosition(0.26))
                ),
                follow(follower, emPath1Chain, true),
                follow(follower, emPath2Chain, true),
                parallel(
                        follow(follower, emPath3Chain, true),
                        instant(() -> shooter.setVelocity(shooter_Vel)),
                        instant(() -> blockServo.setPosition(0.26))
                ),
                combinedShootLogic(-0.9),
                follow(follower, emPath4Chain, true),
                follow(follower, emPath5Chain, true),
                follow(follower, emParkChain, true),
                instant(() -> {
                    feed.setPower(0);
                    blockServo.setPosition(0.26);
                    shooter.setVelocity(0);
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS);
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
        intakeHelper = hardwareMap.get(Servo.class, HardwareConfig.INTAKE_HELPER);
        flowerServo = hardwareMap.get(CRServo.class, HardwareConfig.FLOWER_SERVO);
        frontServo = hardwareMap.get(Servo.class, HardwareConfig.FRONT_SERVO);
        blockServo = hardwareMap.get(Servo.class, HardwareConfig.BLOCK_SERVO);
        rangeSensor = hardwareMap.get(DistanceSensor.class, HardwareConfig.RANGE_SENSOR);

        vision = VisionService.getInstance();
        vision.init(hardwareMap);
        vision.reset();
        vision.setPipelineIndex(2);
        vision.setVisionEnabled(true);
        vision.setGoalTagIds(38, 39, 40, 41);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(500, 3, 0, 4));

        blockServo.setPosition(0.26);
        frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS);
        intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS);
        flowerServo.setPower(0.0);

        Scheduler.reset();
        buildPaths();
        follower.setStartingPose(startPose);

        telemetry.addLine("Tip1RedP2 Ready.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        pathTimer.resetTimer();
        while (opModeIsActive() && pathTimer.getElapsedTimeSeconds() < 15.0) {
            follower.update();
            vision.update();

            if (vision.isCurrentlySeeing()) {
                break;
            }

            telemetry.addData("Waiting for Tag", "%.2f / 15.0s", pathTimer.getElapsedTimeSeconds());
            telemetry.addData("Limelight Seeing", vision.isCurrentlySeeing());
            telemetry.update();
        }

        if (vision.isCurrentlySeeing()) {
            schedule(autoRoutine());
        } else {
            schedule(emAutoRoutine());
        }

        while (opModeIsActive()) {
            follower.update();
            vision.update();
            Scheduler.execute();

            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", follower.getPose().getY());
            telemetry.addData("Heading", Math.toDegrees(follower.getPose().getHeading()));
            telemetry.addData("Limelight Seeing Tag (30-33)", vision.isCurrentlySeeing());
            telemetry.addData("Tag ID", vision.getCurrentTagId());
            telemetry.addData("Distance", vision.getDistance());
            telemetry.addData("Time", pathTimer.getElapsedTimeSeconds());
            telemetry.addData("isEmAutoRoutine", isEmAutoRoutine);
            telemetry.update();
        }
    }
}
