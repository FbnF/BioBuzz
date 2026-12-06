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
@Autonomous(name = "Tip1BlueP2", group = "Autonomous")
public class LimelightWaitStartBlueP3 extends LinearOpMode {

    private Follower follower;
    private final Timer pathTimer = new Timer();
    private DcMotor intake;
    private DcMotorEx shooter;
    private CRServo feed;
    private CRServo sideServo;
    private CRServo intakeHelper;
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
    public static double path1Rotation = 190;

    public static double point2X = 40.5065;
    public static double point2Y = 129.0519;
    public static double point2Rotation = 73;

    public static double point3X = 43.2;
    public static double point3Y = 128.0;
    public static double point3Rotation = 73;

    public static double point4X = 33.5318;
    public static double point4Y = 125.346;
    public static double point4Rotation = 304;

    public static double parkPoseX = 16.884;
    public static double parkPoseY = 119.9909;
    public static double parkPoseRotation = 270;

    public static double emShootX = 57.9827;
    public static double emShootY = 35;

    public static double emRotateX = 58;
    public static double emRotateY = 10;
    public static double emShootRotation = 90;

    public static double emPath2X = 62.2006;
    public static double emPath2Y = 100;

    public static double emParkX = 14;
    public static double emParkY = 118.9068;
    public static double emPath2Rotation = 0;

    private boolean isEmAutoRoutine = false;





    private final Pose startPose = new Pose(startPoseX, startPoseY, Math.toRadians(startPoseRotation));
    private final Pose path1Pose = new Pose(path1X, path1Y, Math.toRadians(path1Rotation));
    private final Pose point2Pose = new Pose(point2X, point2Y, Math.toRadians(point2Rotation));
    private final Pose point3Pose = new Pose(point3X, point3Y, Math.toRadians(point3Rotation));
    private final Pose point4Pose = new Pose(point4X, point4Y, Math.toRadians(point4Rotation));
    private final Pose parkPose = new Pose(parkPoseX, parkPoseY, Math.toRadians(parkPoseRotation));

    private final Pose emPath1 = new Pose(startPoseX, emShootY, Math.toRadians(270));

    private final Pose emRotate = new Pose(emRotateX, emRotateY, Math.toRadians(emShootRotation));
    private final Pose emPath2 = new Pose(emPath2X, emPath2Y, Math.toRadians(90));
    private final Pose emPark = new Pose(emParkX, emParkY, 0);

    private PathChain path1Chain, path2Chain, path3Chain, path4Chain, path5Chain, emPath1Chain, emRotationChain, emPath2Chain, emParkChain;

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
                .addPath(new BezierLine(startPose, emPath1))
                .setLinearHeadingInterpolation(startPose.getHeading(), emPath1.getHeading())
                .setGlobalDeceleration()
                .build();

        emRotationChain = follower.pathBuilder()
                .addPath(new BezierLine(emPath1, emRotate))
                .setLinearHeadingInterpolation(emPath1.getHeading(), emRotate.getHeading())
                .setGlobalDeceleration()
                .build();

        emPath2Chain = follower.pathBuilder()
                .addPath(new BezierLine(emRotate, emPath2))
                .setLinearHeadingInterpolation(emRotate.getHeading(), emPath2.getHeading())
                .setGlobalDeceleration()
                .build();

        emParkChain = follower.pathBuilder()
                .addPath(new BezierLine(emPath2, emPark))
                .setLinearHeadingInterpolation(emPath2.getHeading(), emPark.getHeading())
                .setGlobalDeceleration()
                .build();
    }

    public Command combinedShootLogic() {
        return sequential(
                waitUntil(() -> Math.abs(shooter.getVelocity() - shooter_Vel) < ShooterConfig.TPS_TOL),
                parallel(
                        instant(() -> feed.setPower(ShooterConfig.FEED_DEFAULT)),
                        instant(() -> blockServo.setPosition(0.38)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS)),
                        instant(() -> flowerServo.setPower(1.0))
                ),
                waitMs(4000),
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
                parallel(
                        waitUntil(() -> vision.isCurrentlySeeing()),
                        instant(() -> shooter.setVelocity(shooter_Vel)),
                        instant(() -> blockServo.setPosition(0.26))
                ),
                combinedShootLogic(),
                parallel(
                        follow(follower, path1Chain, true),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> flowerServo.setPower(1.0))
                ),
                parallel(
                        follow(follower, path2Chain, true),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPower(ShooterConfig.INTAKE_HELPER_INTAKE_POWER)),
                        instant(() -> flowerServo.setPower(1.0))
                ),
                parallel(
                        follow(follower, path3Chain, true).raceWith(waitMs(2000)),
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
                        follow(follower, path4Chain, true),
                        instant(() -> shooter.setVelocity(shooter_Vel)),
                        instant(() -> blockServo.setPosition(0.26))
                ),
                combinedShootLogic(),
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
                    intakeHelper.setPower(0);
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
                        instant(() -> blockServo.setPosition(0.26)),
                        instant(() -> intake.setPower(.9))
                ),
                follow(follower, emPath1Chain),
                follow(follower, emRotationChain, true),
                combinedShootLogic(),
                instant(() -> {
                    feed.setPower(0);
                    blockServo.setPosition(0.26);
                    shooter.setVelocity(0);
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPower(0);
                    flowerServo.setPower(0);
                    frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS);
                }),
                follow(follower, emPath2Chain, true),
                follow(follower, emParkChain, true)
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

        vision = VisionService.getInstance();
        vision.init(hardwareMap);
        vision.reset();
        vision.setVisionEnabled(true);
        vision.setGoalTagIds(38, 39, 40, 41);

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

        telemetry.addLine("Tip1BlueP2 Ready.");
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
            telemetry.addData("Limelight Seeing Tag (38-41)", vision.isCurrentlySeeing());
            telemetry.addData("Tag ID", vision.getCurrentTagId());
            telemetry.addData("Distance", vision.getDistance());
            telemetry.addData("Time", pathTimer.getElapsedTimeSeconds());
            telemetry.addData("isEmAutoRoutine", isEmAutoRoutine);
            telemetry.update();
        }
    }
}
