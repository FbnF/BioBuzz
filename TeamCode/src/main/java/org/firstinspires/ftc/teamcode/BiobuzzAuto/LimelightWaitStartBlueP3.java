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



    public static double point1Control1X = 54.8604;
    public static double point1Control1Y = 117.7612;
    public static double point1Control1Rotation = 0;

    public static double parkPoseX = 11.884;

    public static double parkPoseY = 119.9909;

    public static double parkPoseRotation = 290;

  // EM backup poses
    public static double emShootX = 57.9827;
    public static double emShootY = 35;

    public static double emRotateX = 61;
    public static double emRotateY = 10;
    public static double emShootRotation = 90;

    public static double emPath1ControlX1 = 20.9703;
    public static double emPath1ControlY1 = 105.6004;


    public static double emPath1ControlX2 = 16.1367;
    public static double emPath1ControlY2 = 46.0326;


    public static double emPath2ControlX1 = 25.5532;
    public static double emPath2ControlY1 = 42.9631;

    public static double emPath2X = 62.2006;
    public static double emPath2Y = 100;

    public static double emParkX = 16;
    public static double emParkY = 118.9068;
    public static double emPath2Rotation = 0;

    private boolean isEmAutoRoutine = false;





    private final Pose startPose = new Pose(startPoseX, startPoseY, Math.toRadians(startPoseRotation));
    private final Pose point1Control1 = new Pose(point1Control1X, point1Control1Y, Math.toRadians(point1Control1Rotation));

    private final Pose parkPose = new Pose(parkPoseX, parkPoseY, Math.toRadians(parkPoseRotation));

    private final Pose emPath1 = new Pose(startPoseX, emShootY, Math.toRadians(270));

    private final Pose emRotate = new Pose(emRotateX, emRotateY, Math.toRadians(emShootRotation));
    private final Pose emPath2 = new Pose(emPath2X, emPath2Y, Math.toRadians(90));
    private final Pose emPark = new Pose(emParkX, emParkY, 0);


    private PathChain path1Chain, emPath1Chain, emRotationChain, emPath2Chain,emParkChain;

    public void buildPaths() {
        path1Chain = follower.pathBuilder()
                .addPath(new BezierCurve(startPose, point1Control1, parkPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), parkPose.getHeading())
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
                    follow(follower, path1Chain, true),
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
                            instant(() -> blockServo.setPosition(0.26))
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

        telemetry.addLine("LimelightWaitStartBlueP3 Ready.");
        telemetry.update();


        waitForStart();

        if (isStopRequested()) return;

        pathTimer.resetTimer();
        while (opModeIsActive() && pathTimer.getElapsedTimeSeconds() < 15.0) {
            follower.update();
            vision.update();

            // If the Limelight spots a tag within the 15 seconds, run primary auto immediately!
            if (vision.isCurrentlySeeing()) {
                break;
            }

            telemetry.addData("Waiting for Tag", "%.2f / 15.0s", pathTimer.getElapsedTimeSeconds());
            telemetry.addData("Limelight Seeing", vision.isCurrentlySeeing());
            telemetry.update();
        }

        // Now schedule the correct routine based on whether we saw a tag or timed out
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
