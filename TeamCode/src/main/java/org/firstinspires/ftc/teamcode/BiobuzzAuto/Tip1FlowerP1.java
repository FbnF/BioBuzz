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

import org.firstinspires.ftc.teamcode.configs.HardwareConfig;
import org.firstinspires.ftc.teamcode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous(name = "Tip1FlowerP1", group = "Autonomous")
public class Tip1FlowerP1 extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private DcMotorEx shooter;
    private CRServo feed;
    private CRServo sideServo;
    private Servo intakeHelper;
    private CRServo flowerServo;
    private Servo frontServo;
    private Servo blockServo;
    private DistanceSensor rangeSensor;

    private final double shooter_Vel = 1145.0;
    private final double shooter_Vel_2 = 1155.0;

    public static double startX = 54.8604;
    public static double startY = 8.6331;
    public static double startRotation = 90;

    public static double path0X = 20.0;
    public static double path1X = 14;
    public static double path1Y = 50;
    public static double path1Rotation = 180;

    public static double point2X = 16;
    public static double point2Y = 100;
    public static double point2Rotation = 290;

    private final Pose startPose = new Pose(startX, startY, Math.toRadians(startRotation));
    private final Pose path0Pose = new Pose(path0X, path1Y, Math.toRadians(path1Rotation));
    private final Pose path1Pose = new Pose(path1X, path1Y, Math.toRadians(path1Rotation));
    private final Pose point2Pose = new Pose(point2X, point2Y, Math.toRadians(point2Rotation));

    private PathChain path0Chain, path1Chain, path2Chain;

    public void buildPaths() {
        path0Chain = follower.pathBuilder()
                .addPath(new BezierLine(startPose, path0Pose))
                .setLinearHeadingInterpolation(startPose.getHeading(), path0Pose.getHeading())
                .setGlobalDeceleration()
                .build();

        path1Chain = follower.pathBuilder()
                .addPath(new BezierLine(path0Pose, path1Pose))
                .setLinearHeadingInterpolation(path0Pose.getHeading(), path1Pose.getHeading())
                .setGlobalDeceleration()
                .build();

        path2Chain = follower.pathBuilder()
                .addPath(new BezierLine(path1Pose, point2Pose))
                .setLinearHeadingInterpolation(path1Pose.getHeading(), point2Pose.getHeading())
                .setGlobalDeceleration()
                .build();
    }

    public Command flowerOscillateWait(long durationMs) {
        Timer timer = new Timer();
        return Command.build()
                .setStart(() -> {
                    timer.resetTimer();
                    frontServo.setPosition(0.29);
                })
                .setExecute(() -> {
                    double elapsed = timer.getElapsedTimeSeconds();
                    double cycle = (elapsed * 6.0) % 2.0;
                    double pos = (cycle < 1.0) ? 0.29 : 0.24;
                    frontServo.setPosition(pos);
                })
                .setDone(() -> timer.getElapsedTimeSeconds() >= (durationMs / 1000.0))
                .setEnd(endCondition -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS));
    }

    public Command combinedShootLogic(double targetVel) {
        return sequential(
                waitUntil(() -> Math.abs(shooter.getVelocity() - targetVel) < ShooterConfig.TPS_TOL),
                parallel(
                        instant(() -> feed.setPower(ShooterConfig.FEED_DEFAULT)),
                        instant(() -> blockServo.setPosition(0.38)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_UP_POS)),
                        instant(() -> flowerServo.setPower(0.0))
                ),
                waitMs(3500),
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

    public Command autoRoutine() {
        return sequential(
                instant(() -> shooter.setVelocity(shooter_Vel)),
                combinedShootLogic(shooter_Vel),
                parallel(
                        follow(follower, path0Chain, true),
                        instant(() -> frontServo.setPosition(ShooterConfig.FRONT_SERVO_FLOWER_POS)),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)),
                        instant(() -> flowerServo.setPower(-1.0))
                ),
                follow(follower, path1Chain, true).raceWith(waitMs(2000)),
                parallel(
                        flowerOscillateWait(1000),
                        instant(() -> intake.setPower(ShooterConfig.INTAKE_POWER)),
                        instant(() -> sideServo.setPower(1.0)),
                        instant(() -> intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)),
                        instant(() -> flowerServo.setPower(-1.0)),
                        instant(() -> shooter.setVelocity(800))
                ),
                instant(() -> {
                    intake.setPower(0);
                    sideServo.setPower(0);
                    intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS);
                    flowerServo.setPower(0);
                }),
                follow(follower, path2Chain, true),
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

        telemetry.addLine("Tip1FlowerP1 Ready.");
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
