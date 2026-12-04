package org.firstinspires.ftc.teamcode.NewTeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.NewTeleOp.Services.EKalmanAI;
import org.firstinspires.ftc.teamcode.NewTeleOp.Services.LocalizationService;
import org.firstinspires.ftc.teamcode.NewTeleOp.Services.VisionService;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.NewTeleOp.Services.LoggingService;


@TeleOp(name = "RedTeleop")
public class RedTeleop extends OpMode {

    private Follower follower;
    private DcMotorEx turretMotor;
    private final VisionService vision = VisionService.getInstance();

    private int deltaT;

    private final double initialX = 80;
    private final double initialY = 9;
    private final double initialTheta = 0.0;

    private double deltaDist = 0.4;
    private double deltaTheta = 0.005;

    private boolean tagDetected = false;
    private double tagX = 0.0;
    private double tagY = 0.0;
    private double tagHeading = 0.0;

    private double prevX = initialX;
    private double prevY = initialY;
    private double prevTheta = initialTheta;

    private final EKalmanAI ekf = new EKalmanAI(initialX, initialY, initialTheta);
    private final LoggingService loggingService = new LoggingService();


    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        vision.init(hardwareMap); // Limelight pipeline 2 (MegaTag2)

        follower.setStartingPose(new Pose(initialX, initialY, initialTheta));
        follower.startTeleopDrive(true);
      //  turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");
      ///  loggingService.init(hardwareMap, follower.getPose());


    }

    @Override
    public void loop() {
        follower.update();

        double axial = -gamepad1.left_stick_y;
        double lateral = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        follower.setTeleOpDrive(axial, lateral, turn, true);

        // Limelight MegaTag2 pose -> EKF measurement
        vision.update();
        Limelight3A limelight = vision.returnLimelight(hardwareMap);
        limelight.updateRobotOrientation(Math.toDegrees(follower.getPose().getHeading()) + 90.0);

        LLResult result = limelight.getLatestResult();
        Pose3D llRawPose = (result != null && result.isValid()) ? result.getBotpose() : null;
        if (llRawPose != null) {
            Pose llRefinedPose = LocalizationService.MT2ToPedro(llRawPose);
            tagX = llRefinedPose.getX();
            tagY = llRefinedPose.getY();
            if(tagX <= 0){
                tagX = 0;
            } else if(tagX >= 144){
                tagX = 144;
            }
            if(tagY <= 0){
                tagY = 0;
            } else if (tagY >= 144) {
                tagY = 144;
            }

            tagHeading = llRefinedPose.getHeading();
            tagDetected = true;
        } else {
            tagDetected = false;
        }

        Pose pose = follower.getPose();
        double dx = pose.getX() - prevX;
        double dy = pose.getY() - prevY;

        double currentTheta = pose.getHeading();
        deltaTheta = currentTheta - prevTheta;
        while (deltaTheta > Math.PI) deltaTheta -= 2.0 * Math.PI;
        while (deltaTheta < -Math.PI) deltaTheta += 2.0 * Math.PI;

        double avgTheta = prevTheta + (deltaTheta / 2.0);
        deltaDist = dx * Math.cos(avgTheta) + dy * Math.sin(avgTheta);

        prevX = pose.getX();
        prevY = pose.getY();
        prevTheta = currentTheta;

        double[] fusedPose = ekf.update(deltaDist, deltaTheta, tagDetected, tagX, tagY, tagHeading);

        deltaT++;



        telemetry.addData("Elapsed Time in Ms", deltaT * 20);
        telemetry.addData("Tag Detected", tagDetected);
        telemetry.addData("Kalman X", fusedPose[0]);
        telemetry.addData("Kalman Y", fusedPose[1]);
        telemetry.addData("Kalman theta", fusedPose[2]);
        telemetry.update();
    }
}
