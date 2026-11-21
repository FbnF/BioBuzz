package org.firstinspires.ftc.teamcode.NewTeleOp.Services;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

public class LocalizationService {

    public static Pose superPose(Limelight3A limelight3A, Follower follower, double alpha) {
        if (limelight3A == null || follower == null) {
            return follower != null ? follower.getPose() : new Pose(0, 0, 0);
        }

        Pose currentPose = follower.getPose();
        double currentX = currentPose.getX();
        double currentY = currentPose.getY();
        double currentHeading = currentPose.getHeading(); // Radians in Pedro coordinates

        double ftcYawDegrees = Math.toDegrees(currentHeading) + 90.0;
        limelight3A.updateRobotOrientation(ftcYawDegrees);

        LLResult result = limelight3A.getLatestResult();
        if (result != null && result.isValid() && !result.getFiducialResults().isEmpty()) {
            Pose3D botpose = result.getBotpose_MT2();
          //  Pose3D botpose = result.getBotpose();

            if (botpose != null) {
                Position rawMeters = botpose.getPosition();

                if (Math.abs(rawMeters.x) > 1e-4 || Math.abs(rawMeters.y) > 1e-4) {
                    Pose visionPose = MT2ToPedro(botpose);

                 //   currentX = currentX * (1-alpha) + visionPose.getX()*alpha;
                  //  currentY = currentY * (1-alpha) + visionPose.getY()*alpha;
                    currentX = visionPose.getX();
                    currentY  = visionPose.getY();
                }
            } else{
                Pose finalPose = new Pose(currentX, currentY, currentHeading);
                follower.setPose(finalPose);
                return finalPose;
            }
        }

        Pose finalPose = new Pose(currentX, currentY, currentHeading);
        follower.setPose(finalPose);
        return finalPose;
    }

    private static Pose MT2ToPedro(Pose3D megaTag2) {

        Position posInches = megaTag2.getPosition().toUnit(DistanceUnit.INCH);

        double pX = posInches.y + 72.0;
        double pY = 72.0 - posInches.x;

        double ftcYawDeg = megaTag2.getOrientation().getYaw(AngleUnit.DEGREES);
        double pH = angleWrap(Math.toRadians(ftcYawDeg - 90.0));
      //  double pH = angleWrap(ftcYawDeg - 90.0);

        return new Pose(pX, pY, pH);
    }

    private static double angleWrap(double radians) {
        while (radians > Math.PI) {
            radians -= 2.0 * Math.PI;
        }
        while (radians <= -Math.PI) {
            radians += 2.0 * Math.PI;
        }
        return radians;
    }
}