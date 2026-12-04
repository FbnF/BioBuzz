package org.firstinspires.ftc.teamcode.NewTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@TeleOp(name = "EKF Unified OpMode")
public class EKalmanTuneClassAi extends LinearOpMode {

    @Override
    public void runOpMode() {
        // 1. Initialize starting position from distance sensors and manual yaw angle
        double initialX = 12.0;       // Read from distance sensors
        double initialY = 24.0;       // Read from distance sensors
        double initialTheta = 0.0;    // Manual input / driver station config

     //   RobotEKF ekf = new RobotEKF(initialX, initialY, initialTheta);

        waitForStart();

        while (opModeIsActive()) {
            // 2. Gather inputs for the current 20ms window
            double deltaDist = 0.4;    // Displacement from goBILDA Pinpoint odometry since last loop
            double deltaTheta = 0.005; // Heading change from BHI260AP IMU since last loop

            // Check if AprilTag is seen by your camera pipeline in this frame
            boolean tagDetected = false;
            double tagX = 0.0;
            double tagY = 0.0;
            double tagHeading = 0.0;

            // If your vision pipeline detects a tag, populate these:
            // tagDetected = true;
            // tagX = visionProcessor.getDetectedTagX();
            // tagY = visionProcessor.getDetectedTagY();
            // tagHeading = visionProcessor.getDetectedTagHeading();

            // 3. Call the reusable EKF function
           /// double[] fusedPose = ekf.update(deltaDist, deltaTheta, tagDetected, tagX, tagY, tagHeading);

         /*   double currentX = fusedPose[0];
            double currentY = fusedPose[1];
            double currentTheta = fusedPose[2];

            // Display results
            telemetry.addData("Fused X", currentX);
            telemetry.addData("Fused Y", currentY);
            telemetry.addData("Fused Theta (deg)", Math.toDegrees(currentTheta));
            telemetry.update();
*/
          //  sleep(20); // Maintain a stable 20 ms loop rate
        }
    }
}