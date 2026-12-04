package org.firstinspires.ftc.teamcode.NewTeleOp.Services;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.utils.TinyCsvLoggerFlex;
import com.pedropathing.geometry.Pose;
import java.util.function.Supplier;

/**
 * LoggingService - High-fidelity flight recorder.
 */
public class LoggingService {

    private static LoggingService instance = null;
    private TinyCsvLoggerFlex logger;
    private boolean enabled = true;

    public static LoggingService getInstance() {
        if (instance == null) {
            instance = new LoggingService();
        }
        return instance;
    }

        public void init(HardwareMap hardwareMap, Pose pose, LLResult result) {
        if (!enabled) return;

        RobotHardware robot = RobotHardware.getInstance();
        VisionService vision = VisionService.getInstance();
        ShooterService shooter = ShooterService.getInstance();

        Pose3D LLpose = result.getBotpose_MT2();


        logger = TinyCsvLoggerFlex.create(
                hardwareMap,
                "teleop_new",
            //    TinyCsvLoggerFlex.doubleCol("Limelight X", LLpose::x),
             //   TinyCsvLoggerFlex.doubleCol("Limelight Y", LLpose::y),
                TinyCsvLoggerFlex.doubleCol("Pose X", pose::getX),
                TinyCsvLoggerFlex.doubleCol("Pose Y", pose::getY)

        );
    }

    public void record() {
        if (enabled && logger != null) {
            logger.record("run");
        }
    }

    public void stop() {
        if (logger != null) {
            logger.close();
        }
    }
}
