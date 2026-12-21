package org.firstinspires.ftc.teamcode.NewTeleOp.Services;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.configs.HardwareConfig;
import org.firstinspires.ftc.teamcode.configs.ShooterConfig;

// Robot hardware map
public class RobotHardware {

    public DcMotorEx intakeMotor;
    public DcMotorEx launchMotor;
    public CRServo feedServo;
    public CRServo sideServo;
    public Servo intakeHelper;
    public CRServo flowerServo;
    public Servo frontServo;
    public DistanceSensor rangeSensor;
    public VoltageSensor battery;
    public Servo puckLight;
    public Servo blockServo;

    private static RobotHardware instance = null;

    public static RobotHardware getInstance() {
        if (instance == null) instance = new RobotHardware();
        return instance;
    }

    public void init(HardwareMap hardwareMap) {
        // Map hardware using config names
        intakeMotor = hardwareMap.get(DcMotorEx.class, HardwareConfig.INTAKE_MOTOR);
        launchMotor = hardwareMap.get(DcMotorEx.class, HardwareConfig.SHOOTER_MOTOR);
        feedServo = hardwareMap.get(CRServo.class, HardwareConfig.FEED_SERVO);
        sideServo = hardwareMap.get(CRServo.class, HardwareConfig.SIDE_SERVO);
        intakeHelper = hardwareMap.get(Servo.class, HardwareConfig.INTAKE_HELPER);
        flowerServo = hardwareMap.get(CRServo.class, HardwareConfig.FLOWER_SERVO);
        frontServo = hardwareMap.get(Servo.class, HardwareConfig.FRONT_SERVO);
        rangeSensor = hardwareMap.get(DistanceSensor.class, HardwareConfig.RANGE_SENSOR);
        puckLight = hardwareMap.get(Servo.class, "PuckLight");
        blockServo = hardwareMap.get(Servo.class, HardwareConfig.BLOCK_SERVO);
        battery = hardwareMap.voltageSensor.iterator().next();

        // Motor behavior
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launchMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(500, 3, 0, 4));
        // Reset
        intakeMotor.setPower(0.0);
        launchMotor.setPower(0.0);
        feedServo.setPower(0.0);
        sideServo.setPower(0.0);
        intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS);
        flowerServo.setPower(0.0);
        frontServo.setPosition(ShooterConfig.FRONT_SERVO_INIT_POS);
        puckLight.setPosition(0.0);
        blockServo.setPosition(0.26);

        // Bulk caching: without this, every getVelocity()/getDistance()/etc. call in the
        // TeleOp loop is a separate blocking I2C transaction to the hub, which slows the
        // loop down and causes noticeable input lag. AUTO mode caches hub reads and clears
        // the cache automatically the next time hardware is read, so no explicit per-loop
        // call is required.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }
}
