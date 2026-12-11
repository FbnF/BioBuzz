# Implementation Plan - Create IndividualSystemsTest OpMode for Control Hub Verification

Create a comprehensive diagnostic TeleOp OpMode (`IndividualSystemsTest.java`) under package `org.firstinspires.ftc.teamcode.NewTeleOp` to test every moving component and actuator on the robot individually and separately across both controllers following a Control Hub replacement.

## User Review Required

> [!IMPORTANT]
> - **OpMode Name:** `IndividualSystemsTest` (`@TeleOp(name = "IndividualSystemsTest", group = "Diagnostics")`).
> - **Individual Component Mapping:**
>   - **Gamepad 1:** Drivetrain (Sticks), Intake Motor (`intakeMotor`), Intake Helper (`intakeHelper`), Side Transfer Servo (`sideServo`).
>   - **Gamepad 2:** Shooter Motor (`launchMotor`), Feed Servo (`feedServo`), Block Servo (`blockServo`), Flower Torque Servo (`frontServo` up/down), Flower Intake Servo (`flowerServo`).
> - **Code Style:** Clean FTC Java implementation with zero comments.

## Proposed Changes

### NewTeleOp

#### [NEW] [IndividualSystemsTest.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/IndividualSystemsTest.java)
- Implement `IndividualSystemsTest` providing isolated manual buttons for every motor and servo on the robot, plus telemetry diagnostics.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
