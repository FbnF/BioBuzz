# Walkthrough - Create IndividualSystemsTest OpMode

Created **`IndividualSystemsTest.java`** (`IndividualSystemsTest`) under package `org.firstinspires.ftc.teamcode.NewTeleOp` to verify all hardware components individually after a Control Hub replacement.

## Changes

### NewTeleOp

#### [IndividualSystemsTest.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/IndividualSystemsTest.java)
- Configured Driver Station name **`"IndividualSystemsTest"`** (`@TeleOp(name = "IndividualSystemsTest", group = "Diagnostics")`).
- **Gamepad 1 Controls:**
  - Left/Right Sticks: Drivetrain test.
  - **A / B:** Run `intakeMotor` forward / reverse.
  - **X / Y:** Run `intakeHelper` forward / reverse.
  - **Left / Right Bumper:** Run `sideServo` forward / reverse.
- **Gamepad 2 Controls:**
  - **A Button (Toggle):** Move `frontServo` between init (`0.06`) and flower (`0.60`) positions.
  - **B / X:** Run `flowerServo` forward / reverse.
  - **Y Button:** Run `feedServo` forward.
  - **Left Trigger (>0.5):** Open `blockServo` (`0.38`), else closed (`0.26`).
  - **Right Trigger (>0.5):** Run `launchMotor` at test velocity (`1145.0` TPS).
- **Telemetry:** Real-time feedback for all motors, servos, and distance sensors.
- **Style:** Zero comments.

## Verification Results

### Automated Builds
- Executed `assembleDebug` successfully (`BUILD SUCCESSFUL`). Compiles cleanly without errors.
