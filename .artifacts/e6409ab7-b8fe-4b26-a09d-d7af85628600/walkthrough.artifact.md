# Walkthrough - Convert intakeHelper to Positional Servo & Reverse flowerServo

Converted `intakeHelper` from a continuous rotation servo (`CRServo`) to a positional servo (`Servo`) and reversed `flowerServo` direction.

## Changes

### configs & Services
- **[ShooterConfig.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/configs/ShooterConfig.java):** Added positional constants `INTAKE_HELPER_INIT_POS = 0.5` and `INTAKE_HELPER_INTAKE_POS = 0.6`.
- **[RobotHardware.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/Services/RobotHardware.java):** Converted `intakeHelper` to `Servo`, mapped via `Servo.class`, and initialized to `0.5`.

### TeleOp, Diagnostics & Auto
- **TeleOp (`TeleOpMainBlue`, `TeleOpMainRed`, `SystemsTest`, `IndividualSystemsTest`):**
  - Updated `intakeHelper` to use `setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)` (`0.6`) when active and `INIT_POS` (`0.5`) when idle.
  - Reversed `flowerServo` direction (`flowerServo.setPower(-1.0)`) when intaking with frontServo down.
- **Autonomous OpModes (`ShootStart28P1`, `Tip1BlueP2`, `Tip1RedP2`, `Tip1P1`, `Tip2P1`, `Tip1FlowerP1`, `initiService`):**
  - Updated all `intakeHelper` commands to use positional `setPosition(...)`.

## Verification Results

### Automated Builds
- Executed `assembleDebug` successfully (`BUILD SUCCESSFUL`). Compiles cleanly without errors.
