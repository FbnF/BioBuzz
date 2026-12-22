# Walkthrough - Add Wall Position for intakeHelper

Added a wall/retract position for `intakeHelper` to prevent interference when intaking flat against a wall.

## Changes

### configs & TeleOp
- **[ShooterConfig.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/configs/ShooterConfig.java):** Added `INTAKE_HELPER_WALL_POS = 0.85`.
- **[TeleOpMainBlue.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/TeleOpMainBlue.java) & [TeleOpMainRed.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/TeleOpMainRed.java):**
  - Holding Gamepad 1 Right Trigger (`gamepad1.right_trigger > 0.5`) overrides normal intake positioning and sets `intakeHelper` to `0.85` (`ShooterConfig.INTAKE_HELPER_WALL_POS`).
- **Style:** Zero comments.

## Verification Results

### Automated Builds
- Executed `assembleDebug` successfully (`BUILD SUCCESSFUL`). Compiles cleanly without errors.
