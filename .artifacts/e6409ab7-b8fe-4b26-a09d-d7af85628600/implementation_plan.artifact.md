# Implementation Plan - Add Wall Position for intakeHelper (Gamepad 1 Right Trigger)

Add a new wall/retract position (`0.85`) for `intakeHelper` to prevent interference when intaking flat against a wall, controlled by Gamepad 1 Right Trigger (`gamepad1.right_trigger > 0.5`) in both `TeleOpMainBlue` and `TeleOpMainRed`.

## User Review Required

> [!IMPORTANT]
> - **Universal Variable:** `INTAKE_HELPER_WALL_POS = 0.85;` added to `ShooterConfig.java`.
> - **Controller Activation:** Gamepad 1 Right Trigger (`> 0.5`) sets `intakeHelper` to `0.85` (`INTAKE_HELPER_WALL_POS`) in both TeleOp modes.
> - **Code Style:** Zero comments.

## Proposed Changes

### configs

#### [MODIFY] [ShooterConfig.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/configs/ShooterConfig.java)
- Add `public static double INTAKE_HELPER_WALL_POS = 0.85;`.

### NewTeleOp

#### [MODIFY] [TeleOpMainBlue.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/TeleOpMainBlue.java)
- If `gamepad1.right_trigger > 0.5`, set `helperPos = ShooterConfig.INTAKE_HELPER_WALL_POS`.

#### [MODIFY] [TeleOpMainRed.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/TeleOpMainRed.java)
- If `gamepad1.right_trigger > 0.5`, set `helperPos = ShooterConfig.INTAKE_HELPER_WALL_POS`.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
