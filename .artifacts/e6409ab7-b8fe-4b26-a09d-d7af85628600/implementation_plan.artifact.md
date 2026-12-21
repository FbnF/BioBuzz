# Implementation Plan - Remove INTAKE_HELPER_INTAKE_POWER and Standardize Servo Position Calls

Remove the obsolete `INTAKE_HELPER_INTAKE_POWER` constant from `ShooterConfig.java`, and update all active autonomous OpModes (`Tip1BlueP2`, `Tip1RedP2`, `Tip1P1`, `Tip2P1`, `Tip1FlowerP1`, `ShootStart28P1`) to use `intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)` and `intakeHelper.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS)` instead of `setPower(...)`.

## User Review Required

> [!IMPORTANT]
> - **Positional Servo Standard:** `intakeHelper` is a `Servo`, so all auto routines will use `.setPosition(ShooterConfig.INTAKE_HELPER_INTAKE_POS)` (`0.75`) and `.setPosition(ShooterConfig.INTAKE_HELPER_INIT_POS)` (`0.4`).
> - **Code Style:** Zero comments.

## Proposed Changes

### configs

#### [MODIFY] [ShooterConfig.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/configs/ShooterConfig.java)
- Remove `INTAKE_HELPER_INTAKE_POWER`.

### BiobuzzAuto

#### [MODIFY] Active Auto OpModes (`Tip1BlueP2`, `Tip1RedP2`, `Tip1P1`, `Tip2P1`, `Tip1FlowerP1`, `ShootStart28P1`)
- Replace `intakeHelper.setPower(...)` with `intakeHelper.setPosition(...)`.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
