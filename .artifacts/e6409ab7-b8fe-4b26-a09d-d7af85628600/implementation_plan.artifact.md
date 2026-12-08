# Implementation Plan - Revert Limelight Pipeline and Manual Mode Changes

Revert the recent changes to `VisionService.java`, `TeleOpMainBlue.java`, and `TeleOpMainRed.java` back to their stable pre-correction state:
1. **Limelight Pipeline:** Revert `VisionService.java` to hardcode pipeline `2` in `init()` and `update()`, removing `setPipelineIndex()`. Remove explicit pipeline calls from `TeleOpMainBlue` and `TeleOpMainRed`.
2. **Manual Mode:** Revert manual mode in `TeleOpMainBlue` and `TeleOpMainRed` back to the simple pre-latching behavior: when `autoShooter == false` (toggled via GP2 D-Pad Up), it runs `robot.launchMotor.setVelocity(1165.0);`, removing the GP1 D-Pad Up / D-Pad Down 1142 TPS logic.

## User Review Required

> [!IMPORTANT]
> - **Stable Revert:** Restores the exact pre-correction manual mode (fixed 1165 TPS) and fixed pipeline 2 behavior to ensure match reliability.

## Proposed Changes

### NewTeleOp/Services

#### [MODIFY] [VisionService.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/Services/VisionService.java)
- Revert `init()` and `update()` to use hardcoded pipeline `2`, removing `pipelineIndex` and `setPipelineIndex()`.

### NewTeleOp

#### [MODIFY] [TeleOpMainBlue.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/TeleOpMainBlue.java)
- Remove `vision.setPipelineIndex()`.
- Revert manual mode `else` block to simply set `robot.launchMotor.setVelocity(1165.0);`. Remove `manualTargetTPS`.

#### [MODIFY] [TeleOpMainRed.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/TeleOpMainRed.java)
- Remove `vision.setPipelineIndex()`.
- Revert manual mode `else` block to simply set `robot.launchMotor.setVelocity(1165.0);`. Remove `manualTargetTPS`.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
