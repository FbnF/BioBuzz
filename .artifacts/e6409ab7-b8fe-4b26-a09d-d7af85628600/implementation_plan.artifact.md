# Implementation Plan - Activate Intake/Flower on Path 4.5 & Set Final Shoot Feed Power to -0.9 in Tip2P1

Update `Tip2P1.java` (`2F28P1`) with pre-activation on Path 4.5 and lower cam-jet feed power for the final shot:
1. **Path 4.5 Activation:** Wrap `path45Chain` in a `parallel` block with `frontServo` set to `FRONT_SERVO_FLOWER_POS`, `intake`, `sideServo`, `intakeHelper`, and `flowerServo` running so everything is active before reaching Point 5.
2. **Third & Final Shoot Feed Power:** Overload `combinedShootLogic(double targetVel, double feedPower)` and use `combinedShootLogic(shooter_Vel_2, -0.9)` for the third/final shot.

## User Review Required

> [!IMPORTANT]
> - **Path 4.5 Pre-activation:** Intake and flower drop are active during Path 4.5 transit.
> - **Final Shoot Feed Power:** `-0.9` for the third/final shot.
> - **Code Style:** Zero comments.

## Proposed Changes

### BiobuzzAuto

#### [MODIFY] [Tip2P1.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzAuto/Tip2P1.java)
- Update `path45Chain` to run intake and drop flower in parallel.
- Overload `combinedShootLogic` to accept feed power and use `-0.9` for the final shot.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
