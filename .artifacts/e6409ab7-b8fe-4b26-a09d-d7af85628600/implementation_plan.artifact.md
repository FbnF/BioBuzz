# Implementation Plan - Bring Tip1FlowerP1 Up to Date with Tip2P1 Flower & Path 0 Logic

Update `Tip1FlowerP1.java` (`Tip1FlowerP1`) to incorporate the exact flower intaking and Path 0 logic implemented in `Tip2P1.java`:
1. **Path 0:** Add `path0X = 20.0` and `path0Chain` (`startPose` -> `path0Pose`), dropping the flower bar (`FRONT_SERVO_UP_POS` = `0.1`) and running intake during transit.
2. **Path 1:** Update `path1Chain` (`path0Pose` -> `path1Pose`).
3. **Flower Oscillation Wait:** Implement `flowerOscillateWait(1000)` (oscillating `frontServo` between `0.1` and `0.07`) at the flower intaking spot.
4. **Code Style:** Zero comments.

## User Review Required

> [!IMPORTANT]
> - **Path 0 Addition:** `Tip1FlowerP1` now uses Path 0 before Path 1.
> - **Flower Bar Position:** Set to `0.1` (`FRONT_SERVO_UP_POS`) when intaking.
> - **Code Style:** Zero comments.

## Proposed Changes

### BiobuzzAuto

#### [MODIFY] [Tip1FlowerP1.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzAuto/Tip1FlowerP1.java)
- Add `path0X` and `path0Pose`, update `buildPaths()` for `path0Chain` and `path1Chain`.
- Add `flowerOscillateWait(long durationMs)` command.
- Update `autoRoutine()` to execute Path 0 with intaking and `flowerOscillateWait(1000)` at Path 1.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
