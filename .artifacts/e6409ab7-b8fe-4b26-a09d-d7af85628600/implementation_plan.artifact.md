# Implementation Plan - Add 4th Path Shooting Position to LimelightWaitStartBlueP3

Update `LimelightWaitStartBlueP3.java` (`Tip1BlueP2`) to incorporate a new 4th path shooting position before parking:
1. **Path 1 & 2 & 3 (Flower Intake):** Keep flower down (`FRONT_SERVO_FLOWER_POS`) and actively running through path 1, path 2, and path 3 (flower intake at `point3`).
2. **Path 4 (New Shooting Position):** Travel to `point4` (`33.5318, 129.346, 304°`), pre-spin flywheel, and execute `combinedShootLogic()` (second shoot). Flower stays down during travel to path 4.
3. **Path 5 (Park):** Travel from `point4` to `parkPose`. During travel to park, raise the flower back up (`FRONT_SERVO_INIT_POS`).
4. **Configurability:** All new coordinates (`point4X`, `point4Y`, `point4Rotation`) will be `public static double` fields annotated with `@Configurable` for Driver Station tuning.

## User Review Required

> [!IMPORTANT]
> - **5-Path Sequence:** Start (preload shoot) -> Path 1 -> Path 2 -> Path 3 (flower intake) -> Path 4 (second shoot) -> Path 5 (park).
> - **Flower Timing:** Flower stays down through paths 1, 2, 3, and 4, and is only raised to `FRONT_SERVO_INIT_POS` during travel on path 5 to park.
> - **Code Style:** Clean Pedro 2 + Ivy implementation with zero comments.

## Proposed Changes

### BiobuzzAuto

#### [MODIFY] [LimelightWaitStartBlueP3.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzAuto/LimelightWaitStartBlueP3.java)
- Add `point4Pose` and `path4Chain`, `path5Chain`.
- Update `autoRoutine()` to include shooting at `point4` and raising the flower during the final park path.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
