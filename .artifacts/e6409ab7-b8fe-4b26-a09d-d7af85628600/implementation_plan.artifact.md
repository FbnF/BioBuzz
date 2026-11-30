# Implementation Plan - Update Flower128P1 Autonomous Routine & Poses

Update `Flower128P1.java` (`1F28P1`) with the 4-path visualizer snippet and refined multi-stage sequencing:
1. **Start:** Initial shoot at `(54.8604, 8.6331, 90°)` (1165 TPS, no `intakeHelper`).
2. **Path 1:** Travel to `(12.3154, 48.5356, 170°)` while lowering flower (`frontServo = FRONT_SERVO_FLOWER_POS`) and running intake, sideServo, intakeHelper, and flowerServo.
3. **Path 2:** Move to intaking wait position at `(11.5227, 45.3661, 170°)`, execute an intaking wait (`waitMs(1500)`) while collecting from the flower.
4. **Path 3:** Travel to shooting position 2 at `(33.5318, 129.3366, 290°)` while pre-spinning flywheel at 1175 TPS (+10 TPS).
5. **Second Shoot:** Fire at `(33.5318, 129.3366, 290°)` (1175 TPS, no `intakeHelper`).
6. **Path 4:** Travel to park at `(12.6384, 124.7476, 290°)`.
7. **Code Style:** Zero comments.

## User Review Required

> [!IMPORTANT]
> - **Driver Station Name:** `"1F28P1"` (Class name: `Flower128P1`).
> - **Intake Helper Rule:** `intakeHelper` is disabled (`0.0`) during shooting (`combinedShootLogic()`), but runs during flower collection.
> - **Code Style:** Zero comments.

## Proposed Changes

### BiobuzzAuto

#### [MODIFY] [Flower128P1.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzAuto/Flower128P1.java)
- Update poses, 4-path builder, and sequential Ivy command logic.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
