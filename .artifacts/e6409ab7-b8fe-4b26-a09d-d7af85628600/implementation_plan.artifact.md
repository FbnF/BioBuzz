# Implementation Plan - Keep Flower Down During Transit and Only Raise Upon Reaching Shoot Positions (Point 4 & Point 6) in Tip2P1

Update `Tip2P1.java` (`2F28P1`) so that the flower (`frontServo`) remains down (`FRONT_SERVO_FLOWER_POS`) during all path transits, and is **only put up** once the robot actually reaches the shooting positions (Point 4 and Point 6) via `combinedShootLogic()`.

## User Review Required

> [!IMPORTANT]
> - **No Transit Raising:** The flower stays down during transit paths (such as `path2Chain` and `path6Chain`), preventing it from going up while driving.
> - **Arrival Raising:** `frontServo` is raised to `FRONT_SERVO_UP_POS` (`0.1`) exclusively when arriving at the shooting positions (Point 4 and Point 6) inside `combinedShootLogic()`.
> - **Code Style:** Zero comments.

## Proposed Changes

### BiobuzzAuto

#### [MODIFY] [Tip2P1.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzAuto/Tip2P1.java)
- Remove any premature `frontServo` up positioning during intaking waits or transits, ensuring `frontServo` stays at `FRONT_SERVO_FLOWER_POS` until `combinedShootLogic()` runs upon reaching the shoot pose.

## Verification Plan

### Automated Tests
- Build project using `:TeamCode:compileDebugJavaWithJavac` and `assembleDebug`.
