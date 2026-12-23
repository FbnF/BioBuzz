# Walkthrough - Keep Flower Down During Transit in Tip2P1

Ensured the flower (`frontServo`) stays down (`FRONT_SERVO_FLOWER_POS`) during all transit and wait periods, and is only raised up (`FRONT_SERVO_UP_POS`) once the robot actually reaches the shooting positions in `Tip2P1.java` (`2F28P1`).

## Changes

### BiobuzzAuto
- **[Tip2P1.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzAuto/Tip2P1.java):**
  - Updated intaking wait periods (`waitMs(1500)`) to maintain `frontServo` at `FRONT_SERVO_FLOWER_POS` (down) rather than raising it early.
  - Flower is now raised to `FRONT_SERVO_UP_POS` (`0.1`) strictly when arriving at the shooting positions via `combinedShootLogic()`.
- **Style:** Zero comments.

## Verification Results

### Automated Builds
- Executed `assembleDebug` successfully (`BUILD SUCCESSFUL`). Compiles cleanly without errors.
