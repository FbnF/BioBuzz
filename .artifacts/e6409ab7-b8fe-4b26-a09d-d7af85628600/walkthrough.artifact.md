# Walkthrough - Update Flower128P1 Autonomous Routine & Poses

Updated **`Flower128P1`** (`1F28P1`) with the 4-path visualizer snippet and refined multi-stage sequencing.

## Changes

### BiobuzzAuto

#### [Flower128P1.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzAuto/Flower128P1.java)
- Configured 4 line paths based on visualizer coordinates:
  1. `path1`: `(54.8604, 8.6331, 90°)` -> `(12.3154, 48.5356, 170°)`
  2. `path2`: `(12.3154, 48.5356, 170°)` -> `(11.5227, 45.3661, 170°)`
  3. `path3`: `(11.5227, 45.3661, 170°)` -> `(33.5318, 129.3366, 290°)`
  4. `path4`: `(33.5318, 129.3366, 290°)` -> `(12.6384, 124.7476, 290°)`
- **Sequence Logic:**
  - Initial shot at start pose (`1165.0` TPS; `intakeHelper` inactive).
  - Path 1: Lowers flower (`frontServo = FRONT_SERVO_FLOWER_POS`) and runs intake, sideServo, intakeHelper, and flowerServo while traveling.
  - Path 2: Reaches intaking wait position and executes a 1.5s intaking wait (`waitMs(1500)`).
  - Path 3: Travels to second shooting position while pre-spinning flywheel at **1175.0 TPS** (+10 above normal).
  - Second Shot: Fires at `point3` (`1175.0` TPS; `intakeHelper` inactive).
  - Path 4: Follows line to park at `point4`.
- Clean Pedro 2 + Ivy implementation with zero comments.

## Verification Results

### Automated Builds
- Executed `assembleDebug` successfully (`BUILD SUCCESSFUL`). Compiles cleanly without errors.
