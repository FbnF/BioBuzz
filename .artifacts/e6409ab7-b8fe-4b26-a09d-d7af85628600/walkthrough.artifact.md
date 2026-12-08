# Walkthrough - Conditional Gamepad 1 Manual Shooter Presets

Added conditional Gamepad 1 manual shooter speed presets active only when Gamepad 2 enables Manual Mode (`autoShooter == false`) in both `TeleOpMainBlue.java` and `TeleOpMainRed.java`.

## Changes

### NewTeleOp
- **[TeleOpMainBlue.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/TeleOpMainBlue.java) & [TeleOpMainRed.java](file:///C:/Users/mksla/OneDrive/Documents/Biobuzz/BioBuzz/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/NewTeleOp/TeleOpMainRed.java):**
  - When Gamepad 2 toggles Manual Mode ON (`autoShooter = false`), Gamepad 1 controls become active:
    - **Gamepad 1 D-Pad Up:** Sets flywheel target speed to **`1165.0` TPS**.
    - **Gamepad 1 D-Pad Down:** Sets flywheel target speed to **`1142.0` TPS**.
    - Defaults to `1165.0` TPS if neither is pressed.

## Verification Results

### Automated Builds
- Executed `assembleDebug` successfully (`BUILD SUCCESSFUL`). Compiles cleanly without errors.
