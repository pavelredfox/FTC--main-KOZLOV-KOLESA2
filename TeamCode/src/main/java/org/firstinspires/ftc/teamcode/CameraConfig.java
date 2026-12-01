package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;

/** BIOBUZZ TU05, section 9.9: 36h11, IDs 30..45, side 3.25 inches. */
public final class CameraConfig {
    private CameraConfig() { }
    public static final int FIRST_TAG_ID = 30;
    public static final int LAST_TAG_ID = 45;
    public static final double TAG_SIDE_METERS = 3.25 * 0.0254; // 0.08255 m

    // SDK 12.0 VisionPortal default resolution is 640x480; retained from previous version.
    // false: let SDK find calibration for the connected camera. Do not suppress SDK warnings.
    public static final boolean USE_CUSTOM_INTRINSICS = false;
    // Only fill these with calibration for THIS camera at 640x480, in pixels.
    public static final double FX = Double.NaN, FY = Double.NaN;
    public static final double CX = Double.NaN, CY = Double.NaN;
    // Change only after verifying calibration and distances with a physical measurement.
    public static final boolean CALIBRATION_VERIFIED = false;
    public enum Alliance { UNSET, RED, BLUE }
    public static final Alliance ALLIANCE = Alliance.UNSET;

    static boolean accepts(int id) { return id >= FIRST_TAG_ID && id <= LAST_TAG_ID; }

    static AprilTagLibrary tagLibrary() {
        // SDK applies tag-to-opening translation AND rotation. Do not apply it twice.
        return AprilTagGameDatabase.getBioBuzzTagLibrary();
    }

    static void checkIntrinsics() {
        if (USE_CUSTOM_INTRINSICS && !(Double.isFinite(FX) && FX > 0 && Double.isFinite(FY) && FY > 0
                && Double.isFinite(CX) && CX >= 0 && CX < 640
                && Double.isFinite(CY) && CY >= 0 && CY < 480)) {
            throw new IllegalArgumentException("Set calibrated FX/FY/CX/CY for 640x480");
        }
    }
}
