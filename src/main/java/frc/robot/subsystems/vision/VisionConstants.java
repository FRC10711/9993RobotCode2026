// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.generated.TunerConstants;

import static edu.wpi.first.units.Units.Degrees;

import java.util.List;

public class VisionConstants {
    // AprilTag layout
    public static AprilTagFieldLayout aprilTagLayout; // = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    static {
        AprilTagFieldLayout field2025 = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded);
        AprilTagFieldLayout field2026 = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

        AprilTag tag7_2025 = null;
        for (AprilTag tag: field2025.getTags()) {
            if (tag.ID == 7) tag7_2025 = tag;
        }

        AprilTag tag25_2026 = null;
        AprilTag tag26_2026 = null;
        for (AprilTag tag: field2026.getTags()) {
            if (tag.ID == 25) tag25_2026 = tag;
            if (tag.ID == 26) tag26_2026 = tag;
        }

        aprilTagLayout = new AprilTagFieldLayout(List.of(tag7_2025, tag25_2026, tag26_2026), field2025.getFieldLength(), field2026.getFieldWidth());

        // try {
        //     aprilTagLayout = new AprilTagFieldLayout("2026-rebuilt-welded.json");
        // } catch (IOException e) {
        //     throw new ExceptionInInitializerError(e);
        // }
    }

    /*
     * // Camera names, must match names configured on coprocessor
     * public static String camera0Name = "camera_0";
     * public static String camera1Name = "camera_1";
     * 
     * // Robot to camera transforms
     * // (Not used by Limelight, configure in web UI instead)
     * public static Transform3d robotToCamera0 = new Transform3d(0.2, 0.0, 0.2, new
     * Rotation3d(0.0, -0.4, 0.0));
     * public static Transform3d robotToCamera1 = new Transform3d(-0.2, 0.0, 0.2,
     * new Rotation3d(0.0, -0.4, Math.PI));
     */

    public static String cameraFLName = "moduleFL";
    public static String cameraFRName = "moduleFR";
    public static String cameraBLName = "moduleBL";
    public static String cameraBRName = "moduleBR";

    public static Transform3d robotToCameraFL_new = new Transform3d(
            TunerConstants.FrontLeft.LocationX - 0.062832, TunerConstants.FrontLeft.LocationY, 0.2156,
            new Rotation3d(Degrees.of(0), Degrees.of(-16.776), Degrees.of(-20)));

    public static Transform3d robotToCameraFR_new = new Transform3d(
            TunerConstants.FrontRight.LocationX - 0.062832, TunerConstants.FrontRight.LocationY, 0.2156,
            new Rotation3d(Degrees.of(0), Degrees.of(-16.776), Degrees.of(20)));

    public static Transform3d robotToCameraBL_new = new Transform3d(
            TunerConstants.BackLeft.LocationX - 0.0161, TunerConstants.BackLeft.LocationY - 0.086, 0.2156,
            new Rotation3d(Degrees.of(0), Degrees.of(-25), Degrees.of(180)));

    public static Transform3d robotToCameraBR_new = new Transform3d(
            TunerConstants.BackRight.LocationX - 0.0161, TunerConstants.BackRight.LocationY + 0.086, 0.2156,
            new Rotation3d(Degrees.of(0), Degrees.of(-25), Degrees.of(180)));

    // Basic filtering thresholds
    public static double maxAmbiguity = 0.3;
    public static double maxZError = 0.75;

    // Standard deviation baselines, for 1 meter distance and 1 tag
    // (Adjusted automatically based on distance and # of tags)
    public static double linearStdDevBaseline = 0.02; // Meters
    public static double angularStdDevBaseline = 0.06; // Radians

    // Standard deviation multipliers for each camera
    // (Adjust to trust some cameras more than others)
    public static double[] cameraStdDevFactors = new double[] {
            1.0,  // Camera 0
            1.0,  // Camera 1
            1.0,  // Camera 2
            1.0   // Camera 3
    };

    // Multipliers to apply for MegaTag 2 observations
    public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
    public static double angularStdDevMegatag2Factor = Double.POSITIVE_INFINITY; // No rotation data available
}
