// Pitstop training lesson: Vision: PhotonVision (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.vision;

import static first.robot.Constants.Vision.kAverageErrorPixels;
import static first.robot.Constants.Vision.kAverageLatencyMs;
import static first.robot.Constants.Vision.kDiagonalFovDegrees;
import static first.robot.Constants.Vision.kErrorStdDevPixels;
import static first.robot.Constants.Vision.kFps;
import static first.robot.Constants.Vision.kLatencyStdDevMs;
import static first.robot.Constants.Vision.kResolutionHeight;
import static first.robot.Constants.Vision.kResolutionWidth;
import static first.robot.Constants.Vision.kRobotToCamera;

import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * PhotonLib's camera simulator, standing in for a real PhotonVision coprocessor.
 *
 * <p>A real coprocessor (an Orange Pi or similar, with a camera) runs PhotonVision. It finds the
 * tags in each picture and sends the result to the robot over NetworkTables. Here PhotonLib's
 * {@link VisionSystemSim} works out what the camera would see from where the robot really is,
 * builds the same kind of result, and sends it over NetworkTables in the same way. So {@link
 * first.robot.subsystems.Vision}, which reads it, is exactly the code you'd run on a real robot.
 *
 * <p>Only {@link first.robot.subsystems.Vision} uses this class, and only in simulation. On a real
 * robot it is never created.
 */
public class VisionSim {
  // The simulated world: every tag on the field, and the cameras looking at them.
  private final VisionSystemSim visionSim = new VisionSystemSim("main");

  /**
   * @param camera the robot code's camera; the simulator sends its results to it
   * @param field where every tag is
   */
  public VisionSim(PhotonCamera camera, Field field) {
    // Changed in 2027: addAprilTags takes a Field (was an AprilTagFieldLayout).
    visionSim.addAprilTags(field);

    // What kind of camera it is: picture size, lens, how noisy, how fast.
    SimCameraProperties properties = new SimCameraProperties();
    properties.setCalibration(
        kResolutionWidth, kResolutionHeight, Rotation2d.fromDegrees(kDiagonalFovDegrees));
    properties.setCalibError(kAverageErrorPixels, kErrorStdDevPixels);
    properties.setFPS(kFps);
    properties.setAvgLatencyMs(kAverageLatencyMs);
    properties.setLatencyStdDevMs(kLatencyStdDevMs);

    PhotonCameraSim cameraSim = new PhotonCameraSim(camera, properties);
    // The simulator can also draw a fake video stream of what the camera sees. That costs a lot
    // of CPU, and AdvantageScope's green lines show the same thing, so it's off.
    cameraSim.enableRawStream(false);
    cameraSim.enableProcessedStream(false);
    // Mount it on the robot exactly where Vision's pose estimator thinks it is.
    visionSim.addCamera(cameraSim, kRobotToCamera);
  }

  /** Call every loop with where the robot really is. */
  public void update(Pose2d truePose) {
    visionSim.update(truePose);
  }
}
