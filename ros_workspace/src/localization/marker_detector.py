
"""
Project Opossum - ArUco Marker Detector

Goal:
Detect the visual ArUco marker on the parent UAV's docking platform
using the child UAV's downward-facing camera.

Use camera calibration, the marker's physical dimensions,
and OpenCV's solvePnP() to estimate its 3D position and
orientation relative to the camera.

Coordinate Convention:
    OpenCV camera optical frame:
    X = Right
    Y = Down
    Z = Forward

Inputs:
    Camera image
    Camera intrinsic matrix
    Camera distortion coefficients
    Physical marker side length (meters)
    Target marker ID

Outputs:
    Marker ID
    Marker corners in image coordinates
    Rotation vector (rvec)
    Translation vector (tvec)
    T_camera_marker: 4x4 homogeneous transformation

This file only estimates the marker pose relative to the camera.
The camera-to-child transformation will be handled separately
using relative_pose.py.
"""

import argparse
import cv2
import numpy as np


class MarkerDetector:

    # Initialize marker detector and camera parameters
    def __init__(self, marker_length, camera_matrix, dist_coeffs, marker_id=0):
        if marker_length <= 0:
            raise ValueError("Marker length must be positive")

        self.marker_length = float(marker_length)
        self.marker_id = int(marker_id)

        self.camera_matrix = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1, 1)

        # Use the 4x4 ArUco dictionary containing 50 marker IDs
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        parameters = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(dictionary, parameters)

        # Define marker corners in its local coordinate frame
        half = self.marker_length / 2.0

        self.object_points = np.array([
            [-half,  half, 0],
            [ half,  half, 0],
            [ half, -half, 0],
            [-half, -half, 0]
        ], dtype=np.float64)

    # Detect the target marker in an image
    def detect(self, image):
        if image is None:
            raise ValueError("Image cannot be None")

        corners, ids, _ = self.detector.detectMarkers(image)

        if ids is None:
            return None

        # Search for the requested marker ID
        for i, detected_id in enumerate(ids.flatten()):
            if int(detected_id) != self.marker_id:
                continue

            image_points = np.asarray(corners[i], dtype=np.float64).reshape(4, 2)

            # Estimate the marker's pose relative to the camera
            success, rvec, tvec = cv2.solvePnP(self.object_points, image_points, self.camera_matrix, self.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE)

            if not success:
                return None

            # Convert rotation vector to rotation matrix
            R, _ = cv2.Rodrigues(rvec)

            # Construct the homogeneous transformation
            T_camera_marker = np.eye(4)
            T_camera_marker[:3, :3] = R
            T_camera_marker[:3, 3] = tvec.reshape(3)

            return {
                "id": int(detected_id),
                "corners": image_points,
                "rvec": rvec,
                "tvec": tvec,
                "transform": T_camera_marker
            }

        return None

    # Draw the marker and coordinate axes for visualization
    def draw_detection(self, image, result):
        annotated = image.copy()

        if result is None:
            return annotated

        corners = result["corners"].reshape(1, 4, 2).astype(np.float32)
        ids = np.array([[result["id"]]], dtype=np.int32)

        cv2.aruco.drawDetectedMarkers(annotated, [corners], ids)
        cv2.drawFrameAxes(annotated, self.camera_matrix, self.dist_coeffs, result["rvec"], result["tvec"], self.marker_length * 0.5)

        return annotated


# Test the detector using a saved image
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", required=True)
    parser.add_argument("--calibration", required=True)
    parser.add_argument("--marker-length", type=float, required=True)
    parser.add_argument("--marker-id", type=int, default=0)

    args = parser.parse_args()

    # Load camera calibration parameters
    with np.load(args.calibration) as calibration:
        camera_matrix = calibration["camera_matrix"]
        dist_coeffs = calibration["dist_coeffs"]

    detector = MarkerDetector(args.marker_length, camera_matrix, dist_coeffs, args.marker_id)

    # Load the input camera image
    image = cv2.imread(args.image)

    if image is None:
        raise FileNotFoundError(args.image)

    # Detect and estimate marker pose
    result = detector.detect(image)

    if result is None:
        print("Target marker not detected.")
        return

    print("Marker ID:", result["id"])
    print("Translation (meters):", result["tvec"].reshape(3))
    print("T_camera_marker:")
    print(result["transform"])

    # Save visualization
    annotated = detector.draw_detection(image, result)
    cv2.imwrite("marker_detection_result.png", annotated)

    print("Saved marker_detection_result.png")


if __name__ == "__main__":
    main()
