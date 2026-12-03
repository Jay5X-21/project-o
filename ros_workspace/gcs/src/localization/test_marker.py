
"""
Project Opossum - Synthetic Marker Test

Purpose:
Generate an artificial ArUco marker image and test the
marker_detector.py implementation without a physical camera.

Uses simulated camera parameters for software testing only.
These parameters must not be used for real drone localization.
"""

import cv2
import numpy as np
from marker_detector import MarkerDetector


# Generate ArUco marker
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
marker = cv2.aruco.generateImageMarker(dictionary, 0, 200)

# Place marker in the center of a white image
image = np.full((600, 600, 3), 255, dtype=np.uint8)
image[200:400, 200:400] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)

# Simulated camera calibration
camera_matrix = np.array([
    [600, 0, 300],
    [0, 600, 300],
    [0, 0, 1]
], dtype=np.float64)

dist_coeffs = np.zeros(5)

# Create detector with a 10 cm marker
detector = MarkerDetector(0.10, camera_matrix, dist_coeffs, marker_id=0)

# Detect marker and estimate pose
result = detector.detect(image)

assert result is not None, "Marker detection failed"
assert result["id"] == 0, "Incorrect marker ID"
assert np.isfinite(result["transform"]).all(), "Invalid pose estimate"
assert result["tvec"][2, 0] > 0, "Marker must be in front of camera"

print("Marker detected:", result["id"])
print("Marker position:", result["tvec"].flatten())
print("Transformation matrix:")
print(result["transform"])

# Save visualization
annotated = detector.draw_detection(image, result)
cv2.imwrite("marker_test_result.png", annotated)

print("Marker detector test passed!")
