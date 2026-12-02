
import cv2
import numpy as np


def classify_shape(contour,hole_count = 0):
    """
    Estimate a 2D shape from an OpenCV contour.

    Returns one of:
    - circular
    - elongated_rectangle
    - angular
    - unknown
    """
   
    area = cv2.contourArea(contour)

    if area < 500:
        return 'unknown'

    perimeter = cv2.arcLength(contour, True)

    if perimeter == 0:
        return 'unknown'
    
    if hole_count >= 1:
        return 'cup_like'
    
    approximation = cv2.approxPolyDP(
        contour, 0.04 * perimeter, True
    )

    corners = len(approximation)

    # Bounding rectangle and its aspect ratio.
    x, y, width, height = cv2.boundingRect(contour)

    aspect_ratio = width / float(height)

    # 1.0 means a perfectly circular contour.
    circularity = (
        4 * np.pi * area / (perimeter * perimeter)
    )

    # Detect roughly circular silhouettes.
    if circularity > 0.80 and corners >= 6:
        return 'circular'

    # Detect approximately rectangular silhouettes.
    if corners == 4:
        if aspect_ratio < 0.65 or aspect_ratio > 1.55:
            return 'elongated_rectangle'
        return 'angular'
    if corners == 5:
        return 'angular'

    return 'unknown'
