import cv2


def open_camera(index: int, width: int = None, height: int = None):
    camera = cv2.VideoCapture(index)
    if not camera.isOpened():
        raise RuntimeError(
            f"Could not open camera index {index}. Check the webcam and CAMERA_INDEX "
            "(on macOS also allow camera access for your terminal / VS Code)."
        )
    if width and height:
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return camera
