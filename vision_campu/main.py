import cv2
from datetime import datetime
from config import CAMERA_INDEX, MIN_DETECTION_CONFIDENCE, MIN_TRACKING_CONFIDENCE, SAVE_CSV, CSV_PATH
from pose_tracker import PoseTracker
from gesture_detector import GestureDetector
from logger_csv import GestureLogger
from utils import calculate_fps, put_text_panel

try:
    import mediapipe as mp
    landmark_enum = mp.solutions.pose.PoseLandmark
except Exception:
    from mediapipe.python import solutions as mp
    landmark_enum = mp.pose.PoseLandmark

def main():
    cap = cv2.VideoCapture(CAMERA_INDEX)
    if not cap.isOpened():
        print("Error: no se puede abrir la cámara. Verifica el índice de la cámara y la conexión.")
        return

    pose_tracker = PoseTracker(
        min_detection_confidence=MIN_DETECTION_CONFIDENCE,
        min_tracking_confidence=MIN_TRACKING_CONFIDENCE,
    )
    detector = GestureDetector(landmark_enum)
    logger = GestureLogger(CSV_PATH) if SAVE_CSV else None

    prev_time = 0.0
    command_filtered = detector.REPOSO

    try:
        while True:
            success, frame = cap.read()
            if not success:
                print("Error: no se recibió imagen de la cámara.")
                break

            annotated_frame, landmarks = pose_tracker.process(frame)
            command_raw, command_filtered = detector.detect(landmarks)
            fps, prev_time = calculate_fps(prev_time)

            put_text_panel(annotated_frame, command_filtered, fps)

            cv2.imshow("Control de Gestos - Simulación", annotated_frame)

            if logger is not None:
                logger.log(
                    timestamp=datetime.utcnow().isoformat(),
                    command_raw=command_raw,
                    command_filtered=command_filtered,
                    landmarks=landmarks,
                )

            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()
        pose_tracker.close()

if __name__ == "__main__":
    main()
