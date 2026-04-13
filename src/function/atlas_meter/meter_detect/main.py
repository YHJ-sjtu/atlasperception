
import cv2
try:
    # 当被 pipeline.py 作为模块导入时执行
    from .detector import AtlasMeterDetector
except ImportError:
    # 当直接运行 python3 main.py 时执行
    from detector import AtlasMeterDetector

def meter_detect_main(img, detector):
    """
    Detects meters in an image.
    Args:
        img: The input image (numpy array).
        detector: An initialized AtlasMeterDetector instance.
    Returns:
        A tuple containing:
        - The image with bounding boxes drawn on it.
        - A list of bounding box coordinates.
    """
    # Run detection (detector.detect returns boxes and inference_time)
    boxes, inference_time = detector.detect(img)

    # Visualize boxes on a copy of the original image
    output_img = img.copy()
    for i, box in enumerate(boxes):
        x1, y1, x2, y2, conf = box
        cv2.rectangle(output_img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        label = f"Meter {i+1}: {conf:.2f}"
        cv2.putText(output_img, label, (x1, max(0, y1 - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    return output_img, boxes

if __name__ == '__main__':
    img_path = 'assets/test.jpg'
    model_path = '../models_om/meter_detect.om'
    
    img = cv2.imread(img_path)
    
    if img is not None:
        detector = AtlasMeterDetector(model_path)  # Initialize detector here
        output_img, boxes = meter_detect_main(img, detector)
        cv2.imwrite('assets/output.jpg', output_img)
        print("Detected boxes:")
        print(boxes)
    else:
        print(f"Error: Could not read image from {img_path}")
