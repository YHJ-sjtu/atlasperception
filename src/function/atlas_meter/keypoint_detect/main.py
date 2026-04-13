
import cv2
import numpy as np
try:
    # 当被 pipeline.py 作为模块导入时执行
    from .detector import AtlasKeypointInference
except ImportError:
    # 当直接运行 python3 main.py 时执行
    from detector import AtlasKeypointInference


def keypoint_detect_main(img, inferencer, output_path):
    """
    Detects keypoints in an image.

    Args:
        img: The input image (numpy array).
        inferencer: An initialized AtlasKeypointInference instance.
        output_path: The path to save the output image.

    Returns:
        A tuple containing:
        - The image with keypoints drawn on it.
        - A dictionary of keypoints with 'start', 'keypoints', and 'end'.
    """
    # Preprocess the image
    input_data, _ = inferencer.preprocess(img)

    # Inference
    heatmaps, _ = inferencer.inference(input_data)
    
    # Postprocess
    keypoints = inferencer.postprocess(heatmaps)
    
    # Visualize
    output_img = inferencer.visualize_results(img, keypoints, heatmaps, output_path)

    return output_img, keypoints

if __name__ == '__main__':
    img_path = 'assets/test.jpg'
    model_path = '../models_om/keypoint_detect.om'
    output_path = 'assets/output.jpg'
    
    img = cv2.imread(img_path)
    
    if img is not None:
        inferencer = AtlasKeypointInference(model_path)
        output_img, keypoints = keypoint_detect_main(img, inferencer, output_path)
        cv2.imwrite(output_path, output_img)
        print("Detected keypoints:")
        print(keypoints)
    else:
        print(f"Error: Could not read image from {img_path}")
