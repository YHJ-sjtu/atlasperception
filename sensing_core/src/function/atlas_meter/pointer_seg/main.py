import cv2
import numpy as np
try:
    # 当被 pipeline.py 作为模块导入时执行
    from .segmentation import segment_gauge_needle_om, get_fitted_line, get_start_end_line, cut_off_line
except ImportError:
    # 当直接运行 python3 main.py 时执行
    from segmentation import segment_gauge_needle_om, get_fitted_line, get_start_end_line, cut_off_line

def pointer_seg_main(img, model_path):
    """
    Segments the pointer in a gauge image.

    Args:
        img: The input gauge image (numpy array).
        model_path: The path to the pointer segmentation model.

    Returns:
        A tuple containing:
        - The image with the segmented pointer and fitted line drawn on it.
        - The coefficients of the fitted line.
    """
    x_coords, y_coords, mask = segment_gauge_needle_om(img, model_path)
    
    if len(x_coords) == 0:
        return img, None

    line_coeffs, _ = get_fitted_line(x_coords, y_coords)
    
    y_min, y_max = get_start_end_line(mask)
    x_start, x_end = cut_off_line([np.min(x_coords), np.max(x_coords)], y_min, y_max, line_coeffs)

    output_img = img.copy()
    mask_bgr = np.zeros_like(img)
    mask_bgr[mask > 0] = [0, 255, 0]
    output_img = cv2.addWeighted(output_img, 0.7, mask_bgr, 0.3, 0)
    
    # Draw the fitted line
    pt1 = (int(x_start), int(line_coeffs[0] * x_start + line_coeffs[1]))
    pt2 = (int(x_end), int(line_coeffs[0] * x_end + line_coeffs[1]))
    cv2.line(output_img, pt1, pt2, (0, 0, 255), 2)

    return output_img, line_coeffs

if __name__ == '__main__':
    img_path = 'assets/test.jpg'
    model_path = '../models_om/pointer_seg.om'
    
    img = cv2.imread(img_path)
    
    if img is not None:
        output_img, line_coeffs = pointer_seg_main(img, model_path)
        cv2.imwrite('assets/output.jpg', output_img)
        print("Fitted line coefficients:")
        print(line_coeffs)
    else:
        print(f"Error: Could not read image from {img_path}")
