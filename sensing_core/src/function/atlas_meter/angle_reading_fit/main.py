import numpy as np
try:
    # 当被 pipeline.py 作为模块导入时执行
    from .angle_converter import AngleConverter
    from .line_fit import line_fit_ransac, line_fit
except ImportError:
    # 当直接运行 python3 main.py 时执行
    from angle_converter import AngleConverter
    from line_fit import line_fit_ransac, line_fit

def angle_reading_fit_main(angle_number_pairs, theta_zero, use_ransac=True):
    """
    Fits a line to angle-number pairs to create a reading converter.
    Returns coeffs, angle_converter, and inlier_mask.
    """
    angle_converter = AngleConverter(theta_zero)
    
    converted_pairs = []
    for angle, number in angle_number_pairs:
        converted_pairs.append((angle_converter.convert_angle(angle), number))
        
    angle_number_arr = np.array(converted_pairs)
    
    inlier_mask = None
    if use_ransac and len(angle_number_arr) > 2:
        try:
            line_coeffs, inlier_mask, _ = line_fit_ransac(angle_number_arr[:, 0], angle_number_arr[:, 1])
        except:
            line_coeffs = line_fit(angle_number_arr[:, 0], angle_number_arr[:, 1])
            inlier_mask = np.ones(len(angle_number_arr), dtype=bool)
    else:
        line_coeffs = line_fit(angle_number_arr[:, 0], angle_number_arr[:, 1])
        inlier_mask = np.ones(len(angle_number_arr), dtype=bool)
        
    return line_coeffs, angle_converter, inlier_mask

if __name__ == '__main__':
    # Example Usage
    # These are just example values. Replace them with actual data.
    angle_number_pairs = [
        (np.pi / 4, 10),
        (np.pi / 2, 20),
        (3 * np.pi / 4, 30),
        (np.pi, 40)
    ]
    theta_zero = 0
    
    line_coeffs, angle_converter, inlier_mask = angle_reading_fit_main(angle_number_pairs, theta_zero)
    
    print("Fitted line coefficients:", line_coeffs)
    
    # Example of converting a needle angle to a reading
    needle_angle = np.pi / 3
    converted_needle_angle = angle_converter.convert_angle(needle_angle)
    reading = np.poly1d(line_coeffs)(converted_needle_angle)
    print(f"Reading for needle angle {needle_angle:.2f} is {reading:.2f}")
