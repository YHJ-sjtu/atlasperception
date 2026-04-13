"""Atlas 200i 仪表处理统一 Pipeline

这个模块协调 meter_detect、hdr_enhance、ocr、keypoint_detect、pointer_seg 和 angle_reading_fit
等子模块，提供统一的 CLI 接口，并保持已经存在各个模块的资源管理（模型加载/ACL init/释放）不变。
"""

import argparse
import gc
import json
import logging
import os
import re
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import matplotlib.pyplot as plt

from angle_reading_fit.main import angle_reading_fit_main
from geometry.ellipse import (cart_to_pol, fit_ellipse, get_line_ellipse_point,
                              get_polar_angle)
from hdr_enhance.main import HDREnhancer
from keypoint_detect.detector import AtlasKeypointInference
from meter_detect.detector import AtlasMeterDetector
from meter_detect.preprocessing import crop_and_resize_meter
from ocr.main import OCRRecognizer
from pointer_seg.segmentation import (PointerSegmenter, cut_off_line,
                                      get_fitted_line, get_start_end_line,
                                      segment_gauge_needle_om)
from acl_manager import ensure_acl, release_acl

# Pipeline constants
TARGET_RESOLUTION = (448, 448)
MATCH_DIST_THRESHOLD = 35
SUPPORTED_EXTENSIONS = {'.jpg', '.jpeg', '.png', '.bmp', '.tif', '.tiff'}

BASE_DIR = Path(__file__).resolve().parent


@dataclass
class GaugeResult:
    gauge_id: int
    box: List[int]
    confidence: float
    reading: Optional[float] = None
    angle: Optional[float] = None
    unit: Optional[str] = None
    status: str = 'ok'
    errors: List[str] = field(default_factory=list)
    ocr_candidates: List[Dict[str, Any]] = field(default_factory=list)
    fitting_data: Dict[str, Any] = field(default_factory=dict)
    metadata: Dict[str, Any] = field(default_factory=dict)

@dataclass
class DetectionResult:
    image_path: Path
    boxes: List[List[float]]
    inference_time: float


def setup_logger(debug: bool, output_dir: Path) -> logging.Logger:
    """Configure a logger that prints to console and optionally writes to file."""
    logger = logging.getLogger('atlas_pipeline')
    logger.setLevel(logging.DEBUG if debug else logging.INFO)
    formatter = logging.Formatter('[%(asctime)s] %(levelname)s: %(message)s',
                                  datefmt='%Y-%m-%d %H:%M:%S')

    console_handler = logging.StreamHandler(sys.stdout)
    console_handler.setLevel(logging.DEBUG if debug else logging.INFO)
    console_handler.setFormatter(formatter)
    logger.handlers = []
    logger.addHandler(console_handler)

    if debug:
        os.makedirs(output_dir, exist_ok=True)
        file_handler = logging.FileHandler(output_dir / 'pipeline.log', mode='w', encoding='utf-8')
        file_handler.setLevel(logging.DEBUG)
        file_handler.setFormatter(formatter)
        logger.addHandler(file_handler)

    return logger


def list_image_files(input_path: Path) -> List[Path]:
    paths: List[Path] = []
    if input_path.is_file():
        if input_path.suffix.lower() in SUPPORTED_EXTENSIONS:
            paths.append(input_path)
    elif input_path.is_dir():
        for entry in sorted(input_path.iterdir()):
            if entry.suffix.lower() in SUPPORTED_EXTENSIONS and entry.is_file():
                paths.append(entry)
    return paths


def run_meter_detection(detector: AtlasMeterDetector, image_paths: Iterable[Path],
                        logger: logging.Logger) -> List[DetectionResult]:
    results: List[DetectionResult] = []
    for image_path in image_paths:
        image = cv2.imread(str(image_path))
        if image is None:
            msg = f'Unable to read {image_path} for detection'
            logger.error(msg)
            results.append(DetectionResult(image_path=image_path, boxes=[], inference_time=0.0))
            continue
        boxes, inference_time = detector.detect(image)
        logger.info('Meter detection for %s: %d boxes, %.2fms',
                    image_path.name, len(boxes), inference_time)
        results.append(DetectionResult(image_path=image_path, boxes=boxes, inference_time=inference_time))
    return results


def parse_number(text: str) -> Tuple[Optional[float], Optional[str]]:
    """Parse the first floating number in a text string and capture the trailing unit.
    Includes robust cleanup for common OCR errors (O->0, missing decimals).
    """
    if not text:
        return None, None
    
    # Robust cleanup: O/o -> 0, , -> .
    clean_text = text.strip().replace('O', '0').replace('o', '0').replace(',', '.')
    
    # Extract numeric part (allow multiple dots for later cleanup)
    valid_chars = ''.join(filter(lambda x: x.isdigit() or x in ['.', '-'], clean_text))
    if not valid_chars or valid_chars in ['.', '-']:
        return None, text
    
    # Fix multiple decimals if OCR hallucinated more than one
    if valid_chars.count('.') > 1:
        parts = valid_chars.split('.')
        valid_chars = parts[0] + '.' + ''.join(parts[1:])
    
    try:
        number = float(valid_chars)
        # Extract unit from original cleaned text (the part after numeric chars)
        # Find where numeric part ends in clean_text
        match = re.search(r'[-+]?[0-9]*\.?[0-9]+', clean_text)
        unit = clean_text[match.end():].strip() if match else None
        return number, unit or None
    except (ValueError, AttributeError):
        return None, text


def post_correct_ocr_candidates(candidates: List[Dict[str, Any]], logger: Optional[logging.Logger] = None) -> List[Dict[str, Any]]:
    """Statistical correction for OCR numbers using common sense and sibling values."""
    if not candidates:
        return candidates
        
    valid_nums = [c['number'] for c in candidates if c['number'] is not None]
    if len(valid_nums) < 2:
        return candidates
        
    median_val = float(np.median(valid_nums))
    if median_val == 0:
        non_zeros = [v for v in valid_nums if v > 0]
        if non_zeros:
            median_val = float(np.median(non_zeros))
        else:
            return candidates

    for item in candidates:
        if item['number'] is None:
            continue
        
        val = item['number']
        ratio = val / median_val if median_val != 0 else 0
        
        # Scenario 1: Missing decimal point (e.g. 1.0 identified as 10)
        # If ratio is very high (e.g. > 8x) and no decimal in text
        if ratio > 8.0 and ('.' not in str(item.get('text', ''))):
            # Try /10
            fix_10 = val / 10.0
            ratio_10 = fix_10 / median_val
            if 0.1 < ratio_10 < 10.0:
                if logger: logger.debug("OCR Correction: %s -> %.2f (ratio %.2f)", item['text'], fix_10, ratio)
                item['number'] = fix_10
                item['corrected'] = True
                continue
            
            # Try /100
            fix_100 = val / 100.0
            ratio_100 = fix_100 / median_val
            if 0.1 < ratio_100 < 10.0:
                if logger: logger.debug("OCR Correction: %s -> %.2f (ratio %.2f)", item['text'], fix_100, ratio)
                item['number'] = fix_100
                item['corrected'] = True
                continue
                
    return candidates


def map_ocr_center_to_model(
    bbox: Sequence[float],
    scale_enhance_xy: Tuple[float, float],
    pads: Sequence[int],
    target_size: Tuple[int, int],
    padded_size: Tuple[int, int]
) -> Tuple[float, float]:
    x1, y1, x2, y2 = bbox
    center_x = (x1 + x2) / 2.0
    center_y = (y1 + y2) / 2.0

    scale_enhance_x, scale_enhance_y = scale_enhance_xy
    raw_x = center_x / (scale_enhance_x or 1.0)
    raw_y = center_y / (scale_enhance_y or 1.0)

    pad_top, pad_bottom, pad_left, pad_right = pads
    padded_x = raw_x + pad_left
    padded_y = raw_y + pad_top

    padded_w, padded_h = padded_size[1], padded_size[0]
    target_w, target_h = target_size
    scale_final_x = target_w / padded_w if padded_w else 1.0
    scale_final_y = target_h / padded_h if padded_h else 1.0

    model_x = padded_x * scale_final_x
    model_y = padded_y * scale_final_y
    return model_x, model_y


def get_keypoint_candidates(keypoints: Dict[str, Any]) -> List[Tuple[float, float]]:
    candidates: List[Tuple[float, float]] = []
    if keypoints.get('start') is not None:
        candidates.append(tuple(keypoints['start']))
    if keypoints.get('end') is not None:
        candidates.append(tuple(keypoints['end']))
    for pt in keypoints.get('keypoints', []):
        candidates.append(tuple(pt))
    return candidates


def match_text_to_point(target_point: Tuple[float, float], reference_points: Sequence[Tuple[float, float]]) -> Optional[Tuple[float, float]]:
    if not reference_points:
        return None
    diffs = [np.linalg.norm(np.array(target_point) - np.array(p)) for p in reference_points]
    min_idx = int(np.argmin(diffs))
    if diffs[min_idx] < MATCH_DIST_THRESHOLD:
        return reference_points[min_idx]
    return None


def safe_divide(a: float, b: float, default: float = 1.0) -> float:
    return a / b if b else default


def fit_ellipse_from_keypoints(keypoints: Dict[str, Any]) -> Tuple[float, float, float, float, float]:
    candidates = get_keypoint_candidates(keypoints)
    if len(candidates) < 5:
        target_w, target_h = TARGET_RESOLUTION
        cx, cy = target_w / 2.0, target_h / 2.0
        radius = min(target_w, target_h) / 2.0 * 0.9
        return cx, cy, radius, radius, 0.0
    pts = np.array(candidates, dtype=np.float32)
    x = pts[:, 0]
    y = pts[:, 1]
    try:
        coeffs = fit_ellipse(x, y)
        params = cart_to_pol(coeffs)
        return params
    except Exception:
        target_w, target_h = TARGET_RESOLUTION
        cx, cy = target_w / 2.0, target_h / 2.0
        radius = min(target_w, target_h) / 2.0 * 0.9
        return cx, cy, radius, radius, 0.0


def compute_theta_zero(ellipse_params: Tuple[float, float, float, float, float],
                       keypoints: Dict[str, Any]) -> float:
    if keypoints.get('start') is not None:
        return get_polar_angle(tuple(keypoints['start']), ellipse_params)
    if keypoints.get('end') is not None:
        return get_polar_angle(tuple(keypoints['end']), ellipse_params)
    cx, cy = ellipse_params[:2]
    return get_polar_angle((cx, cy - ellipse_params[3]), ellipse_params)


def visualize_keypoints(image: np.ndarray, keypoints: Dict[str, Any]) -> np.ndarray:
    canvas = image.copy()
    colors = {'start': (0, 255, 0), 'keypoints': (0, 0, 255), 'end': (255, 0, 0)}
    if keypoints.get('start') is not None:
        x, y = int(round(keypoints['start'][0])), int(round(keypoints['start'][1]))
        cv2.circle(canvas, (x, y), 6, colors['start'], -1)
        cv2.putText(canvas, 'S', (x + 8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colors['start'], 2)
    if keypoints.get('end') is not None:
        x, y = int(round(keypoints['end'][0])), int(round(keypoints['end'][1]))
        cv2.circle(canvas, (x, y), 6, colors['end'], -1)
        cv2.putText(canvas, 'E', (x + 8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colors['end'], 2)
    for pt in keypoints.get('keypoints', []):
        x, y = int(round(pt[0])), int(round(pt[1]))
        cv2.circle(canvas, (x, y), 4, colors['keypoints'], -1)
    return canvas


def overlay_pointer_mask(base_image: np.ndarray, mask: np.ndarray) -> np.ndarray:
    overlay = base_image.copy()
    mask_color = np.zeros_like(base_image)
    mask_color[mask > 0] = (0, 255, 0)
    return cv2.addWeighted(overlay, 0.6, mask_color, 0.4, 0)


def save_debug_image(image: np.ndarray, path: Path) -> None:
    os.makedirs(path.parent, exist_ok=True)
    cv2.imwrite(str(path), image)


def visualize_line_fitting(angle_pairs, line_coeffs, angle_converter, output_path, needle_angle=None, inlier_mask=None):
    """可视化拟合过程，区分离群点"""
    if not angle_pairs:
        return
        
    plt.figure(figsize=(10, 6))
    
    # 转换所有点
    x_all = np.array([angle_converter.convert_angle(a) for a, n in angle_pairs])
    y_all = np.array([n for a, n in angle_pairs])
    
    # 绘制内点和离群点
    if inlier_mask is not None and len(inlier_mask) == len(x_all):
        plt.scatter(x_all[inlier_mask], y_all[inlier_mask], color='blue', label='Valid Points', alpha=0.8)
        if not np.all(inlier_mask):
            outlier_mask = ~inlier_mask
            plt.scatter(x_all[outlier_mask], y_all[outlier_mask], color='orange', label='Outliers (Ignored)', alpha=0.4)
    else:
        plt.scatter(x_all, y_all, color='blue', label='Points', alpha=0.8)
    
    # 绘制拟合直线
    if line_coeffs is not None:
        x_min, x_max = np.min(x_all) - 0.1, np.max(x_all) + 0.1
        x_fit = np.linspace(x_min, x_max, 100)
        y_fit = np.poly1d(line_coeffs)(x_fit)
        plt.plot(x_fit, y_fit, color='red', linewidth=2, label=f'Best Fit: y={line_coeffs[0]:.2f}x+{line_coeffs[1]:.2f}')
        
    # 如果有指针角度，画出来
    if needle_angle is not None:
        x_needle = angle_converter.convert_angle(needle_angle)
        y_reading = np.poly1d(line_coeffs)(x_needle)
        plt.scatter([x_needle], [y_reading], color='green', s=100, marker='*', label=f'Needle Reading: {y_reading:.2f}')
        plt.axvline(x=x_needle, color='green', linestyle='--', alpha=0.3)

    plt.xlabel('Converted Angle (rad)')
    plt.ylabel('Value')
    plt.title('Gauge Calibration Fit Visualization')
    plt.legend()
    plt.grid(True, linestyle=':', alpha=0.7)
    
    plt.savefig(str(output_path))
    plt.close()


class AtlasMeterPipeline:
    def __init__(self, args: argparse.Namespace, logger: logging.Logger):
        self.logger = logger
        self.args = args
        self.debug_root: Optional[Path] = None
        if args.debug:
            self.debug_root = Path(args.output) / 'debug'
        self.hdr_enhancer = HDREnhancer(model_path=args.hdr_model, device_id=args.device_id)
        self.ocr_recognizer = OCRRecognizer(model_path=args.ocr_model, device_id=args.device_id)
        self.keypoint_inferencer = AtlasKeypointInference(model_path=args.keypoint_model,
                                                         device_id=args.device_id)
        self.pointer_segmenter = PointerSegmenter(model_path=args.pointer_model, device_id=args.device_id)

    def close(self) -> None:
        try:
            self.keypoint_inferencer.cleanup()
        except Exception as exc:
            self.logger.debug('keypoint cleanup failed: %s', exc)
        del self.hdr_enhancer
        del self.ocr_recognizer
        del self.pointer_segmenter

    def process_image(self, detection: DetectionResult) -> Dict[str, Any]:
        result: Dict[str, Any] = {
            'image': str(detection.image_path),
            'detections': [],
            'errors': []
        }
        image = cv2.imread(str(detection.image_path))
        if image is None:
            msg = f'Unable to read {detection.image_path}'
            self.logger.error(msg)
            result['errors'].append(msg)
            return result
        boxes = detection.boxes
        det_time = detection.inference_time
        self.logger.info('Processing %s (%d boxes, %.2fms)', detection.image_path.name, len(boxes), det_time)
        annotated = image.copy()
        for idx, box in enumerate(boxes):
            gauge_result = self._process_gauge(image, box, idx, detection.image_path)
            result['detections'].append(gauge_result.__dict__)
            self._annotate_image(annotated, box, gauge_result)
        annotated_path = Path(self.args.output) / f'{detection.image_path.stem}_annotated.jpg'
        os.makedirs(annotated_path.parent, exist_ok=True)
        cv2.imwrite(str(annotated_path), annotated)
        result['annotated_image'] = str(annotated_path)
        return result

    def _process_gauge(self, image: np.ndarray, box: Sequence[float], idx: int,
                       image_path: Path) -> GaugeResult:
        gauge_result = GaugeResult(
            gauge_id=idx,
            box=[int(coord) for coord in box[:4]],
            confidence=float(box[4]) if len(box) > 4 else 0.0
        )
        try:
            crop_info = self._prepare_crop(image, box)
            if crop_info is None:
                raise ValueError('Crop area is empty')
            (raw_crop, cropped_resized, crop_meta) = crop_info
            
            # HDR 可选开关 (默认开启)
            use_hdr = getattr(self.args, 'use_hdr', True)
            if use_hdr:
                enhanced_crop = self.hdr_enhancer.enhance(raw_crop)
            else:
                enhanced_crop = raw_crop

            # Keypoints
            input_data, _ = self.keypoint_inferencer.preprocess(cropped_resized, use_hdr=False)
            heatmaps, _ = self.keypoint_inferencer.inference(input_data)
            keypoints = self.keypoint_inferencer.postprocess(heatmaps)
            gauge_result.metadata['keypoints'] = keypoints
            # Ellipse fitting
            ellipse = fit_ellipse_from_keypoints(keypoints)
            theta_zero = compute_theta_zero(ellipse, keypoints)
            # Pointer inference
            x_coords, y_coords, mask = self.pointer_segmenter.segment(
                cropped_resized, input_size=TARGET_RESOLUTION)
            if len(x_coords) == 0:
                raise ValueError('Pointer segmentation failed')
            needle_line_coeffs, _ = get_fitted_line(x_coords, y_coords)
            y_min, y_max = get_start_end_line(mask)
            x_start, x_end = cut_off_line([
                float(np.min(x_coords)), float(np.max(x_coords))
            ], y_min, y_max, needle_line_coeffs)
            intersection = get_line_ellipse_point(needle_line_coeffs, [x_start, x_end], ellipse)
            if intersection.size == 0:
                raise ValueError('Needle-ellipse intersection missing')
            intersection = np.asarray(intersection)
            if intersection.ndim == 2 and intersection.shape[0] >= 1:
                point = tuple(intersection[0].tolist())
            elif intersection.ndim == 1 and intersection.size == 2:
                point = tuple(intersection.tolist())
            else:
                raise ValueError('Cannot interpret needle-ellipse intersection')
            needle_theta = float(get_polar_angle(point, ellipse))
            gauge_result.angle = needle_theta
            
            # OCR
            _, ocr_candidates = self.ocr_recognizer.recognize(enhanced_crop)
            scale_enhance_xy = (
                safe_divide(float(enhanced_crop.shape[1]), float(raw_crop.shape[1])),
                safe_divide(float(enhanced_crop.shape[0]), float(raw_crop.shape[0]))
            )
            target_size = crop_meta['target_size']
            padded_size = crop_meta['padded_size']
            processed_candidates = self._process_ocr_candidates(
                ocr_candidates, keypoints, ellipse, scale_enhance_xy,
                crop_meta['pads'], target_size, padded_size
            )
            # Statistical correction for OCR results
            processed_candidates = post_correct_ocr_candidates(processed_candidates, self.logger)
            
            gauge_result.ocr_candidates = processed_candidates
            angle_pairs = [(float(c['angle']), float(c['number'])) for c in processed_candidates if c['angle'] is not None]
            if len(angle_pairs) < 2:
                raise ValueError('Not enough OCR data for fitting')
            
            line_coeffs, angle_converter, inlier_mask = angle_reading_fit_main(angle_pairs, theta_zero)
            gauge_result.metadata['fitted_line'] = [float(c) for c in line_coeffs]
            gauge_result.reading = float(np.poly1d(line_coeffs)(angle_converter.convert_angle(needle_theta)))
            gauge_result.unit = processed_candidates[0].get('unit') if processed_candidates else None
            
            # 保存拟合数据用于绘图 (in-memory only)
            gauge_result.fitting_data = {
                'angle_pairs': angle_pairs,
                'line_coeffs': line_coeffs,
                'angle_converter': angle_converter,
                'needle_angle': needle_theta,
                'inlier_mask': inlier_mask
            }

            # Debug dumps
            if self.debug_root:
                self._dump_debug(
                    image_path, idx, raw_crop, cropped_resized,
                    enhanced_crop, keypoints, mask, gauge_result,
                    ellipse_params=ellipse,
                    needle_line_coeffs=needle_line_coeffs,
                    intersection_point=point
                )
            
            # Important: Clear non-serializable objects before JSON dump
            gauge_result.fitting_data = {}
        except Exception as exc:
            gauge_result.status = 'failed'
            gauge_result.errors.append(str(exc))
            self.logger.warning('Gauge %d failed: %s', idx, exc)
        return gauge_result

    def _prepare_crop(self, image: np.ndarray, box: Sequence[float]):
        cropped_resized, meta = crop_and_resize_meter(image, box, target_size=TARGET_RESOLUTION)
        if cropped_resized is None:
            return None
        h, w = image.shape[:2]
        x1 = max(0, min(w, int(box[0])))
        y1 = max(0, min(h, int(box[1])))
        x2 = max(0, min(w, int(box[2])))
        y2 = max(0, min(h, int(box[3])))
        if x2 <= x1 or y2 <= y1:
            return None
        raw_crop = image[y1:y2, x1:x2]
        meta['target_size'] = TARGET_RESOLUTION
        return raw_crop, cropped_resized, meta

    def _process_ocr_candidates(self, candidates: List[Dict[str, Any]],
                                 keypoints: Dict[str, Any], ellipse: Tuple[float, float, float, float, float],
                                 scale_enhance_xy: Tuple[float, float], pads: Sequence[int],
                                 target_size: Tuple[int, int], padded_size: Tuple[int, int]) -> List[Dict[str, Any]]:
        processed = []
        ref_points = get_keypoint_candidates(keypoints)
        for item in candidates:
            number, unit = parse_number(item.get('text', ''))
            if number is None:
                continue
            center = map_ocr_center_to_model(item['bbox'], scale_enhance_xy, pads, target_size, padded_size)
            matched = match_text_to_point(center, ref_points)
            reference = matched if matched is not None else center
            angle = get_polar_angle(reference, ellipse)
            processed.append({
                'text': item.get('text'),
                'unit': unit,
                'number': number,
                'angle': angle,
                'center': center,
                'matched_point': matched
            })
        return processed

    def _dump_debug(self, image_path: Path, gauge_idx: int, raw_crop: np.ndarray,
                    resized: np.ndarray, enhanced: np.ndarray, keypoints: Dict[str, Any],
                    mask: np.ndarray, gauge_result: GaugeResult,
                    ellipse_params: Optional[Tuple] = None,
                    needle_line_coeffs: Optional[np.ndarray] = None,
                    intersection_point: Optional[Tuple] = None) -> None:
        debug_dir = self.debug_root / image_path.stem / f'gauge_{gauge_idx + 1}'
        os.makedirs(debug_dir, exist_ok=True)
        save_debug_image(raw_crop, debug_dir / 'raw_crop.jpg')
        save_debug_image(resized, debug_dir / 'resized.jpg')
        save_debug_image(enhanced, debug_dir / 'enhanced.jpg')

        # Create a comprehensive geometry debug image
        geo_vis = resized.copy()

        # 1. Draw Ellipse
        if ellipse_params:
            cx, cy, a, b, phi = ellipse_params
            cv2.ellipse(geo_vis, (int(cx), int(cy)), (int(a), int(b)),
                        int(np.degrees(phi)), 0, 360, (255, 0, 255), 2)

        # 2. Draw Keypoints
        geo_vis = visualize_keypoints(geo_vis, keypoints)

        # 3. Draw OCR matches
        for cand in gauge_result.ocr_candidates:
            cx, cy = map(int, cand['center'])
            num_str = f"{cand['number']}"
            cv2.putText(geo_vis, num_str, (cx, cy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
            if cand.get('matched_point') is not None:
                mx, my = map(int, cand['matched_point'])
                cv2.line(geo_vis, (cx, cy), (mx, my), (0, 255, 255), 1)
                cv2.circle(geo_vis, (mx, my), 3, (0, 255, 255), -1)

        # 4. Draw Pointer Line and Intersection
        if ellipse_params and needle_line_coeffs is not None and intersection_point:
            cx, cy = ellipse_params[0], ellipse_params[1]
            ix, iy = map(int, intersection_point)
            # Draw line from center to intersection
            cv2.line(geo_vis, (int(cx), int(cy)), (ix, iy), (0, 0, 255), 2)
            cv2.circle(geo_vis, (ix, iy), 6, (0, 0, 255), -1)

        # 5. Overlay Mask (partially)
        mask_overlay = overlay_pointer_mask(resized, mask)
        geo_vis = cv2.addWeighted(geo_vis, 0.7, mask_overlay, 0.3, 0)

        # 6. Add Readout and Fit Info
        info_y = 30
        if gauge_result.reading is not None:
            cv2.putText(geo_vis, f"Reading: {gauge_result.reading:.2f} {gauge_result.unit or ''}",
                        (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            info_y += 30

        if 'fitted_line' in gauge_result.metadata:
            coeffs = gauge_result.metadata['fitted_line']
            fit_text = f"Fit: y = {coeffs[0]:.4f}x + {coeffs[1]:.4f}"
            cv2.putText(geo_vis, fit_text, (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        save_debug_image(geo_vis, debug_dir / 'comprehensive_debug.jpg')

        # 7. 可视化拟合结果
        if gauge_result.fitting_data:
            fit_plot_path = debug_dir / 'line_fitting.jpg'
            visualize_line_fitting(
                gauge_result.fitting_data['angle_pairs'],
                gauge_result.fitting_data['line_coeffs'],
                gauge_result.fitting_data['angle_converter'],
                fit_plot_path,
                needle_angle=gauge_result.fitting_data['needle_angle'],
                inlier_mask=gauge_result.fitting_data.get('inlier_mask')
            )

        # Keep original single-purpose debug images for backward compatibility
        kp_vis = visualize_keypoints(resized, keypoints)
        save_debug_image(kp_vis, debug_dir / 'keypoints.jpg')
        overlay = overlay_pointer_mask(resized, mask)
        save_debug_image(overlay, debug_dir / 'pointer.jpg')
        if gauge_result.ocr_candidates:
            ocr_vis = resized.copy()
            for cand in gauge_result.ocr_candidates:
                cx, cy = map(int, cand['center'])
                cv2.putText(ocr_vis, f"{cand['number']}", (cx, cy),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            save_debug_image(ocr_vis, debug_dir / 'ocr.pairs.jpg')

    def _annotate_image(self, annotated: np.ndarray, box: Sequence[float], gauge_result: GaugeResult) -> None:
        x1, y1, x2, y2 = [int(v) for v in box[:4]]
        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
        label = f"Meter {gauge_result.gauge_id + 1}: {gauge_result.reading:.2f}" if gauge_result.reading is not None else "Meter N/A"
        cv2.putText(annotated, label, (x1, max(y1 - 10, 0)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Atlas 仪表处理 Pipeline')
    parser.add_argument('--input', required=True, help='图像文件或图像目录')
    parser.add_argument('--output', default=str(BASE_DIR / 'pipeline_result'), help='结果输出目录')
    parser.add_argument('--debug', action='store_true', help='保存中间调试结果并记录日志')
    parser.add_argument('--meter-model', default=str(BASE_DIR / 'models_om' / 'meter_detect.om'),
                        help='meter_detect OM 模型路径')
    parser.add_argument('--hdr-model', default=str(BASE_DIR / 'models_om' / 'image_HDR_enhance.om'),
                        help='HDR 模型路径')
    parser.add_argument('--ocr-model', default=str(BASE_DIR / 'models_om' / 'ctpn.om'),
                        help='OCR 模型文件（ctpn.om 所在目录会推导 svtr.om）')
    parser.add_argument('--keypoint-model', default=str(BASE_DIR / 'models_om' / 'keypoint_detect.om'),
                        help='keypoint_detect OM 模型路径')
    parser.add_argument('--pointer-model', default=str(BASE_DIR / 'models_om' / 'pointer_seg.om'),
                        help='pointer_seg OM 模型路径')
    parser.add_argument('--device-id', type=int, default=0, help='Ascend 设备 ID')
    parser.add_argument('--use-hdr', action='store_true', default=True, help='使用 HDR 增强 (默认开启)')
    parser.add_argument('--no-hdr', action='store_false', dest='use_hdr', help='禁用 HDR 增强')
    parser.add_argument('--confidence', type=float, default=0.25, help='meter detection confidence threshold')
    parser.add_argument('--iou-threshold', type=float, default=0.45, help='meter detection IoU threshold')
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)
    logger = setup_logger(args.debug, output_dir)
    image_paths = list_image_files(Path(args.input))
    if not image_paths:
        logger.error('No images found at %s', args.input)
        return
    
    # Keep ACL alive for the entire duration of main()
    ensure_acl(args.device_id)
    try:
        detector = AtlasMeterDetector(
            model_path=args.meter_model,
            device_id=args.device_id,
            conf_thres=args.confidence,
            iou_thres=args.iou_threshold
        )
        detection_results: List[DetectionResult] = []
        try:
            detection_results = run_meter_detection(detector, image_paths, logger)
        finally:
            detector.release()
            detector = None
            gc.collect()
            time.sleep(0.1)

        pipeline: Optional[AtlasMeterPipeline] = None
        try:
            pipeline = AtlasMeterPipeline(args, logger)
            results: List[Dict[str, Any]] = []
            for detection in detection_results:
                image_result = pipeline.process_image(detection)
                results.append(image_result)
            with open(output_dir / 'results.json', 'w', encoding='utf-8') as handle:
                json.dump(results, handle, ensure_ascii=False, indent=2)
            logger.info('Pipeline finished. Results written to %s', output_dir / 'results.json')
        finally:
            if pipeline is not None:
                pipeline.close()
    finally:
        release_acl()


if __name__ == '__main__':
    main()
