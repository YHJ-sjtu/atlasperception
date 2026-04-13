import argparse
import os
import numpy as np
import cv2
import acl
from scipy import odr
from ais_bench.infer.interface import InferSession
from acl_manager import ensure_acl, release_acl

def preprocess_image(image, input_size=(448, 448)):
    """
    OM模型前处理：Resize -> BGR转RGB -> 归一化 -> HWC转NCHW
    """
    original_shape = image.shape[:2]
    img_resized = cv2.resize(image, input_size)
    img_rgb = cv2.cvtColor(img_resized, cv2.COLOR_BGR2RGB)
    img_normalized = img_rgb.astype(np.float32) / 255.0
    img_chw = img_normalized.transpose(2, 0, 1)
    img_nchw = np.expand_dims(img_chw, axis=0)
    return np.ascontiguousarray(img_nchw), original_shape

def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))

def postprocess_yolov8_seg(preds, protos, original_shape, input_size=(448, 448), conf_thres=0.5):
    """
    YOLOv8-seg 后处理，包含 BBox 裁剪和最大连通域过滤，彻底消除噪点
    """
    preds = preds[0].T  # 去除batch维度并转置 [4116, 37] 

    # 1. 获取置信度最高的预测结果
    confidences = preds[:, 4]
    max_conf_idx = np.argmax(confidences)
    max_conf = confidences[max_conf_idx]

    if max_conf < conf_thres:
        return np.zeros(original_shape, dtype=np.uint8)

    best_pred = preds[max_conf_idx]

    # 2. 获取对应的 mask 系数并生成基础 Mask
    mask_coeffs = best_pred[5:]
    _, c, mh, mw = protos.shape
    protos_flat = protos[0].reshape(c, -1)
    mask = mask_coeffs @ protos_flat
    
    mask = sigmoid(mask)
    mask = mask.reshape(mh, mw)
    mask = (mask > 0.5).astype(np.uint8)

    # Resize 回原图大小
    mask_resized = cv2.resize(mask, (original_shape[1], original_shape[0]), interpolation=cv2.INTER_NEAREST)

    # ================= 新增逻辑 1：BBox 裁剪 =================
    # YOLOv8 的 box 是基于 input_size (448) 的 [cx, cy, w, h]
    cx, cy, w, h = best_pred[:4]
    
    # 转换为原图尺度上的 [x1, y1, x2, y2]
    rx = original_shape[1] / input_size[1]
    ry = original_shape[0] / input_size[0]
    
    x1 = int((cx - w / 2) * rx)
    y1 = int((cy - h / 2) * ry)
    x2 = int((cx + w / 2) * rx)
    y2 = int((cy + h / 2) * ry)

    # 边界保护
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(original_shape[1], x2), min(original_shape[0], y2)

    # 创建一个全黑的底图，只把 BBox 范围内的 Mask 复制过去
    clean_mask = np.zeros_like(mask_resized)
    clean_mask[y1:y2, x1:x2] = mask_resized[y1:y2, x1:x2]

    # ================= 新增逻辑 2：最大连通域过滤 =================
    # 如果 BBox 内部还有噪点，只保留最大的那一块 (即指针本身)
    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(clean_mask, connectivity=8)
    if num_labels > 1:
        # stats[0] 是背景，所以从 1 开始找最大的区域
        max_label = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        clean_mask = (labels == max_label).astype(np.uint8)

    return clean_mask

def segment_gauge_needle_om(image, model_path, input_size=(448, 448), device_id=0):
    """
    使用昇腾 OM 模型获取分割 Mask (仅供兼容性使用，推荐使用 PointerSegmenter)
    """
    segmenter = PointerSegmenter(model_path, device_id)
    return segmenter.segment(image, input_size)

class PointerSegmenter:
    def __init__(self, model_path, device_id=0):
        self.device_id = device_id
        self.model_path = model_path
        ensure_acl(device_id)
        self.session = InferSession(device_id=device_id, model_path=model_path)
        # 捕获当前使用的 Context
        self.context, ret = acl.rt.get_context()
        if ret != 0:
            self.context = None
    
    def segment(self, image, input_size=(448, 448)):
        if self.context:
            acl.rt.set_context(self.context)
        input_tensor, original_shape = preprocess_image(image, input_size=input_size)
        outputs = self.session.infer([input_tensor])

        # 确定 preds 和 protos 的顺序
        if outputs[0].ndim == 4: 
            protos, preds = outputs[0], outputs[1]
        else:
            preds, protos = outputs[0], outputs[1]

        needle_mask_resized = postprocess_yolov8_seg(preds, protos, original_shape, input_size=input_size)
        y_coords, x_coords = np.where(needle_mask_resized)

        return x_coords, y_coords, needle_mask_resized

    def __del__(self):
        try:
            # 释放时不需要设置 context，直接减少引用计数
            release_acl()
        except Exception:
            pass

# --- 线性回归与截断函数 ---
def get_fitted_line(x_coords, y_coords):
    odr_model = odr.Model(linear)
    data = odr.Data(x_coords, y_coords)
    ordinal_distance_reg = odr.ODR(data, odr_model, beta0=[0.2, 1.], maxit=600)
    out = ordinal_distance_reg.run()
    return out.beta, out.res_var

def linear(B, x):
    return B[0] * x + B[1]

def get_start_end_line(needle_mask):
    y_coords, _ = np.where(needle_mask)
    return np.min(y_coords), np.max(y_coords)

def cut_off_line(x, y_min, y_max, line_coeffs):
    line = np.poly1d(line_coeffs)
    y = line(x)
    _cut_off(x, y, y_min, y_max, line_coeffs, 0)
    _cut_off(x, y, y_min, y_max, line_coeffs, 1)
    return x[0], x[1]

def _cut_off(x, y, y_min, y_max, line_coeffs, i):
    if y[i] > y_max:
        y[i] = y_max
        x[i] = 1 / line_coeffs[0] * (y_max - line_coeffs[1])
    if y[i] < y_min:
        y[i] = y_min
        x[i] = 1 / line_coeffs[0] * (y_min - line_coeffs[1])

# --- 命令行调用逻辑 ---
def main():
    parser = argparse.ArgumentParser(description='YOLOv8 Segmentation OM Inference')
    parser.add_argument('--om', type=str, required=True, help='Path to the .om model')
    parser.add_argument('--image', type=str, required=True, help='Path to the input image')
    parser.add_argument('--size', type=int, default=448, help='Input size for the model (e.g., 448)')
    parser.add_argument('--output', type=str, required=True, help='Directory to save output results')

    args = parser.parse_args()

    # 1. 创建输出目录
    os.makedirs(args.output, exist_ok=True)

    # 2. 读取图片
    img = cv2.imread(args.image)
    if img is None:
        print(f"Error: Could not read image from {args.image}")
        return

    print(f"Running inference on {args.image} using {args.om} with input size {args.size}x{args.size}...")

    # 3. 执行推理 (传入动态大小)
    x_coords, y_coords, mask = segment_gauge_needle_om(
        img, 
        model_path=args.om, 
        input_size=(args.size, args.size)
    )

    # 4. 后续计算与画图保存
    if len(x_coords) > 0:
        # --- 优化后的拟合算法 (使用 OpenCV) ---
        # 组合 x 和 y 坐标点
        points = np.column_stack((x_coords, y_coords)).astype(np.float32)

        # cv2.fitLine 输出: [vx, vy, x0, y0] (方向向量和线上任意一点)
        [vx, vy, x0, y0] = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01)

        # 获取 mask 的上下边界作为绘制起止范围
        y_min, y_max = np.min(y_coords), np.max(y_coords)

        # 防止分母为0 (处理极其接近水平的线)
        if abs(vy[0]) > 1e-6:
            # 利用方向向量，根据 y_min 和 y_max 计算正确的 x
            x_start = x0[0] + (y_min - y0[0]) * (vx[0] / vy[0])
            x_end   = x0[0] + (y_max - y0[0]) * (vx[0] / vy[0])
            pt1 = (int(x_start), int(y_min))
            pt2 = (int(x_end), int(y_max))
        else:
            # 如果是水平线，则使用 x 的边界
            x_min, x_max = np.min(x_coords), np.max(x_coords)
            pt1 = (int(x_min), int(y0[0]))
            pt2 = (int(x_max), int(y0[0]))

        print(f"Pointer Vector: ({vx[0]:.4f}, {vy[0]:.4f}) through point ({x0[0]:.4f}, {y0[0]:.4f})")

        # --- 绘制结果 ---
        vis_img = img.copy()
        mask_bgr = np.zeros_like(img)
        mask_bgr[mask > 0] = [0, 255, 0] # 绿色 Mask
        vis_img = cv2.addWeighted(vis_img, 0.7, mask_bgr, 0.3, 0)

        # 绘制红色拟合线 (正确匹配起止点)
        cv2.line(vis_img, pt1, pt2, (0, 0, 255), 2)

        # 保存结果
        base_name = os.path.basename(args.image)
        save_path = os.path.join(args.output, f"pointer_seg_result_{base_name}")
        cv2.imwrite(save_path, vis_img)
        print(f"Result successfully saved to: {save_path}")
    else:
        print("No pointer detected in the image.")

if __name__ == "__main__":
    main()