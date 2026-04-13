#!/usr/bin/env python3
"""
图像预处理模块 - 纯 numpy/opencv 实现
用于 Atlas 板端的仪表检测预处理

包含功能:
1. letterbox: YOLOv5 风格的图像缩放和填充
2. pad_image_to_square: 将图像填充为正方形
3. 图像归一化和格式转换
"""

import numpy as np
import cv2


def letterbox(im, new_shape=(640, 640), color=(114, 114, 114), auto=False, 
              scale_fill=False, scaleup=True, stride=32):
    """
    YOLOv5 letterbox 预处理 - 纯 numpy/opencv 实现
    
    将图像调整大小并填充以满足 stride 约束
    
    Args:
        im: 输入图像 (HWC, BGR)
        new_shape: 目标尺寸 (height, width) 或 int
        color: 填充颜色
        auto: 是否自动计算最小矩形
        scale_fill: 是否拉伸填充
        scaleup: 是否允许放大
        stride: 步幅约束
        
    Returns:
        im: 处理后的图像
        ratio: 缩放比例 (w_ratio, h_ratio)
        (dw, dh): 填充大小
    """
    shape = im.shape[:2]  # 当前形状 [height, width]
    
    if isinstance(new_shape, int):
        new_shape = (new_shape, new_shape)
    
    # 计算缩放比例
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    if not scaleup:  # 只缩小，不放大
        r = min(r, 1.0)
    
    # 计算填充
    ratio = r, r
    new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))  # (width, height)
    dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]  # 填充大小
    
    if auto:  # 最小矩形
        dw, dh = np.mod(dw, stride), np.mod(dh, stride)
    elif scale_fill:  # 拉伸
        dw, dh = 0.0, 0.0
        new_unpad = (new_shape[1], new_shape[0])
        ratio = new_shape[1] / shape[1], new_shape[0] / shape[0]
    
    dw /= 2  # 两侧填充
    dh /= 2
    
    if shape[::-1] != new_unpad:  # resize
        im = cv2.resize(im, new_unpad, interpolation=cv2.INTER_LINEAR)
    
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    im = cv2.copyMakeBorder(im, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    
    return im, ratio, (dw, dh)


def pad_image_to_square(img, pad_color=(0, 0, 0)):
    """
    将图像填充为正方形 (用于仪表 crop 后处理)
    
    Args:
        img: 输入图像 (HWC)
        pad_color: 填充颜色
        
    Returns:
        new_img: 填充后的正方形图像
        pads: (top, bottom, left, right) 填充大小
    """
    h, w = img.shape[:2]
    
    if h == w:
        return img, (0, 0, 0, 0)
    
    if h > w:
        delta = h - w
        left, right = delta // 2, delta - (delta // 2)
        top = bottom = 0
    else:
        delta = w - h
        top, bottom = delta // 2, delta - (delta // 2)
        left = right = 0
    
    new_img = cv2.copyMakeBorder(img, top, bottom, left, right, 
                                  cv2.BORDER_CONSTANT, value=pad_color)
    return new_img, (top, bottom, left, right)


def preprocess_for_detection(img, img_size=640):
    """
    YOLOv5 检测预处理完整流程
    
    Args:
        img: 输入图像 (HWC, BGR, uint8)
        img_size: 目标尺寸
        
    Returns:
        preprocessed: 预处理后的数据 (NCHW, float32, 0-1)
        letterbox_info: (ratio, (dw, dh)) 用于后处理坐标还原
        original_shape: 原始图像形状
    """
    original_shape = img.shape[:2]  # (H, W)
    
    # Letterbox
    img_lb, ratio, (dw, dh) = letterbox(img, new_shape=img_size, auto=False)
    
    # BGR -> RGB
    img_rgb = cv2.cvtColor(img_lb, cv2.COLOR_BGR2RGB)
    
    # HWC -> CHW
    img_chw = img_rgb.transpose(2, 0, 1)
    
    # 归一化到 [0, 1]
    img_norm = img_chw.astype(np.float32) / 255.0
    
    # 增加 batch 维度: CHW -> NCHW
    img_batch = np.expand_dims(img_norm, axis=0)
    
    # 确保内存连续
    img_batch = np.ascontiguousarray(img_batch)
    
    letterbox_info = (ratio, (dw, dh))
    
    return img_batch, letterbox_info, original_shape


def crop_and_resize_meter(img, box, target_size=(448, 448)):
    """
    裁剪检测到的仪表区域并调整大小
    
    Args:
        img: 原始图像 (HWC, BGR)
        box: 检测框 [x1, y1, x2, y2]
        target_size: 目标尺寸 (width, height)
        
    Returns:
        cropped_resized: 处理后的图像
        crop_info: 裁剪信息 dict
    """
    h_orig, w_orig = img.shape[:2]
    x1, y1, x2, y2 = box[:4]
    
    # 裁剪坐标约束
    cx1 = max(0, int(x1))
    cy1 = max(0, int(y1))
    cx2 = min(w_orig, int(x2))
    cy2 = min(h_orig, int(y2))
    
    # 裁剪
    raw_crop = img[cy1:cy2, cx1:cx2]
    
    if raw_crop.size == 0:
        return None, None
    
    # Padding 为正方形
    padded_img, pads = pad_image_to_square(raw_crop)
    
    # Resize 到目标尺寸
    resized_img = cv2.resize(padded_img, target_size, interpolation=cv2.INTER_CUBIC)
    
    crop_info = {
        'original_box': [cx1, cy1, cx2, cy2],
        'crop_size': (cy2 - cy1, cx2 - cx1),  # (H, W)
        'padded_size': padded_img.shape[:2],
        'pads': pads,  # (top, bottom, left, right)
        'target_size': target_size
    }
    
    return resized_img, crop_info


def preprocess_for_keypoint(img, target_size=(448, 448), use_hdr=True):
    """
    关键点检测预处理 (与原 pipeline 一致)
    
    Args:
        img: 输入图像 (HWC, BGR)
        target_size: 目标尺寸 (width, height)
        use_hdr: 是否使用 HDR 增强 (CLAHE)
        
    Returns:
        preprocessed: 预处理后的数据 (NCHW, float32, 0-1)
        original_img: 原始图像副本
    """
    original_img = img.copy()
    
    # HDR 增强 (CLAHE)
    if use_hdr:
        lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        lab[:, :, 0] = clahe.apply(lab[:, :, 0])
        img = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
    
    # Resize
    resized = cv2.resize(img, target_size, interpolation=cv2.INTER_CUBIC)
    
    # BGR -> RGB
    rgb_img = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
    
    # 归一化到 [0, 1]
    normalized = rgb_img.astype(np.float32) / 255.0
    
    # HWC -> CHW
    chw_img = normalized.transpose(2, 0, 1)
    
    # 增加 batch 维度: CHW -> NCHW
    input_data = np.expand_dims(chw_img, axis=0)
    
    # 确保内存连续
    input_data = np.ascontiguousarray(input_data)
    
    return input_data, original_img


# ============================================================
# 测试函数
# ============================================================
if __name__ == "__main__":
    import os
    
    print("=" * 60)
    print("预处理模块测试")
    print("=" * 60)
    
    # 创建测试图像
    test_img = np.random.randint(0, 255, (480, 640, 3), dtype=np.uint8)
    print(f"测试图像形状: {test_img.shape}")
    
    # 测试 letterbox
    print("\n1. 测试 letterbox:")
    lb_img, ratio, (dw, dh) = letterbox(test_img, new_shape=640)
    print(f"   输出形状: {lb_img.shape}")
    print(f"   缩放比例: {ratio}")
    print(f"   填充大小: dw={dw}, dh={dh}")
    
    # 测试 pad_image_to_square
    print("\n2. 测试 pad_image_to_square:")
    rect_img = np.random.randint(0, 255, (300, 200, 3), dtype=np.uint8)
    sq_img, pads = pad_image_to_square(rect_img)
    print(f"   输入形状: {rect_img.shape}")
    print(f"   输出形状: {sq_img.shape}")
    print(f"   填充: top={pads[0]}, bottom={pads[1]}, left={pads[2]}, right={pads[3]}")
    
    # 测试检测预处理
    print("\n3. 测试 preprocess_for_detection:")
    preprocessed, lb_info, orig_shape = preprocess_for_detection(test_img, img_size=640)
    print(f"   输出形状: {preprocessed.shape}")
    print(f"   数据类型: {preprocessed.dtype}")
    print(f"   值范围: [{preprocessed.min():.3f}, {preprocessed.max():.3f}]")
    
    # 测试关键点预处理
    print("\n4. 测试 preprocess_for_keypoint:")
    kp_input, _ = preprocess_for_keypoint(test_img, target_size=(448, 448), use_hdr=True)
    print(f"   输出形状: {kp_input.shape}")
    print(f"   数据类型: {kp_input.dtype}")
    print(f"   值范围: [{kp_input.min():.3f}, {kp_input.max():.3f}]")
    
    print("\n✅ 所有测试通过!")
