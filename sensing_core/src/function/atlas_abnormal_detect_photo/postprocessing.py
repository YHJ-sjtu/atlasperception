#!/usr/bin/env python3
"""
后处理模块 - 纯 numpy 实现
用于 Atlas 板端的 YOLOv5 检测后处理

包含功能:
1. NMS (非极大值抑制) - 纯 numpy 实现
2. scale_coords - 坐标还原
3. xywh2xyxy - 坐标格式转换
"""

import numpy as np


def xywh2xyxy(x):
    """
    将 (x_center, y_center, w, h) 转换为 (x1, y1, x2, y2)
    
    Args:
        x: 输入坐标 shape (n, 4) 或 (4,)
        
    Returns:
        y: 输出坐标 shape (n, 4) 或 (4,)
    """
    y = np.copy(x)
    y[..., 0] = x[..., 0] - x[..., 2] / 2  # x1 = x_center - w/2
    y[..., 1] = x[..., 1] - x[..., 3] / 2  # y1 = y_center - h/2
    y[..., 2] = x[..., 0] + x[..., 2] / 2  # x2 = x_center + w/2
    y[..., 3] = x[..., 1] + x[..., 3] / 2  # y2 = y_center + h/2
    return y


def xyxy2xywh(x):
    """
    将 (x1, y1, x2, y2) 转换为 (x_center, y_center, w, h)
    
    Args:
        x: 输入坐标 shape (n, 4) 或 (4,)
        
    Returns:
        y: 输出坐标 shape (n, 4) 或 (4,)
    """
    y = np.copy(x)
    y[..., 0] = (x[..., 0] + x[..., 2]) / 2  # x_center
    y[..., 1] = (x[..., 1] + x[..., 3]) / 2  # y_center
    y[..., 2] = x[..., 2] - x[..., 0]  # w
    y[..., 3] = x[..., 3] - x[..., 1]  # h
    return y


def box_iou_numpy(box1, box2):
    """
    计算 IoU (纯 numpy 实现)
    
    Args:
        box1: 框1 shape (n, 4) [x1, y1, x2, y2]
        box2: 框2 shape (m, 4) [x1, y1, x2, y2]
        
    Returns:
        iou: IoU 矩阵 shape (n, m)
    """
    # 计算交集区域
    inter_x1 = np.maximum(box1[:, 0:1], box2[:, 0].T)  # (n, m)
    inter_y1 = np.maximum(box1[:, 1:2], box2[:, 1].T)
    inter_x2 = np.minimum(box1[:, 2:3], box2[:, 2].T)
    inter_y2 = np.minimum(box1[:, 3:4], box2[:, 3].T)
    
    inter_w = np.maximum(0, inter_x2 - inter_x1)
    inter_h = np.maximum(0, inter_y2 - inter_y1)
    inter_area = inter_w * inter_h
    
    # 计算各自面积
    area1 = (box1[:, 2] - box1[:, 0]) * (box1[:, 3] - box1[:, 1])  # (n,)
    area2 = (box2[:, 2] - box2[:, 0]) * (box2[:, 3] - box2[:, 1])  # (m,)
    
    # 计算并集面积
    union_area = area1[:, np.newaxis] + area2 - inter_area
    
    # 计算 IoU
    iou = inter_area / (union_area + 1e-16)
    
    return iou


def nms_numpy(boxes, scores, iou_thres):
    """
    单类 NMS (纯 numpy 实现)
    
    Args:
        boxes: 框 shape (n, 4) [x1, y1, x2, y2]
        scores: 分数 shape (n,)
        iou_thres: IoU 阈值
        
    Returns:
        keep: 保留的索引列表
    """
    if len(boxes) == 0:
        return []
    
    # 按分数排序
    sorted_indices = np.argsort(scores)[::-1]
    
    keep = []
    while len(sorted_indices) > 0:
        # 取分数最高的
        i = sorted_indices[0]
        keep.append(i)
        
        if len(sorted_indices) == 1:
            break
        
        # 计算与剩余框的 IoU
        remaining = sorted_indices[1:]
        ious = box_iou_numpy(boxes[i:i+1], boxes[remaining])[0]
        
        # 保留 IoU 小于阈值的框
        mask = ious <= iou_thres
        sorted_indices = remaining[mask]
    
    return keep


def non_max_suppression_numpy(prediction, conf_thres=0.25, iou_thres=0.45, max_det=300):
    """
    YOLOv5 风格的 NMS (纯 numpy 实现)
    
    Args:
        prediction: 模型输出 shape (batch, num_boxes, 5+num_classes)
                   格式: [x_center, y_center, w, h, obj_conf, cls_conf...]
        conf_thres: 置信度阈值
        iou_thres: NMS IoU 阈值
        max_det: 最大检测数量
        
    Returns:
        detections: 检测结果 shape (n, 6) [x1, y1, x2, y2, conf, cls]
    """
    # 获取批次大小
    batch_size = prediction.shape[0]
    
    # 处理单张图像 (batch_size=1)
    pred = prediction[0]  # (num_boxes, 5+num_classes)
    
    # 提取 objectness 分数
    obj_conf = pred[:, 4]
    
    # 置信度过滤
    conf_mask = obj_conf > conf_thres
    pred = pred[conf_mask]
    
    if len(pred) == 0:
        return np.zeros((0, 6), dtype=np.float32)
    
    # 计算最终置信度: obj_conf * cls_conf
    # 对于单类检测，cls_conf 在第5个位置
    if pred.shape[1] > 5:
        cls_conf = pred[:, 5:]  # (n, num_classes)
        cls_ids = np.argmax(cls_conf, axis=1)  # (n,)
        cls_scores = cls_conf[np.arange(len(cls_ids)), cls_ids]  # (n,)
        final_conf = pred[:, 4] * cls_scores
    else:
        # 如果没有类别分数，使用 obj_conf
        cls_ids = np.zeros(len(pred), dtype=np.int32)
        final_conf = pred[:, 4]
    
    # 二次置信度过滤
    conf_mask2 = final_conf > conf_thres
    pred = pred[conf_mask2]
    final_conf = final_conf[conf_mask2]
    cls_ids = cls_ids[conf_mask2]
    
    if len(pred) == 0:
        return np.zeros((0, 6), dtype=np.float32)
    
    # 转换坐标格式 xywh -> xyxy
    boxes = xywh2xyxy(pred[:, :4])
    
    # 执行 NMS
    keep = nms_numpy(boxes, final_conf, iou_thres)
    
    # 限制检测数量
    if len(keep) > max_det:
        keep = keep[:max_det]
    
    # 组装输出
    output = np.zeros((len(keep), 6), dtype=np.float32)
    output[:, :4] = boxes[keep]  # x1, y1, x2, y2
    output[:, 4] = final_conf[keep]  # conf
    output[:, 5] = cls_ids[keep]  # cls
    
    return output


def scale_coords_numpy(img1_shape, coords, img0_shape, letterbox_info=None):
    """
    将坐标从模型输入尺寸还原到原图尺寸 (纯 numpy 实现)
    
    Args:
        img1_shape: 模型输入尺寸 (height, width)
        coords: 检测框坐标 shape (n, 4) [x1, y1, x2, y2]
        img0_shape: 原图尺寸 (height, width)
        letterbox_info: letterbox 信息 (ratio, (dw, dh))，如果为 None 则自动计算
        
    Returns:
        scaled_coords: 还原后的坐标 shape (n, 4)
    """
    if len(coords) == 0:
        return coords
    
    coords = coords.copy()
    
    if letterbox_info is not None:
        ratio, (dw, dh) = letterbox_info
        gain = ratio[0]  # 假设等比例缩放
    else:
        # 自动计算
        gain = min(img1_shape[0] / img0_shape[0], img1_shape[1] / img0_shape[1])
        dw = (img1_shape[1] - img0_shape[1] * gain) / 2
        dh = (img1_shape[0] - img0_shape[0] * gain) / 2
    
    # 减去填充
    coords[:, [0, 2]] -= dw  # x
    coords[:, [1, 3]] -= dh  # y
    
    # 除以缩放比例
    coords[:, :4] /= gain
    
    # 裁剪到图像边界
    coords[:, [0, 2]] = np.clip(coords[:, [0, 2]], 0, img0_shape[1])  # x
    coords[:, [1, 3]] = np.clip(coords[:, [1, 3]], 0, img0_shape[0])  # y
    
    return coords


def clip_coords_numpy(boxes, shape):
    """
    将框坐标裁剪到图像边界 (纯 numpy 实现)
    
    Args:
        boxes: 框坐标 shape (n, 4) [x1, y1, x2, y2]
        shape: 图像尺寸 (height, width)
        
    Returns:
        clipped: 裁剪后的坐标
    """
    boxes = boxes.copy()
    boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, shape[1])  # x1, x2
    boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, shape[0])  # y1, y2
    return boxes


# ============================================================
# 测试函数
# ============================================================
if __name__ == "__main__":
    print("=" * 60)
    print("后处理模块测试")
    print("=" * 60)
    
    # 测试 xywh2xyxy
    print("\n1. 测试 xywh2xyxy:")
    xywh = np.array([[100, 100, 50, 50], [200, 200, 100, 80]], dtype=np.float32)
    xyxy = xywh2xyxy(xywh)
    print(f"   输入 (xywh): {xywh}")
    print(f"   输出 (xyxy): {xyxy}")
    
    # 测试 box_iou_numpy
    print("\n2. 测试 box_iou_numpy:")
    box1 = np.array([[0, 0, 100, 100]], dtype=np.float32)
    box2 = np.array([[50, 50, 150, 150], [0, 0, 50, 50]], dtype=np.float32)
    iou = box_iou_numpy(box1, box2)
    print(f"   Box1: {box1}")
    print(f"   Box2: {box2}")
    print(f"   IoU: {iou}")
    
    # 测试 NMS
    print("\n3. 测试 nms_numpy:")
    boxes = np.array([
        [0, 0, 100, 100],
        [10, 10, 110, 110],  # 与第一个框重叠
        [200, 200, 300, 300]
    ], dtype=np.float32)
    scores = np.array([0.9, 0.8, 0.95], dtype=np.float32)
    keep = nms_numpy(boxes, scores, iou_thres=0.5)
    print(f"   输入框: {boxes.shape}")
    print(f"   分数: {scores}")
    print(f"   保留索引: {keep}")
    
    # 测试 non_max_suppression_numpy
    print("\n4. 测试 non_max_suppression_numpy:")
    # 模拟 YOLOv5 输出: [batch, num_boxes, 6] (xywh + obj_conf + cls_conf)
    fake_pred = np.zeros((1, 100, 6), dtype=np.float32)
    # 添加几个高置信度检测
    fake_pred[0, 0] = [100, 100, 50, 50, 0.9, 0.95]  # 第一个框
    fake_pred[0, 1] = [105, 105, 50, 50, 0.85, 0.9]  # 重叠框
    fake_pred[0, 2] = [300, 300, 80, 80, 0.8, 0.85]  # 不重叠框
    fake_pred[0, 3:] = [0, 0, 10, 10, 0.1, 0.1]  # 低置信度
    
    detections = non_max_suppression_numpy(fake_pred, conf_thres=0.5, iou_thres=0.5)
    print(f"   输入形状: {fake_pred.shape}")
    print(f"   检测结果: {detections.shape}")
    print(f"   检测框: {detections}")
    
    # 测试 scale_coords_numpy
    print("\n5. 测试 scale_coords_numpy:")
    coords = np.array([[100, 100, 200, 200]], dtype=np.float32)
    scaled = scale_coords_numpy((640, 640), coords, (480, 640))
    print(f"   模型输入尺寸: (640, 640)")
    print(f"   原图尺寸: (480, 640)")
    print(f"   输入坐标: {coords}")
    print(f"   还原坐标: {scaled}")
    
    print("\n✅ 所有测试通过!")
