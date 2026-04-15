#!/usr/bin/env python3
"""
Atlas 200i 异常检测推理主程序
支持单张图像或整个文件夹批量处理
"""

import os
import sys
import argparse
import json
import cv2
import numpy as np
from pathlib import Path

# 尝试导入PIL用于中文显示
try:
    from PIL import Image, ImageDraw, ImageFont
    PIL_AVAILABLE = True
except ImportError:
    PIL_AVAILABLE = False
    print("⚠️  PIL未安装,中文标签将显示为英文。安装方法: pip install Pillow")

try:
    from .detector import AtlasYOLODetector
except ImportError:
    from detector import AtlasYOLODetector


# 异常检测类别配置
ABNORMAL_CLASS_NAMES = [
    'crack',                    # 裂缝
    'fire',                     # 火
    'gas_leakage',             # 气体泄漏
    'liquid_drip_leakage',     # 液体滴漏
    'liquid_jet_leakage',      # 液体喷射泄漏
    'oil_puddle',              # 油池
    'smoke',                   # 烟
    'spark',                   # 火花
    'water'                    # 水
]

ABNORMAL_CLASS_NAMES_ZH = [
    '裂缝', '火灾', '气体泄漏', '液体滴漏', 
    '液体喷射泄漏', '油池', '烟雾', '火花', '水渍'
]

# 颜色配置 (BGR)
COLORS = [
    (0, 0, 255),      # 红色
    (0, 165, 255),    # 橙色
    (0, 255, 255),    # 黄色
    (0, 255, 0),      # 绿色
    (255, 0, 255),    # 紫色
    (255, 128, 0),    # 蓝色
    (255, 255, 0),    # 青色
    (255, 0, 0),      # 蓝色
    (128, 128, 128),  # 灰色
]

# 全局字体缓存
_CHINESE_FONT_PATH = None
_FONT_SEARCHED = False


def find_chinese_font():
    """查找可用的中文字体(带缓存)"""
    global _CHINESE_FONT_PATH, _FONT_SEARCHED
    
    if _FONT_SEARCHED:
        return _CHINESE_FONT_PATH
    
    _FONT_SEARCHED = True
    
    if not PIL_AVAILABLE:
        return None
    
    import glob
    
    # 常见中文字体路径
    font_paths = [
        # Linux 系统字体
        '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf',
        '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/truetype/arphic/uming.ttc',
        '/usr/share/fonts/truetype/arphic/ukai.ttc',
        # macOS
        '/System/Library/Fonts/PingFang.ttc',
        '/Library/Fonts/Arial Unicode.ttf',
        # Windows
        'C:/Windows/Fonts/msyh.ttc',
        'C:/Windows/Fonts/simhei.ttf',
    ]
    
    # 添加通配符搜索
    search_patterns = [
        '/usr/share/fonts/**/wqy*.ttc',
        '/usr/share/fonts/**/wqy*.ttf',
        '/usr/share/fonts/**/*CJK*.ttc',
        '/usr/share/fonts/**/*chinese*.ttf',
    ]
    
    # 首先尝试预定义路径
    for font_path in font_paths:
        if os.path.exists(font_path):
            try:
                ImageFont.truetype(font_path, 20)
                _CHINESE_FONT_PATH = font_path
                return font_path
            except:
                continue
    
    # 使用通配符搜索
    for pattern in search_patterns:
        matches = glob.glob(pattern, recursive=True)
        for font_path in matches:
            try:
                ImageFont.truetype(font_path, 20)
                _CHINESE_FONT_PATH = font_path
                return font_path
            except:
                continue
    
    return None


def put_chinese_text(img, text, position, font_size=20, color=(255, 255, 255), font_path=None):
    """
    在图像上绘制中文文本 (使用PIL)
    
    Args:
        img: OpenCV图像 (BGR)
        text: 要绘制的文本
        position: 文本位置 (x, y)
        font_size: 字体大小
        color: 文本颜色 (BGR)
        font_path: 字体文件路径 (可选)
    
    Returns:
        绘制了文本的图像
    """
    if not PIL_AVAILABLE:
        return img, False
    
    try:
        # 转换为PIL图像
        img_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(img_pil)
        
        # 加载字体
        font = None
        if font_path and os.path.exists(font_path):
            try:
                font = ImageFont.truetype(font_path, font_size)
            except:
                pass
        
        if font is None:
            return img, False
        
        # 绘制文本 (PIL使用RGB颜色)
        draw.text(position, text, font=font, fill=(color[2], color[1], color[0]))
        
        # 转换回OpenCV格式
        img_cv = cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)
        return img_cv, True
    except Exception as e:
        return img, False


def abnormal_detect_main(img, detector, use_zh=True):
    """
    异常检测主函数
    
    Args:
        img: 输入图像 (numpy array)
        detector: 已初始化的检测器实例
        use_zh: 是否使用中文标签
    
    Returns:
        output_img: 绘制了检测框的图像
        boxes: 检测框列表
        inference_time: 推理时间
    """
    # 执行检测
    boxes, inference_time = detector.detect(img)

    # 在图像副本上绘制检测框
    output_img = img.copy()
    
    for box in boxes:
        if len(box) >= 6:
            x1, y1, x2, y2, conf, cls_id = box[:6]
            cls_id = int(cls_id)
        elif len(box) == 5:
            x1, y1, x2, y2, conf = box
            cls_id = 0
        else:
            continue
        
        # 选择颜色
        color = COLORS[cls_id % len(COLORS)]
        
        # 绘制矩形框
        cv2.rectangle(output_img, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
        
        # 准备标签文本
        if use_zh and cls_id < len(ABNORMAL_CLASS_NAMES_ZH):
            class_name = ABNORMAL_CLASS_NAMES_ZH[cls_id]
        elif cls_id < len(ABNORMAL_CLASS_NAMES):
            class_name = ABNORMAL_CLASS_NAMES[cls_id]
        else:
            class_name = f"Class{cls_id}"
        
        label = f"{class_name}: {conf:.2f}"
        
        # 绘制标签 - 统一使用OpenCV (简化版本)
        # 如果是中文,尝试用PIL,失败则回退到英文
        img_h, img_w = output_img.shape[:2]
        
        if use_zh and PIL_AVAILABLE and any(ord(c) > 127 for c in label):
            # 尝试用PIL绘制中文
            font_path = find_chinese_font()
            if font_path:
                label_size = len(label) * 15
                label_height = 30
                
                # X坐标边界检查 - 确保标签完全在图片内
                if int(x1) + label_size > img_w:
                    # 标签会超出右边界,向左调整
                    label_x1 = max(0, img_w - label_size)
                    label_x2 = img_w
                else:
                    label_x1 = max(0, int(x1))
                    label_x2 = label_x1 + label_size
                
                # Y坐标边界检查: 如果标签会超出图片上边缘,则绘制在框内部
                if int(y1) - label_height < 0:
                    # 绘制在框内部上方
                    label_y1 = max(0, int(y1))
                    label_y2 = min(int(y1) + label_height, img_h)
                    text_y = label_y1 + 2
                else:
                    # 正常绘制在框上方
                    label_y1 = int(y1) - label_height
                    label_y2 = int(y1)
                    text_y = label_y1 + 2
                
                cv2.rectangle(output_img, (label_x1, label_y1), 
                             (label_x2, label_y2), color, -1)
                output_img, success = put_chinese_text(output_img, label, 
                                                      (label_x1 + 2, text_y), 
                                                      font_size=20, color=(255, 255, 255),
                                                      font_path=font_path)
                if success:
                    continue  # 成功绘制中文,跳过下面的英文绘制
            
            # PIL失败,使用英文
            if cls_id < len(ABNORMAL_CLASS_NAMES):
                label = f"{ABNORMAL_CLASS_NAMES[cls_id]}: {conf:.2f}"
        
        # 使用OpenCV绘制英文标签
        (label_w, label_h), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
        
        # X坐标边界检查 - 确保标签完全在图片内
        if int(x1) + label_w > img_w:
            # 标签会超出右边界,向左调整
            label_x1 = max(0, img_w - label_w)
            label_x2 = img_w
        else:
            label_x1 = max(0, int(x1))
            label_x2 = label_x1 + label_w
        
        # Y坐标边界检查: 如果标签会超出图片上边缘,则绘制在框内部
        if int(y1) - label_h - 10 < 0:
            # 绘制在框内部上方
            label_y1 = max(0, int(y1))
            label_y2 = min(int(y1) + label_h + 10, img_h)
            text_y = label_y1 + label_h
        else:
            # 正常绘制在框上方
            label_y1 = int(y1) - label_h - 10
            label_y2 = int(y1)
            text_y = int(y1) - 5
        
        cv2.rectangle(output_img, (label_x1, label_y1), 
                     (label_x2, label_y2), color, -1)
        cv2.putText(output_img, label, (label_x1, text_y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    return output_img, boxes, inference_time


def get_image_files(path):
    """
    获取路径下的所有图像文件
    
    Args:
        path: 文件路径或目录路径
    
    Returns:
        图像文件路径列表
    """
    image_extensions = {'.jpg', '.jpeg', '.png', '.bmp', '.tif', '.tiff', '.webp'}
    
    path = Path(path)
    
    if path.is_file():
        # 单个文件
        if path.suffix.lower() in image_extensions:
            return [str(path)]
        else:
            print(f"⚠️  警告: {path} 不是支持的图像格式")
            return []
    elif path.is_dir():
        # 目录,查找所有图像
        image_files = []
        for ext in image_extensions:
            image_files.extend(path.glob(f'*{ext}'))
            image_files.extend(path.glob(f'*{ext.upper()}'))
        return sorted([str(f) for f in image_files])
    else:
        print(f"❌ 错误: 路径不存在 {path}")
        return []


def box_to_detection_dict(box, image_path):
    """Convert one model box to standardized detection dict for fusion pipeline."""
    if len(box) < 6:
        return None
    x1, y1, x2, y2, conf, cls_id = box[:6]
    cls_id = int(cls_id)
    class_name = ABNORMAL_CLASS_NAMES[cls_id] if 0 <= cls_id < len(ABNORMAL_CLASS_NAMES) else f"class_{cls_id}"
    class_name_zh = ABNORMAL_CLASS_NAMES_ZH[cls_id] if 0 <= cls_id < len(ABNORMAL_CLASS_NAMES_ZH) else class_name
    return {
        'class_id': cls_id,
        'class_name': class_name,
        'class_name_zh': class_name_zh,
        'confidence': float(conf),
        'bbox': {
            'x1': float(x1),
            'y1': float(y1),
            'x2': float(x2),
            'y2': float(y2),
        },
        'image_path': str(image_path),
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Atlas 200i 异常检测推理 (支持单图像或文件夹)')
    parser.add_argument('--img', '-i', type=str, required=True, 
                        help='输入图像路径或文件夹路径')
    parser.add_argument('--model', '-m', type=str, default='./abnormal_detect.om', 
                        help='OM模型路径 (默认: ./abnormal_detect.om)')
    parser.add_argument('--output', '-o', type=str, default=None, 
                        help='输出目录 (默认: 当前目录)')
    parser.add_argument('--conf', type=float, default=0.5, help='置信度阈值 (默认: 0.5)')
    parser.add_argument('--iou', type=float, default=0.45, help='NMS IoU阈值 (默认: 0.45)')
    parser.add_argument('--img-size', type=int, default=640, help='输入图像尺寸 (默认: 640)')
    parser.add_argument('--zh', action='store_true', help='使用中文标签 (需要安装Pillow和中文字体)')
    
    args = parser.parse_args()
    
    # 获取所有图像文件
    image_files = get_image_files(args.img)
    
    if not image_files:
        print(f"❌ 错误: 未找到图像文件")
        sys.exit(1)
    
    print(f"📸 找到 {len(image_files)} 个图像文件")
    
    # 确定输出目录
    if args.output is None:
        output_dir = Path('.')
    else:
        output_dir = Path(args.output)
        output_dir.mkdir(parents=True, exist_ok=True)
    
    # 初始化检测器 (只初始化一次)
    print(f"\n🔧 初始化检测器...")
    print(f"   模型路径: {args.model}")
    print(f"   置信度阈值: {args.conf}")
    print(f"   NMS阈值: {args.iou}")
    
    try:
        detector = AtlasYOLODetector(
            model_path=args.model,
            conf_thres=args.conf,
            iou_thres=args.iou,
            img_size=args.img_size,
            class_names=ABNORMAL_CLASS_NAMES
        )
        
        # 处理每张图像
        total_detections = 0
        successful = 0
        all_detections = []
        
        for idx, img_path in enumerate(image_files, 1):
            print(f"\n{'='*60}")
            print(f"[{idx}/{len(image_files)}] 处理: {img_path}")
            print(f"{'='*60}")
            
            # 读取图像
            img = cv2.imread(img_path)
            
            if img is None:
                print(f"❌ 错误: 无法读取图像")
                continue
            
            print(f"   图像尺寸: {img.shape[1]}x{img.shape[0]}")
            
            # 执行检测
            print(f"   🔍 检测中...")
            output_img, boxes, inference_time = abnormal_detect_main(
                img, detector, use_zh=args.zh
            )
            
            # 打印结果
            print(f"   ✅ 完成! 推理时间: {inference_time:.2f} ms")
            print(f"   检测到 {len(boxes)} 个异常目标")
            
            if len(boxes) > 0:
                total_detections += len(boxes)
                for i, box in enumerate(boxes):
                    if len(box) >= 6:
                        x1, y1, x2, y2, conf, cls_id = box[:6]
                        cls_id = int(cls_id)
                        class_name = ABNORMAL_CLASS_NAMES[cls_id] if cls_id < len(ABNORMAL_CLASS_NAMES) else f"Class{cls_id}"
                        class_name_zh = ABNORMAL_CLASS_NAMES_ZH[cls_id] if cls_id < len(ABNORMAL_CLASS_NAMES_ZH) else ""
                        if class_name_zh:
                            print(f"      [{i+1}] {class_name_zh} ({class_name}): {conf:.2f}")
                        else:
                            print(f"      [{i+1}] {class_name}: {conf:.2f}")
                    det = box_to_detection_dict(box, img_path)
                    if det is not None:
                        all_detections.append(det)
            
            # 保存结果
            base_name = Path(img_path).stem
            output_path = output_dir / f"output_{base_name}.jpg"
            cv2.imwrite(str(output_path), output_img)
            print(f"   💾 已保存: {output_path}")
            
            successful += 1
        
        # 总结
        print(f"\n{'='*60}")
        print(f"📊 批处理完成!")
        print(f"{'='*60}")
        print(f"   处理成功: {successful}/{len(image_files)}")
        print(f"   总检测数: {total_detections}")
        print(f"   输出目录: {output_dir.absolute()}")

        # 写出给融合节点消费的标准文件
        fusion_result_path = output_dir / 'fusion_result.json'
        fusion_result_path.write_text(
            json.dumps(all_detections, ensure_ascii=False, indent=2),
            encoding='utf-8'
        )
        print(f"   🧾 已写入检测JSON: {fusion_result_path}")
        
        # 清理资源
        detector.cleanup()
        
    except Exception as e:
        print(f"\n❌ 错误: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)

