#!/usr/bin/env python3
"""
Atlas 200i YOLOv5 异常检测推理类
使用原生 ACL 接口进行 OM 模型推理

功能:
1. 加载 YOLOv5 OM 模型
2. 执行异常检测推理
3. 输出检测框坐标和类别
"""

import os
import sys
import time
import numpy as np
import cv2

# 尝试导入 ACL (仅在 Atlas 设备上可用)
try:
    import acl
    ACL_AVAILABLE = True
except ImportError:
    ACL_AVAILABLE = False
    print("⚠️  警告: ACL 模块不可用，仅支持模拟模式")

# 导入本地模块
try:
    from .preprocessing import letterbox, preprocess_for_detection
    from .postprocessing import non_max_suppression_numpy, scale_coords_numpy
except ImportError:
    from preprocessing import letterbox, preprocess_for_detection
    from postprocessing import non_max_suppression_numpy, scale_coords_numpy


# ACL 常量
ACL_MEM_MALLOC_HUGE_FIRST = 0
ACL_MEMCPY_HOST_TO_DEVICE = 1
ACL_MEMCPY_DEVICE_TO_HOST = 2
ACL_SUCCESS = 0


class AtlasYOLODetector:
    """
    Atlas 200i YOLOv5 检测推理类 (使用原生 ACL)
    支持多类别异常检测
    """
    
    def __init__(self, model_path, device_id=0, conf_thres=0.5, iou_thres=0.45, img_size=640, class_names=None):
        """
        初始化 Atlas YOLOv5 检测器
        
        Args:
            model_path: OM 模型文件路径
            device_id: Atlas 设备 ID (默认 0)
            conf_thres: 置信度阈值
            iou_thres: NMS IoU 阈值
            img_size: 输入图像尺寸
            class_names: 类别名称列表 (可选)
        """
        self.model_path = model_path
        self.device_id = device_id
        self.conf_thres = conf_thres
        self.iou_thres = iou_thres
        self.img_size = img_size
        self.class_names = class_names or []
        
        # ACL 资源
        self.context = None
        self.stream = None
        self.model_id = None
        self.model_desc = None
        
        # 输入输出配置
        self.input_shape = (1, 3, img_size, img_size)  # NCHW
        
        # 数据集
        self.input_dataset = None
        self.output_dataset = None
        self.input_buffer = None
        self.output_buffer = None
        self.output_buffers = []  # list of output data_buffer objects
        self.input_ptr = None
        self.output_ptrs = []  # 支持多个输出指针

        self.input_size_bytes = 0
        self.output_size_bytes_list = []
        
        # ACL 初始化标志
        self._acl_inited = False
        
        # 初始化
        if ACL_AVAILABLE:
            print(f"🔧 初始化 Atlas 设备 {self.device_id}...")
            self._init_acl()
            self._initialize()
        else:
            print("⚠️  ACL 不可用，使用模拟模式")
    
    def _init_acl(self):
        """初始化 ACL 运行时"""
        if not self._acl_inited:
            ret = acl.init()
            if ret != 0:
                raise RuntimeError(f"ACL init failed, ret={ret}")
            ret = acl.rt.set_device(self.device_id)
            if ret != 0:
                raise RuntimeError(f"Set device failed, ret={ret}")
            self._acl_inited = True
    
    def _initialize(self):
        """初始化 ACL 资源"""
        self.context, ret = acl.rt.create_context(self.device_id)
        if ret != ACL_SUCCESS:
            raise RuntimeError(f"Create context failed, ret={ret}")
        
        # 创建 stream
        self.stream, ret = acl.rt.create_stream()
        if ret != ACL_SUCCESS:
            raise RuntimeError(f"Create stream failed, ret={ret}")
        
        # 加载模型
        print(f"📦 加载模型: {self.model_path}")
        
        # 检查模型文件是否存在
        if not os.path.exists(self.model_path):
            raise RuntimeError(f"模型文件不存在: {self.model_path}")
        
        # 检查文件大小
        file_size = os.path.getsize(self.model_path)
        print(f"   模型文件大小: {file_size / 1024 / 1024:.2f} MB")
        
        if file_size < 1000:
            raise RuntimeError(f"模型文件可能损坏，大小异常: {file_size} bytes")
        
        self.model_id, ret = acl.mdl.load_from_file(self.model_path)
        if ret != ACL_SUCCESS:
            error_hints = {
                145002: "模型文件无效或 SoC 版本不匹配。请检查:\n"
                        "   1. 运行 'npu-smi info' 确认芯片型号\n"
                        "   2. 重新用正确的 --soc_version 转换模型\n"
                        "   3. 常见对应: Ascend310, Ascend310B4, Ascend310P3",
                145003: "模型文件格式错误，请确认是有效的 .om 文件",
                145001: "内存不足，请检查设备内存使用情况",
            }
            hint = error_hints.get(ret, "未知错误")
            raise RuntimeError(f"Load model failed, ret={ret}\n💡 提示: {hint}")
        
        # 获取模型描述
        self.model_desc = acl.mdl.create_desc()
        ret = acl.mdl.get_desc(self.model_desc, self.model_id)
        if ret != ACL_SUCCESS:
            raise RuntimeError(f"Get model desc failed, ret={ret}")
        
        # 准备输入输出数据集
        self._prepare_dataset()
        
        print(f"✅ 模型加载成功!")
    
    def _prepare_dataset(self):
        """准备输入输出数据集"""
        # 获取输入大小
        input_size = acl.mdl.get_input_size_by_index(self.model_desc, 0)
        
        # 分配输入设备内存
        self.input_ptr, ret = acl.rt.malloc(input_size, ACL_MEM_MALLOC_HUGE_FIRST)
        if ret != ACL_SUCCESS:
            raise RuntimeError(f"Malloc input failed, ret={ret}")
        
        # 创建输入数据集
        self.input_dataset = acl.mdl.create_dataset()
        self.input_buffer = acl.create_data_buffer(self.input_ptr, input_size)
        _, ret = acl.mdl.add_dataset_buffer(self.input_dataset, self.input_buffer)
        
        # 获取输出大小（支持多个输出）
        self.output_dataset = acl.mdl.create_dataset()
        max_outputs = 8
        total_outputs = 0
        for idx in range(max_outputs):
            try:
                out_size = acl.mdl.get_output_size_by_index(self.model_desc, idx)
            except Exception:
                out_size = 0

            if out_size is None or out_size == 0:
                break

            # 分配输出设备内存
            out_ptr, ret = acl.rt.malloc(out_size, ACL_MEM_MALLOC_HUGE_FIRST)
            if ret != ACL_SUCCESS:
                raise RuntimeError(f"Malloc output[{idx}] failed, ret={ret}")

            out_buffer = acl.create_data_buffer(out_ptr, out_size)
            _, ret = acl.mdl.add_dataset_buffer(self.output_dataset, out_buffer)

            # 保存 buffer 对象以便释放
            self.output_buffers.append(out_buffer)

            # 保存信息
            self.output_ptrs.append(out_ptr)
            self.output_size_bytes_list.append(out_size)
            total_outputs += 1

        if total_outputs == 0:
            raise RuntimeError("模型没有输出，或无法获取输出大小")

        self.input_size_bytes = input_size

        print(f"   输入大小: {input_size} bytes")
        for i, s in enumerate(self.output_size_bytes_list):
            print(f"   输出[{i}] 大小: {s} bytes")
    
    def _inference(self, input_data):
        """
        执行推理
        
        Args:
            input_data: 预处理后的输入数据 (NCHW, float32)
            
        Returns:
            output: 模型输出
            inference_time: 推理时间 (ms)
        """
        if not ACL_AVAILABLE:
            # 模拟模式：返回空结果
            return np.zeros((1, 25200, 6), dtype=np.float32), 0.0
        
        if self.context:
            acl.rt.set_context(self.context)
        
        # 拷贝输入数据到设备
        ret = acl.rt.memcpy(
            self.input_ptr, 
            self.input_size_bytes,
            input_data.ctypes.data, 
            input_data.nbytes,
            ACL_MEMCPY_HOST_TO_DEVICE
        )
        if ret != ACL_SUCCESS:
            raise RuntimeError(f"Memcpy input failed, ret={ret}")
        
        # 执行推理
        start_time = time.time()
        ret = acl.mdl.execute(self.model_id, self.input_dataset, self.output_dataset)
        if ret != ACL_SUCCESS:
            raise RuntimeError(f"Model execute failed, ret={ret}")
        inference_time = (time.time() - start_time) * 1000
        # 将每个输出拷贝到 host 原始字节数组中，然后尝试解释为 float32/float16
        outputs = []
        for i, out_ptr in enumerate(self.output_ptrs):
            out_size = self.output_size_bytes_list[i]

            # 先拷贝为 uint8 原始字节
            raw = np.zeros((out_size,), dtype=np.uint8)
            ret = acl.rt.memcpy(
                raw.ctypes.data,
                raw.nbytes,
                out_ptr,
                out_size,
                ACL_MEMCPY_DEVICE_TO_HOST
            )
            if ret != ACL_SUCCESS:
                raise RuntimeError(f"Memcpy output[{i}] failed, ret={ret}")

            # 尝试按照 float32 解释
            interpreted = None
            if out_size % 4 == 0:
                try:
                    arr32 = raw.view(np.float32)
                    # 如果数值范围合理（非全零），则使用 float32
                    if not np.all(arr32 == 0):
                        interpreted = arr32.astype(np.float32)
                except Exception:
                    interpreted = None

            # 如果没有合理的 float32，尝试 float16
            if interpreted is None and out_size % 2 == 0:
                try:
                    arr16 = raw.view(np.float16)
                    if not np.all(arr16 == 0):
                        # 转为 float32 便于后处理
                        interpreted = arr16.astype(np.float32)
                except Exception:
                    interpreted = None

            # 最后降级为 uint8 数组视图（用于调试）
            if interpreted is None:
                # 作为 uint8 返回
                interpreted = raw.astype(np.uint8)

            outputs.append({'raw_bytes': raw, 'data': interpreted, 'size_bytes': out_size})

        # 对于 YOLOv5，我们期望第一个输出是 YOLO 格式: (batch, num_boxes, attrs)
        # 尝试把第一个输出整理成 (1, num_boxes, num_attrs)
        first = outputs[0]['data']
        if isinstance(first, np.ndarray) and first.dtype == np.float32:
            num_elements = first.size
            # 常见 num_boxes
            num_boxes = 25200
            if num_elements % num_boxes == 0 and num_elements // num_boxes >= 5:
                num_attrs = num_elements // num_boxes
                output_data = first.reshape((1, num_boxes, num_attrs))
            else:
                # 无法按预期 reshape，则返回原始扁平数组（batch 维度不变）
                output_data = first.reshape((1, -1))
        else:
            # 无法解析为 float32，直接返回 raw bytes
            output_data = None

        # 如果无法解析出数值，保存原始字节到文件以便离线分析
        if output_data is None:
            try:
                for i, out in enumerate(outputs):
                    dump_name = os.path.join('.', f'output_debug_{i}.npy')
                    # 保存解释后的 data（可能是 uint8 或 float32）
                    np.save(dump_name, out['data'])
                    print(f"🗂️  保存调试输出: {dump_name} (size={out['size_bytes']} bytes)")
            except Exception as e:
                print(f"⚠️ 无法保存调试输出: {e}")

        return output_data, inference_time
    
    def detect(self, image):
        """
     
        
        Args:
            image: 输入图像 (HWC, BGR, uint8)
            
        Returns:
            boxes: 检测框列表 [[x1, y1, x2, y2, conf], ...]
            inference_time: 推理时间 (ms)
        """
        original_shape = image.shape[:2]  # (H, W)
        
        # 预处理
        input_data, letterbox_info, _ = preprocess_for_detection(image, self.img_size)
        
        # 推理
        raw_output, inference_time = self._inference(input_data)
        
        # 后处理
        detections = non_max_suppression_numpy(
            raw_output, 
            conf_thres=self.conf_thres, 
            iou_thres=self.iou_thres
        )
        
        # 还原坐标
        boxes = []
        if len(detections) > 0:
            # 还原到原图坐标
            scaled_boxes = scale_coords_numpy(
                (self.img_size, self.img_size), 
                detections[:, :4], 
                original_shape,
                letterbox_info
            )
            
            for i in range(len(scaled_boxes)):
                x1, y1, x2, y2 = scaled_boxes[i]
                conf = detections[i, 4]
                cls_id = detections[i, 5]  # 类别ID
                boxes.append([int(x1), int(y1), int(x2), int(y2), float(conf), int(cls_id)])
        
        return boxes, inference_time
    
    def detect_from_file(self, image_path):
        """
        从文件执行检测
        
        Args:
            image_path: 图像文件路径
            
        Returns:
            boxes: 检测框列表
            inference_time: 推理时间 (ms)
        """
        image = cv2.imread(image_path)
        if image is None:
            raise ValueError(f"无法读取图像: {image_path}")
        
        return self.detect(image)
    
    def release(self):
        """释放 ACL 资源"""
        if not ACL_AVAILABLE:
            return
            
        if hasattr(self, '_released') and self._released:
            return
        self._released = True
        
        print("🧹 释放 ACL 资源...")
        
        # 释放数据集
        if self.input_dataset:
            acl.mdl.destroy_dataset(self.input_dataset)
        if self.output_dataset:
            acl.mdl.destroy_dataset(self.output_dataset)
        
        # 释放内存
        if self.input_ptr:
            acl.rt.free(self.input_ptr)
        # 释放所有输出 device ptr
        for p in getattr(self, 'output_ptrs', []):
            try:
                if p:
                    acl.rt.free(p)
            except Exception:
                pass
        # 销毁 data_buffer 对象
        try:
            if self.input_buffer:
                acl.destroy_data_buffer(self.input_buffer)
        except Exception:
            pass
        try:
            for ob in getattr(self, 'output_buffers', []):
                if ob:
                    try:
                        acl.destroy_data_buffer(ob)
                    except Exception:
                        pass
        except Exception:
            pass

        # 标记为已释放，避免二次释放导致崩溃
        try:
            self.input_ptr = None
        except Exception:
            pass
        try:
            self.output_ptrs = []
        except Exception:
            pass
        try:
            self.input_buffer = None
        except Exception:
            pass
        try:
            self.output_buffers = []
        except Exception:
            pass
        try:
            self.input_dataset = None
        except Exception:
            pass
        try:
            self.output_dataset = None
        except Exception:
            pass
        
        # 卸载模型
        if self.model_id:
            acl.mdl.unload(self.model_id)
        if self.model_desc:
            acl.mdl.destroy_desc(self.model_desc)
        
        # 销毁 stream 和 context
        if self.stream:
            acl.rt.destroy_stream(self.stream)
        if self.context:
            acl.rt.destroy_context(self.context)
        
        # 重置设备
        if self._acl_inited:
            try:
                acl.rt.reset_device(self.device_id)
                acl.finalize()
                self._acl_inited = False
            except Exception as e:
                print(f"Warning: ACL finalize failed: {e}")
        
        # 标记模型与上下文为 None
        try:
            self.model_id = None
        except Exception:
            pass
        try:
            self.model_desc = None
        except Exception:
            pass
        try:
            self.stream = None
        except Exception:
            pass
        try:
            self.context = None
        except Exception:
            pass

        print("✅ 资源释放完成")
    
    def cleanup(self):
        """清理资源 (对外接口)"""
        self.release()
    
    def __del__(self):
        """析构函数"""
        self.release()


# ============================================================
# 测试函数
# ============================================================
def main():
    import argparse
    
    parser = argparse.ArgumentParser(description="Atlas 仪表检测测试")
    parser.add_argument("--model", type=str, required=True,
                        help="OM 模型路径")
    parser.add_argument("--input", type=str, required=True,
                        help="输入图像路径")
    parser.add_argument("--output", type=str, default="./output",
                        help="输出目录")
    parser.add_argument("--conf-thres", type=float, default=0.5,
                        help="置信度阈值")
    parser.add_argument("--iou-thres", type=float, default=0.45,
                        help="NMS IoU 阈值")
    
    args = parser.parse_args()
    
    # 创建输出目录
    os.makedirs(args.output, exist_ok=True)
    
    print("=" * 60)
    print("Atlas YOLOv5 检测测试")
    print("=" * 60)
    
    # 创建检测器
    detector = AtlasYOLODetector(
        model_path=args.model,
        conf_thres=args.conf_thres,
        iou_thres=args.iou_thres
    )
    
    # 执行检测
    print(f"\n📷 处理图像: {args.input}")
    boxes, inference_time = detector.detect_from_file(args.input)
    
    print(f"⚡ 推理时间: {inference_time:.2f}ms")
    print(f"📦 检测到 {len(boxes)} 个仪表")
    
    # 可视化结果
    image = cv2.imread(args.input)
    for i, box in enumerate(boxes):
        x1, y1, x2, y2, conf = box
        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 255, 0), 2)
        label = f"Meter {i+1}: {conf:.2f}"
        cv2.putText(image, label, (x1, y1 - 10), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        print(f"   [{i+1}] x1={x1}, y1={y1}, x2={x2}, y2={y2}, conf={conf:.3f}")
    
    # 保存结果
    base_name = os.path.basename(args.input)
    output_path = os.path.join(args.output, f"meter_detect_result_{base_name}.jpg")
    cv2.imwrite(output_path, image)
    print(f"\n💾 结果已保存: {output_path}")
    
    # 释放资源
    detector.release()


if __name__ == "__main__":
    main()
