#!/usr/bin/env python3
"""
Atlas 200i 关键点检测推理脚本
使用原生 ACL 接口进行 OM 模型推理
"""

import os
import sys
import argparse
import time
import json
import numpy as np
import cv2
import acl
from acl_manager import ensure_acl, release_acl

# ACL 常量
ACL_MEM_MALLOC_HUGE_FIRST = 0
ACL_MEMCPY_HOST_TO_DEVICE = 1
ACL_MEMCPY_DEVICE_TO_HOST = 2
ACL_SUCCESS = 0
ACL_AVAILABLE = True
NPY_FLOAT32 = 11


class AtlasKeypointInference:
    """Atlas 200i关键点检测推理类 (使用原生 ACL)"""
    
    def __init__(self, model_path, device_id=0):
        self.model_path = model_path
        self.device_id = device_id
        
        # 1. 资源安全初始化：尝试复用 context，避免 EH9999
        ensure_acl(self.device_id)
        self.context, ret = acl.rt.get_context()
        if ret != 0 or self.context is None:
            self.context, ret = acl.rt.create_context(self.device_id)
            
        # 2. 模型加载
        self.model_id, ret = acl.mdl.load_from_file(self.model_path)
        self.model_desc = acl.mdl.create_desc()
        acl.mdl.get_desc(self.model_desc, self.model_id)
        
        # 3. 动态探测
        self.output_buffers = []
        self.output_ptrs = []
        self._prepare_dataset_safe()
        
        print(f"✅ Keypoint 推理器就绪 (尺寸: {self.input_w}x{self.input_h})")

    def _prepare_dataset_safe(self):
        """稳健的数据集准备逻辑"""
        # 获取输入尺寸
        input_dims, _ = acl.mdl.get_input_dims(self.model_desc, 0)
        d = input_dims['dims']
        if d[1] == 3: # NCHW
            self.input_h, self.input_w = d[2], d[3]
        else: # NHWC
            self.input_h, self.input_w = d[1], d[2]
        self.input_size = (self.input_w, self.input_h)

        # 分配输入
        in_size = acl.mdl.get_input_size_by_index(self.model_desc, 0)
        self.input_ptr, _ = acl.rt.malloc(in_size, 0)
        self.input_dataset = acl.mdl.create_dataset()
        self.input_buffer = acl.create_data_buffer(self.input_ptr, in_size)
        acl.mdl.add_dataset_buffer(self.input_dataset, self.input_buffer)
        self.input_size_bytes = in_size

        # 分配输出 (支持多输出，防止模型定义变更)
        self.output_dataset = acl.mdl.create_dataset()
        self.output_size_bytes = acl.mdl.get_output_size_by_index(self.model_desc, 0)
        self.output_ptr, _ = acl.rt.malloc(self.output_size_bytes, 0)
        self.output_buffer = acl.create_data_buffer(self.output_ptr, self.output_size_bytes)
        acl.mdl.add_dataset_buffer(self.output_dataset, self.output_buffer)

    def preprocess(self, image, use_hdr=False):
        # 避免重复 Resize 带来的精度损失
        if image.shape[0] != self.input_h or image.shape[1] != self.input_w:
            image = cv2.resize(image, self.input_size, interpolation=cv2.INTER_CUBIC)
        
        # 色彩空间对齐
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        # 归一化并转布局
        norm = rgb.astype(np.float32) / 255.0
        chw = norm.transpose(2, 0, 1)
        input_data = np.ascontiguousarray(np.expand_dims(chw, axis=0))
        return input_data, image

    def inference(self, input_data):
        if self.context:
            acl.rt.set_context(self.context)
        
        # 数据传输并推理
        acl.rt.memcpy(self.input_ptr, self.input_size_bytes, 
                      input_data.ctypes.data, input_data.nbytes, 1)
        acl.mdl.execute(self.model_id, self.input_dataset, self.output_dataset)
        
        # 结果取回
        host_data = np.zeros(self.output_size_bytes // 4, dtype=np.float32)
        acl.rt.memcpy(host_data.ctypes.data, self.output_size_bytes, 
                      self.output_ptr, self.output_size_bytes, 2)
        
        # 维度还原
        dims, _ = acl.mdl.get_output_dims(self.model_desc, 0)
        shape = tuple(dims['dims'])
        output = host_data.reshape(shape)
        
        if shape[-1] == 3 and shape[1] != 3: # 处理 NHWC
            output = output.transpose(0, 3, 1, 2)
        return output, 0.0

    def postprocess(self, heatmaps, threshold=0.5):
        """
        高精度后处理：通过中心化映射消除半像素漂移。
        """
        if len(heatmaps.shape) == 4: heatmaps = heatmaps[0]
        
        c, h_heat, w_heat = heatmaps.shape
        # 对应步幅 (例如 448/112 = 4)
        stride_x = 448.0 / w_heat
        stride_y = 448.0 / h_heat

        result = {'start': None, 'keypoints': [], 'end': None}
        channel_names = ['start', 'keypoints', 'end']
        
        for i, name in enumerate(channel_names):
            hm = heatmaps[i]
            y_idx, x_idx = np.where(hm > threshold)
            if len(x_idx) == 0: continue
            
            if name == 'keypoints':
                pts_refined = []
                visited = np.zeros_like(hm, dtype=bool)
                sort_indices = np.argsort(hm[y_idx, x_idx])[::-1]
                
                for idx in sort_indices:
                    py, px = y_idx[idx], x_idx[idx]
                    if visited[py, px]: continue
                    
                    # 1. 亚像素重心计算
                    ry, rx = self._subpixel_centroid(hm, py, px)
                    
                    # 2. 核心：由热力图像素索引映射到 448 坐标系
                    # 映射公式：(index + 0.5) * stride，补偿了 Resize 时产生的半像素漂移
                    fx = (rx + 0.5) * stride_x
                    fy = (ry + 0.5) * stride_y
                    
                    pts_refined.append([fx, fy])
                    # 抑制相邻像素
                    y_min, y_max = max(0, py-3), min(h_heat-1, py+3)
                    x_min, x_max = max(0, px-3), min(h_heat-1, px+3)
                    visited[y_min:y_max+1, x_min:x_max+1] = True
                
                if pts_refined:
                    # 3. 欧氏距离聚类
                    clusters = []
                    for pt in pts_refined:
                        found = False
                        for cluster in clusters:
                            dist = np.sqrt((pt[0]-cluster[0])**2 + (pt[1]-cluster[1])**2)
                            if dist < 15: # 聚类半径
                                cluster[2].append(pt)
                                cluster[0] = np.mean([p[0] for p in cluster[2]])
                                cluster[1] = np.mean([p[1] for p in cluster[2]])
                                found = True
                                break
                        if not found:
                            clusters.append([pt[0], pt[1], [pt]])
                    result['keypoints'] = [[float(c[0]), float(c[1])] for c in clusters]
            else:
                # 起始/终止点映射
                max_idx = np.argmax(hm)
                py, px = np.unravel_index(max_idx, hm.shape)
                ry, rx = self._subpixel_centroid(hm, py, px)
                result[name] = [float((rx + 0.5) * stride_x), float((ry + 0.5) * stride_y)]
                
        return result

    def _subpixel_centroid(self, hm, py, px, window_size=3):
        """计算热力图峰值点的亚像素重心"""
        h_heat, w_heat = hm.shape
        rad = window_size // 2
        y_min, y_max = max(0, py-rad), min(h_heat-1, py+rad)
        x_min, x_max = max(0, px-rad), min(w_heat-1, px+rad)
        
        window = hm[y_min:y_max+1, x_min:x_max+1].copy()
        # 减去背景/最小值以增加对比度，防止远离中心的低分噪声拖累重心
        window -= (window.min() + 1e-6)
        
        w_sum = np.sum(window)
        if w_sum <= 0: return float(py), float(px)
        
        gy, gx = np.mgrid[y_min:y_max+1, x_min:x_max+1]
        refined_y = np.sum(gy * window) / w_sum
        refined_x = np.sum(gx * window) / w_sum
        return refined_y, refined_x

    def cleanup(self):
        """轻量化清理"""
        try:
            if hasattr(self, 'input_buffer') and self.input_buffer: acl.destroy_data_buffer(self.input_buffer)
            if hasattr(self, 'output_buffer') and self.output_buffer: acl.destroy_data_buffer(self.output_buffer)
            if hasattr(self, 'input_dataset') and self.input_dataset: acl.mdl.destroy_dataset(self.input_dataset)
            if hasattr(self, 'output_dataset') and self.output_dataset: acl.mdl.destroy_dataset(self.output_dataset)
            if hasattr(self, 'input_ptr') and self.input_ptr: acl.rt.free(self.input_ptr)
            if hasattr(self, 'output_ptr') and self.output_ptr: acl.rt.free(self.output_ptr)
            if hasattr(self, 'model_id') and self.model_id: acl.mdl.unload(self.model_id)
            if hasattr(self, 'model_desc') and self.model_desc: acl.mdl.destroy_desc(self.model_desc)
        except: pass

    def visualize_results(self, image, keypoints, heatmaps, output_path):
        """
        可视化结果
        """
        # 调整图像尺寸匹配输入尺寸
        vis_image = cv2.resize(image, self.input_size)
        
        colors = {
            'start': (0, 255, 0),      # 绿色
            'keypoints': (0, 0, 255),   # 红色
            'end': (255, 0, 0)          # 蓝色
        }
        
        # 绘制起点
        if keypoints['start'] is not None:
            x, y = int(keypoints['start'][0]), int(keypoints['start'][1])
            cv2.circle(vis_image, (x, y), 8, colors['start'], -1)
            cv2.putText(vis_image, 'S', (x+10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colors['start'], 2)
        
        # 绘制刻度点
        for pt in keypoints['keypoints']:
            x, y = int(pt[0]), int(pt[1])
            cv2.circle(vis_image, (x, y), 5, colors['keypoints'], -1)
        
        # 绘制终点
        if keypoints['end'] is not None:
            x, y = int(keypoints['end'][0]), int(keypoints['end'][1])
            cv2.circle(vis_image, (x, y), 8, colors['end'], -1)
            cv2.putText(vis_image, 'E', (x+10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colors['end'], 2)
        
        # 保存结果图像
        result_path = f"{output_path}_keypoints.jpg"
        cv2.imwrite(result_path, vis_image)
        print(f"📸 结果图像保存到: {result_path}")
        
        # 保存热力图
        if len(heatmaps.shape) == 4:
            heatmaps = heatmaps[0]
        
        heatmap_images = []
        channel_names = ['start', 'middle', 'end']
        
        for i in range(heatmaps.shape[0]):
            heatmap = heatmaps[i]
            heatmap_norm = ((heatmap - heatmap.min()) / (heatmap.max() - heatmap.min() + 1e-8) * 255).astype(np.uint8)
            heatmap_colored = cv2.applyColorMap(heatmap_norm, cv2.COLORMAP_JET)
            heatmap_images.append(heatmap_colored)
            
            heatmap_path = f"{output_path}_heatmap_ch{i}.jpg"
            cv2.imwrite(heatmap_path, heatmap_colored)
        
        print(f"🔥 热力图保存到: {output_path}_heatmap_ch*.jpg")
        
        # 创建四图横向拼接大图: RGB图 | start热力图 | middle热力图 | end热力图
        # 添加标题到每个子图
        def add_title(img, title):
            img_with_title = img.copy()
            # 添加黑色背景条
            cv2.rectangle(img_with_title, (0, 0), (img.shape[1], 30), (0, 0, 0), -1)
            # 添加白色文字标题
            cv2.putText(img_with_title, title, (10, 22), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            return img_with_title
        
        # 准备四张图
        rgb_titled = add_title(vis_image, "RGB + Keypoints")
        start_titled = add_title(heatmap_images[0], "Start Heatmap")
        middle_titled = add_title(heatmap_images[1], "Middle Heatmap")
        end_titled = add_title(heatmap_images[2], "End Heatmap")
        
        # 横向拼接
        combined = np.hstack([rgb_titled, start_titled, middle_titled, end_titled])
        
        combined_path = f"{output_path}_combined.jpg"
        cv2.imwrite(combined_path, combined)
        print(f"🖼️ 拼接大图保存到: {combined_path}")

        return vis_image
    
    def cleanup(self):
        """仅清理模型实例相关的资源"""
        if self.input_buffer: acl.destroy_data_buffer(self.input_buffer)
        if self.output_buffer: acl.destroy_data_buffer(self.output_buffer)
        if self.input_dataset: acl.mdl.destroy_dataset(self.input_dataset)
        if self.output_dataset: acl.mdl.destroy_dataset(self.output_dataset)
        if self.input_ptr: acl.rt.free(self.input_ptr)
        if self.output_ptr: acl.rt.free(self.output_ptr)
        if self.model_id: acl.mdl.unload(self.model_id)
        if self.model_desc: acl.mdl.destroy_desc(self.model_desc)


def main():
    parser = argparse.ArgumentParser(description="Atlas 200i 关键点检测推理")
    parser.add_argument('--model', type=str, required=True, 
                       help="OM模型文件路径")
    parser.add_argument('--input', type=str, required=True, 
                       help="输入图像路径")
    parser.add_argument('--output', type=str, default='./results', 
                       help="输出目录")
    parser.add_argument('--device_id', type=int, default=0, 
                       help="Atlas设备ID")
    parser.add_argument('--threshold', type=float, default=0.6, 
                       help="关键点检测阈值")
    parser.add_argument('--no-hdr', action='store_true',
                       help="禁用 HDR 增强")
    
    args = parser.parse_args()
    
    use_hdr = not args.no_hdr
    
    # 创建输出目录
    os.makedirs(args.output, exist_ok=True)
    
    # 初始化推理器
    inferencer = None
    
    try:
        print("🚀 开始Atlas 200i关键点检测推理...")
        print(f"   模型: {args.model}")
        print(f"   输入: {args.input}")
        print(f"   HDR: {'启用' if use_hdr else '禁用'}")
        
        # 初始化
        inferencer = AtlasKeypointInference(args.model, args.device_id)
        
        # 预处理
        print("\n📋 预处理图像...")
        input_data, original_image = inferencer.preprocess(args.input, use_hdr=use_hdr)
        print(f"   输入形状: {input_data.shape}")
        print(f"   数值范围: [{input_data.min():.4f}, {input_data.max():.4f}]")
        
        # 推理
        print("\n🧠 执行推理...")
        heatmaps, inference_time = inferencer.inference(input_data)
        print(f"   输出形状: {heatmaps.shape}")
        print(f"   数值范围: [{heatmaps.min():.4f}, {heatmaps.max():.4f}]")
        
        # 后处理
        print(f"\n📊 后处理结果 (threshold={args.threshold})...")
        keypoints = inferencer.postprocess(heatmaps, args.threshold)
        
        # 输出结果
        print(f"\n✅ 检测结果:")
        print(f"  起点 (Start): {keypoints['start']}")
        print(f"  刻度点 (KeyPoints): {len(keypoints['keypoints'])} 个")
        print(f"  终点 (End): {keypoints['end']}")
        
        # 可视化
        print("\n🎨 生成可视化结果...")
        output_prefix = os.path.join(args.output, 
                                   os.path.splitext(os.path.basename(args.input))[0])
        inferencer.visualize_results(original_image, keypoints, heatmaps, output_prefix)
        
        # 保存数值结果
        results = {
            'input_image': args.input,
            'inference_time_ms': inference_time,
            'keypoints': keypoints,
            'model_path': args.model,
            'timestamp': time.strftime('%Y-%m-%d %H:%M:%S')
        }
        
        results_path = os.path.join(args.output, 'inference_results.json')
        with open(results_path, 'w', encoding='utf-8') as f:
            json.dump(results, f, indent=2, ensure_ascii=False)
        
        print(f"\n💾 数值结果保存到: {results_path}")
        print(f"🎉 推理完成！总耗时: {inference_time:.2f}ms")
        
        return True
        
    except Exception as e:
        print(f"❌ 推理失败: {e}")
        import traceback
        traceback.print_exc()
        return False
        
    finally:
        if inferencer:
            inferencer.cleanup()


if __name__ == '__main__':
    success = main()
    sys.exit(0 if success else 1)