# -*- coding: utf-8 -*-
import requests
from requests.auth import HTTPDigestAuth
import numpy as np
import cv2
import time
import os
import re

# ================= 配置区 =================
DEV_IP = "192.168.1.64"
DEV_USER = "admin"
DEV_PASS = "Ship121!" 
SAVE_DIR = "monitor_data"
# 报警流接口
ALERT_URL = f"http://{DEV_IP}/ISAPI/Event/notification/alertStream"

if not os.path.exists(SAVE_DIR):
    os.makedirs(SAVE_DIR)

AUTH = HTTPDigestAuth(DEV_USER, DEV_PASS)

def extract_heatmap(xml_text):
    """
    使用正则表达式提取 32x40 的云图点阵。
    即使 XML 报文被截断（海康常见问题），此方法依然有效。
    """
    # 查找所有 row 标签中的数字内容 [cite: 37541, 37553]
    rows = re.findall(r'<row index="\d+">([^<]+)</row>', xml_text)
    if not rows:
        return None
        
    matrix = []
    for r_text in rows:
        try:
            # 按逗号分割，兼容可能出现的浮点数字符串 [cite: 37500]
            vals = [int(float(v)) for v in r_text.split(',') if v.strip()]
            if len(vals) == 40:
                matrix.append(vals)
        except Exception:
            continue
            
    if len(matrix) == 32:
        return np.array(matrix, dtype=np.uint8)
    return None

def render_and_save(img_bytes, heatmap_data, prefix="ACOUSTIC"):
    """渲染声强云图并保存三张图片：原图、云图、叠加图"""
    # 1. 解码原始图片 (原图)
    nparr = np.frombuffer(img_bytes, np.uint8)
    img_orig = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
    if img_orig is None: return

    # 生成唯一时间戳，精确到毫秒防止同秒冲突
    timestamp = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time()*1000)%1000:03d}"

    if heatmap_data is not None:
        h, w = img_orig.shape[:2]
        
        # 2. 生成云图可视化图片
        # 将 32x40 能量阵均匀拉伸至画面尺寸
        heatmap_resized = cv2.resize(heatmap_data, (w, h), interpolation=cv2.INTER_LINEAR)
        # 使用 JET 色谱渲染 (红色代表声强最大值 255) 
        heatmap_color = cv2.applyColorMap(heatmap_resized, cv2.COLORMAP_JET)
        
        # 3. 生成叠加图
        # 过滤低能量噪声 (阈值 30，可根据实际环境调整)
        mask = (heatmap_resized > 30).astype(np.uint8)
        mask_bgr = cv2.merge([mask, mask, mask])
        # 融合原始画面与声像云图
        overlay = cv2.addWeighted(img_orig, 0.5, heatmap_color, 0.5, 0)
        img_combined = np.where(mask_bgr > 0, overlay, img_orig)

        # --- 保存三张图片 ---
        # A. 保存原图
        orig_name = os.path.join(SAVE_DIR, f"{prefix}_{timestamp}_1_original.jpg")
        cv2.imwrite(orig_name, img_orig)
        
        # B. 保存云图可视化图 (纯热力图)
        heatmap_name = os.path.join(SAVE_DIR, f"{prefix}_{timestamp}_2_heatmap.jpg")
        cv2.imwrite(heatmap_name, heatmap_color)
        
        # C. 保存叠加图
        combined_name = os.path.join(SAVE_DIR, f"{prefix}_{timestamp}_3_combined.jpg")
        cv2.imwrite(combined_name, img_combined)
        # 保存原始数据
        txt_name = os.path.join(SAVE_DIR, f"{prefix}_{timestamp}_4_matrix.txt")
        # 使用 numpy 的 savetxt 功能，fmt='%d' 表示保存为整数，delimiter=',' 表示用逗号隔开
        np.savetxt(txt_name, heatmap_data, fmt='%d', delimiter=',')
        print(f"[SUCCESS] 已保存一组图片 (共3张+原始数据): {timestamp}")
    else:
        # 如果没有云图数据，仅保存原图
        filename = os.path.join(SAVE_DIR, f"{prefix}_{timestamp}_only_original.jpg")
        cv2.imwrite(filename, img_orig)
        print(f"[WARNING] 未获取到云图数据，仅保存原图: {filename}")

def alert_listener():
    boundary = b'--boundary'
    buffer = b""
    current_heatmap = None
    
    print(f"[*] 正在连接报警流: {ALERT_URL}")
    try:
        # 使用流模式读取
        with requests.get(ALERT_URL, auth=AUTH, stream=True, timeout=60) as r:
            if r.status_code != 200:
                print(f"[ERROR] 连接失败，状态码: {r.status_code}")
                return

            print("[*] 连接成功，等待声源触发 (按 Ctrl+C 停止)...")
            
            for chunk in r.iter_content(chunk_size=8192):
                if not chunk: continue
                buffer += chunk
                
                # 循环处理缓冲区中所有完整的片段
                while boundary in buffer:
                    parts = buffer.split(boundary, 1)
                    item = parts[0]
                    buffer = parts[1]
                    
                    if not item.strip(): continue

                    # 1. 处理 XML 片段（提取坐标）
                    if b'Content-Type: application/xml' in item:
                        xml_text = item.decode('utf-8', errors='ignore')
                        # 尝试提取云图数据
                        new_heatmap = extract_heatmap(xml_text)
                        if new_heatmap is not None:
                            current_heatmap = new_heatmap
                            print(f"[DEBUG] 成功捕获云图坐标 (32x40)")
                    
                    # 2. 处理 JPEG 片段（合成图片）
                    elif b'Content-Type: image/jpeg' in item:
                        header_end = item.find(b'\r\n\r\n')
                        if header_end != -1:
                            img_data = item[header_end+4:].strip()
                            if current_heatmap is not None:
                                render_and_save(img_data, current_heatmap)
                                # 合成完成后重置坐标，等待下一个事件
                                current_heatmap = None
                            else:
                                print("[DEBUG] 收到图片，但缺少对应的坐标数据，跳过")

    except KeyboardInterrupt:
        print("\n[*] 监控已手动停止。")
    except Exception as e:
        print(f"[ERROR] 运行异常: {e}")
        time.sleep(5)

if __name__ == "__main__":
    alert_listener()