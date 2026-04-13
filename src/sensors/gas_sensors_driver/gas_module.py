import serial
import time

# --- 传感器参数配置 (根据说明书分辨率设定) ---
# S2: 烷烃 (ZC101) -> 分辨率: 1 
# S3: VOC (Z101) -> 假设为 1000ppm 量程，分辨率: 1  (若为100ppm量程请改为0.1)
# S5: 氧气 (ZE03-O2) -> 分辨率: 0.1 [cite: 376, 412]
# S7: 二氧化碳 (MH-Z19C) -> 分辨率: 1 [cite: 52]

RES_S2_ALKANES = 1.0
RES_S3_VOC = 1.0  
RES_S5_O2 = 0.1
RES_S7_CO2 = 1.0

def calculate_checksum(data):
    """
    根据说明书：(取反(字节1+字节2+...+字节13)) + 1 [cite: 797, 815]
    """
    if len(data) < 15:
        return False
    sum_val = sum(data[1:14])
    checksum = (((~sum_val) & 0xFF) + 1) & 0xFF
    return checksum == data[14]

def format_value(high, low, resolution):
    """处理 16 进制浓度并根据故障码判断 """
    raw = (high << 8) | low
    if raw == 0xFF00: # 故障码判定 
        return "故障/未连接"
    return f"{raw * resolution:.1f}"

def parse_zehs10():
    try:
        # ZEHS10 串口配置：9600, 8, N, 1 [cite: 762, 763]
        ser = serial.Serial('/dev/gas_sensor', 9600, timeout=1)
        print("--- ZEHS10 (S2:烷烃 | S3:VOC | S5:O2 | S7:CO2) 数据读取 ---")
        
        # 问答模式查询指令 [cite: 790]
        read_cmd = bytes([0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79])
        
        while True:
            ser.reset_input_buffer()
            ser.write(read_cmd)
            time.sleep(0.2) 
            
            if ser.in_waiting >= 15:
                packet = ser.read(15)
                
                # 打印原始信息 [响应用户需求]
                raw_hex = ' '.join([f'{b:02X}' for b in packet])
                print(f"\n[{time.strftime('%H:%M:%S')}] RAW: {raw_hex}")
                
                if packet[0] == 0xFF and packet[1] == 0x86:
                    if calculate_checksum(packet):
                        # 1. 气体浓度解析 (浓度 = (高*256+低) * 分辨率) 
                        s2_val = format_value(packet[2], packet[3], RES_S2_ALKANES)
                        s3_val = format_value(packet[4], packet[5], RES_S3_VOC)
                        # 注意：S7(CO2) 占用的是 S4 的位置 (字节6,7) [cite: 779, 781]
                        s7_val = format_value(packet[6], packet[7], RES_S7_CO2)
                        # 注意：S5(O2) 占用的是字节 8,9 [cite: 779, 781]
                        s5_val = format_value(packet[8], packet[9], RES_S5_O2)
                        
                        # 2. 温度解析：(高*256 + 低 - 500) * 0.1 
                        temp_raw = (packet[10] << 8) | packet[11]
                        temp = (temp_raw - 500) * 0.1
                        
                        # 3. 湿度解析：(高*256 + 低) * 0.1 
                        humi_raw = (packet[12] << 8) | packet[13]
                        humi = humi_raw * 0.1
                        
                        # 输出结果
                        print(f"  🌡️ 环境温度: {temp:.1f} °C")
                        print(f"  💧 环境湿度: {humi:.1f} %RH")
                        print(f"  🔥 烷烃浓度 (S2): {s2_val} ppm")
                        print(f"  🧪 VOC 浓度 (S3): {s3_val} ppm")
                        print(f"  💨 O2  浓度 (S5): {s5_val} %VOL")
                        print(f"  ☁️  CO2 浓度 (S7): {s7_val} ppm")
                    else:
                        print("  ⚠️ 校验和错误")
                else:
                    print("  ⚠️ 帧头错误或数据偏移")
            
            time.sleep(1) # 建议通讯周期1秒 [cite: 260, 407]

    except Exception as e:
        print(f"错误: {e}")
    finally:
        if 'ser' in locals() and ser.is_open:
            ser.close()

if __name__ == "__main__":
    parse_zehs10()