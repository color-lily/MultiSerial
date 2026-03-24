import yaml
import serial
import threading
import time
import struct
import random
import sys
import os
from collections import defaultdict

# ================= 需求1: 配置管理 =================
def load_config(file_path="config.yaml"):
    # 为了兼容打包后的 exe，寻找配置文件的位置
    if getattr(sys, 'frozen', False):
        base_dir = os.path.dirname(sys.executable)
    else:
        base_dir = os.path.dirname(os.path.abspath(__file__))
    
    actual_path = os.path.join(base_dir, file_path)
    
    try:
        with open(actual_path, "r", encoding="utf-8") as f:
            config = yaml.safe_load(f)
    except FileNotFoundError:
        print(f"Error: 配置文件 {actual_path} 不存在！请在同目录下创建 config.yaml")
        input("按任意键退出...")
        sys.exit(1)
    except yaml.YAMLError as exc:
        print(f"Error: 配置文件格式错误: {exc}")
        input("按任意键退出...")
        sys.exit(1)

    required_keys = ['serial', 'modbus', 'telemetry', 'telecontrol', 'test_params']
    for key in required_keys:
        if key not in config:
            print(f"Error: 配置文件缺失必填字段: '{key}'")
            input("按任意键退出...")
            sys.exit(1)
            
    return config

# ================= 需求2: Modbus-RTU 核心计算 =================
def compute_crc(data: bytes) -> bytes:
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if (crc & 1) != 0:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return struct.pack('<H', crc)

def build_read_holding_registers(slave_id, start_addr, count):
    """ 功能码 0x03: 读保持寄存器 """
    frame = struct.pack('>BBHH', slave_id, 0x03, start_addr, count)
    return frame + compute_crc(frame)

def build_write_multiple_registers(slave_id, start_addr, count, values):
    """ 功能码 0x10: 写多个寄存器 """
    byte_count = count * 2
    frame = bytearray(struct.pack('>BBHHB', slave_id, 0x10, start_addr, count, byte_count))
    for val in values:
        frame.extend(struct.pack('>H', val))
    return bytes(frame) + compute_crc(frame)

def verify_response(request, response, expected_fc):
    """ 验证响应报文 """
    if len(response) < 4:
        return False, "TIMEOUT or TOO_SHORT"
        
    # CRC 验证
    resp_data = response[:-2]
    resp_crc = response[-2:]
    if compute_crc(resp_data) != resp_crc:
        return False, "CRC_ERROR"
        
    slave_id, fc = response[0], response[1]
    if slave_id != request[0] or fc != expected_fc:
        return False, "ADDR_OR_FC_MISMATCH"
        
    # 错误码判断 (最高位置1)
    if fc & 0x80:
        return False, "MODBUS_EXCEPTION"
        
    return True, "OK"

# ================= 需求4 & 5: 测试执行与统计引擎 =================
class StatisticsEngine:
    def __init__(self):
        self.lock = threading.Lock()
        # 结构: stats[port][scene] = {"sent":0, "lost_timeout":0, "lost_crc":0, "delays":[]}
        self.stats = defaultdict(lambda: defaultdict(lambda: {
            "sent": 0, "lost_timeout": 0, "lost_crc": 0, "delays": []
        }))

    def record(self, port, scene, status, delay=None):
        with self.lock:
            s = self.stats[port][scene]
            s["sent"] += 1
            if status == "TIMEOUT or TOO_SHORT":
                s["lost_timeout"] += 1
            elif status == "CRC_ERROR":
                s["lost_crc"] += 1
            elif delay is not None:
                s["delays"].append(delay)

    def generate_report(self):
        print("\n" + "="*80)
        print(" " * 32 + "测试统计报告")
        print("="*80)
        
        for port, scenes in self.stats.items():
            print(f"\n>>> 串口通信通道: {port}")
            for scene, s in scenes.items():
                sent = s["sent"]
                lost = s["lost_timeout"] + s["lost_crc"]
                loss_rate = (lost / sent * 100) if sent > 0 else 0
                
                delays = s["delays"]
                if not delays:
                    min_d, max_d, avg_d = "N/A", "N/A", "N/A"
                    dist = "N/A"
                else:
                    min_d = min(delays)
                    max_d = max(delays)
                    avg_d = sum(delays) / len(delays)
                    
                    b1 = len([d for d in delays if 0 <= d < 50])
                    b2 = len([d for d in delays if 50 <= d < 100])
                    b3 = len([d for d in delays if 100 <= d < 200])
                    b4 = len([d for d in delays if 200 <= d < 500])
                    b5 = len([d for d in delays if d >= 500])
                    dist = f"0-50ms:{b1} | 50-100ms:{b2} | 100-200ms:{b3} | 200-500ms:{b4} | >500ms:{b5}"

                print(f"  [测试场景] {scene}")
                print(f"    - 报文统计: 发送={sent}, 丢包={lost} (超时={s['lost_timeout']}, CRC错={s['lost_crc']})")
                print(f"    - 丢 包 率: {loss_rate:.2f}%")
                if delays:
                    print(f"    - 延迟(ms): Min={min_d:.1f}, Max={max_d:.1f}, Avg={avg_d:.1f}")
                    print(f"    - 延迟分布: {dist}")
                else:
                    print("    - 延迟(ms): N/A (此场景无成功响应)")

# ================= 需求3: 串口通信线程 =================
def serial_worker(port_name, config, stats_engine: StatisticsEngine, active_ports_count: int):
    slave_id = config['modbus']['slave_id']
    repeat_times = config['test_params']['repeat_times']
    min_ms = config['test_params']['interval_min_ms']
    max_ms = config['test_params']['interval_max_ms']
    
    try:
        ser = serial.Serial(
            port=port_name,
            baudrate=config['serial']['baudrate'],
            bytesize=config['serial']['bytesize'],
            parity=config['serial']['parity'],
            stopbits=config['serial']['stopbits'],
            timeout=config['serial']['timeout']
        )
    except serial.SerialException as e:
        print(f"[{port_name}] 串口打开失败: {e}\n  ---> 将跳过此串口的测试。")
        return

    def execute_test(scene_name, request_frame, expected_fc):
        print(f"[{port_name}] 开始测试场景 -> {scene_name}")
        consecutive_timeouts = 0
        for idx in range(repeat_times):
            wait_time = random.uniform(min_ms, max_ms) / 1000.0
            time.sleep(wait_time)
            
            start_time = time.time()
            try:
                # 打印发送的报文 (HEX 格式)
                req_hex = request_frame.hex(' ').upper()
                print(f"[{port_name}][{idx+1}/{repeat_times}] TX: {req_hex}")
                
                ser.write(request_frame)
                ser.flush()
                # 根据配置的 timeout 阻塞等待，实际开发中建议结合 Modbus 协议长度精确控制
                response = ser.read(1024) 
                delay_ms = (time.time() - start_time) * 1000
                
                # 打印接收的报文
                if response:
                    print(f"[{port_name}][{idx+1}/{repeat_times}] RX: {response.hex(' ').upper()} (延迟: {delay_ms:.1f}ms)")
                    consecutive_timeouts = 0
                else:
                    print(f"[{port_name}][{idx+1}/{repeat_times}] RX: [超时无响应数据]")
                    consecutive_timeouts += 1
                
                is_ok, status = verify_response(request_frame, response, expected_fc)
                if is_ok:
                    stats_engine.record(port_name, scene_name, status, delay=delay_ms)
                else:
                    stats_engine.record(port_name, scene_name, status)
            except Exception as e:
                stats_engine.record(port_name, scene_name, "TIMEOUT or TOO_SHORT")
                consecutive_timeouts += 1
            
            # 每 50 次打印一下进度，防止看起来像卡死
            if (idx + 1) % 50 == 0:
                print(f"[{port_name}] 进度: {idx + 1} / {repeat_times}")
                
            # 连续3次未收到响应则终止向该串口继续通信
            if consecutive_timeouts >= 3:
                print(f"\n[!] 警告: {port_name} 连续 3 次未收到响应，已终止该串口的所有后续测试！\n")
                return False
        
        print(f"[{port_name}] 场景完成 -> {scene_name}")
        return True

    try:
        # 1. 遥测读取场景 (0x03)
        telemetry_start = config['telemetry']['start_address']
        for count in config['telemetry']['counts']:
            scene = f"并行串口数:{active_ports_count} | 遥测(0x03) 地址:{telemetry_start} 个数:{count}"
            req = build_read_holding_registers(slave_id, telemetry_start, count)
            if not execute_test(scene, req, 0x03):
                return

        # 2. 遥调写入场景 (0x10)
        telecontrol_start = config['telecontrol']['start_address']
        for count in config['telecontrol']['counts']:
            scene = f"并行串口数:{active_ports_count} | 遥调(0x10) 地址:{telecontrol_start} 个数:{count}"
            dummy_values = [i % 65535 for i in range(count)] # 填充测试数据
            req = build_write_multiple_registers(slave_id, telecontrol_start, count, dummy_values)
            if not execute_test(scene, req, 0x10):
                return
            
    finally:
        ser.close()
        print(f"[{port_name}] 测试完成.")

# ================= 启动主函数 =================
def main():
    print("RTU 测试软件启动中...")
    config = load_config()
    stats_engine = StatisticsEngine()
    
    target_ports = config['serial']['ports']
    if not target_ports:
        print("Error: 未配置任何测试串口。")
        sys.exit(1)
        
    print(f"总计配置了 {len(target_ports)} 个串口，将依次测试 1 到 {len(target_ports)} 个串口并发的场景...")
    
    # 按照需求4第1条：分别测试同时与 1、2、...、N 个串口通信的场景
    for active_ports_count in range(1, len(target_ports) + 1):
        current_ports = target_ports[:active_ports_count]
        print(f"\n[测试阶段] 开始执行并发数: {active_ports_count} 的测试，使用串口: {current_ports}")
        
        threads = []
        for port in current_ports:
            t = threading.Thread(
                target=serial_worker, 
                args=(port, config, stats_engine, active_ports_count),
                daemon=True
            )
            threads.append(t)
            t.start()

        # 等待该并发场景下所有串口测试完成
        for t in threads:
            t.join()
            
        print(f"[测试阶段] 并发数: {active_ports_count} 的测试已完成。")

    # 打印最终统计数据
    stats_engine.generate_report()
    input("\n所有测试已完成，按回车键(Enter)退出...")

if __name__ == "__main__":
    main()
