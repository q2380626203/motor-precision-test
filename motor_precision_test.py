import requests
import time
import csv
from datetime import datetime
from 读多摩川编码器 import TamagawaEncoderReader
import threading
import logging
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib import rcParams
import numpy as np

# 配置日志
logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)

# 设置中文字体
rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans']
rcParams['axes.unicode_minus'] = False

class MotorController:
    """电机控制器 - 通过WiFi HTTP接口控制ESP32"""
    
    def __init__(self, esp32_ip="192.168.4.1", timeout=10):
        self.base_url = f"http://{esp32_ip}"
        self.timeout = timeout
        self.session = requests.Session()
        
    def _send_request(self, endpoint, description=""):
        """发送HTTP请求到ESP32"""
        try:
            url = f"{self.base_url}{endpoint}"
            response = self.session.get(url, timeout=self.timeout)
            response.raise_for_status()
            logger.info(f"{description} - 响应: {response.text}")
            return True, response.text
        except requests.RequestException as e:
            logger.error(f"{description} - 失败: {str(e)}")
            return False, str(e)
    
    def enable_motor(self):
        """使能电机"""
        return self._send_request("/enable", "使能电机")
    
    def disable_motor(self):
        """失能电机"""
        return self._send_request("/disable", "失能电机")
    
    def set_position(self, position):
        """设置电机位置"""
        return self._send_request(f"/set_position?value={position}", f"设置位置到 {position}")
    
    def clear_errors(self):
        """清除电机错误"""
        return self._send_request("/clear", "清除电机错误")
    
    def get_motor_status(self):
        """获取电机状态（检查ESP32连通性）"""
        try:
            # 简单发送一个请求来检查连通性，使用一个轻量级的端点
            response = self.session.get(f"{self.base_url}/", timeout=self.timeout)
            if response.status_code == 200:
                logger.info("ESP32连接正常")
                return True, "ESP32连接正常"
            else:
                logger.warning(f"ESP32响应异常: {response.status_code}")
                return False, f"ESP32响应异常: {response.status_code}"
        except requests.RequestException as e:
            logger.error(f"ESP32连接失败: {str(e)}")
            return False, f"ESP32连接失败: {str(e)}"

class EncoderStabilityDetector:
    """编码器稳定性检测器"""
    
    def __init__(self, stability_samples=5, max_wait_time=30):
        self.stability_samples = stability_samples  # 连续稳定样本数
        self.max_wait_time = max_wait_time  # 最大等待时间(秒)
        
    def wait_for_stability(self, encoder_reader, stop_callback=None):
        """
        等待编码器角度小数点后3位稳定
        返回: (是否稳定, 稳定角度值)
        """
        logger.info("等待编码器角度稳定...")
        start_time = time.time()
        stable_readings = []
        
        while time.time() - start_time < self.max_wait_time:
            # 检查是否需要停止
            if stop_callback and stop_callback():
                logger.info("编码器稳定性检测被中断")
                return False, None
            try:
                position, angle, counting_error = encoder_reader.read_position()
                if counting_error:
                    logger.warning("编码器计数错误，继续等待...")
                    time.sleep(0.1)
                    continue
                
                # 取小数点后三位
                angle_3decimal = round(angle, 3)
                stable_readings.append(angle_3decimal)
                
                # 保持最近的stability_samples个读数
                if len(stable_readings) > self.stability_samples:
                    stable_readings.pop(0)
                
                # 检查是否稳定（所有读数相同）
                if len(stable_readings) == self.stability_samples:
                    if all(reading == stable_readings[0] for reading in stable_readings):
                        logger.info(f"编码器角度稳定: {angle_3decimal:.3f}°")
                        return True, angle_3decimal
                    else:
                        # 清空不稳定的读数，重新开始计数
                        stable_readings.clear()
                
                time.sleep(0.05)  # 20Hz采样
                
            except Exception as e:
                logger.error(f"读取编码器数据失败: {str(e)}")
                time.sleep(0.1)
        
        logger.warning(f"等待{self.max_wait_time}秒后编码器仍未稳定")
        return False, None

class MotorPrecisionTester:
    """电机精度测试器"""
    
    def __init__(self, encoder_port='COM43', esp32_ip="192.168.4.1", reduction_ratio=19.24, internal_motor_param=8, enable_plot=False, enable_disable_per_position=False, angle_jump_threshold=180.0, step_interval=0.8):
        # 初始化组件
        self.motor_controller = MotorController(esp32_ip)
        self.encoder_reader = TamagawaEncoderReader(encoder_port)
        self.stability_detector = EncoderStabilityDetector()
        
        # 测试配置
        self.step_interval = step_interval  # 步长间隔（电机步数）
        self.test_positions = [32 + x * step_interval for x in range(int((176-32)/step_interval) + 1)]  # 32到176，使用可配置间隔
        self.position_stable_time = 5.0  # 位置稳定等待时间
        
        # 减速比配置
        self.reduction_ratio = reduction_ratio
        self.internal_motor_param = internal_motor_param
        self.theoretical_step = (360 / reduction_ratio / internal_motor_param) * step_interval  # 理论步长
        
        # 用户说明文本（用于文件命名）
        self.user_description = "测试"
        
        # 数据存储
        self.test_results = []
        self.actual_angles = []  # 用于动态绘图的实际角度数据
        self.angle_errors = []   # 用于动态绘图的误差数据
        self.skipped_positions = []  # 跳过的位置（因角度跳变）
        
        # 动态绘图配置
        self.enable_plot = enable_plot
        self.fig = None
        self.ax = None
        self.line = None
        self.plot_thread = None
        
        # 电机控制模式
        self.enable_disable_per_position = enable_disable_per_position  # 是否每个位置都使能/失能
        
        # 角度跳变检测
        self.angle_jump_threshold = angle_jump_threshold  # 角度跳变阈值（度）
        
        # 控制标志
        self.stop_requested = False
        
    def calculate_theoretical_angle(self, position):
        """计算理论角度"""
        return position * (360 / self.reduction_ratio) / self.internal_motor_param
    
    def stop_test(self):
        """停止测试"""
        logger.info("收到停止测试请求")
        self.stop_requested = True
    
    def setup_dynamic_plot(self):
        """设置动态绘图"""
        if not self.enable_plot:
            return
        
        plt.ion()  # 开启交互模式
        self.fig, self.ax = plt.subplots(figsize=(10, 6))
        self.ax.set_xlabel('实际角度 (°)')
        self.ax.set_ylabel('角度变化误差 (°)')
        self.ax.set_title(f'实时角度变化误差 (实际变化-理论变化)\n减速比: {self.reduction_ratio}, 内部参数: {self.internal_motor_param}, 步长间隔: {self.step_interval}, 理论步长: {self.theoretical_step:.5f}°')
        self.ax.grid(True, alpha=0.3)
        self.ax.axhline(y=0, color='k', linestyle='--', alpha=0.5)
        
        # 初始化空线条
        self.line, = self.ax.plot([], [], 'b-', linewidth=2)
        
        plt.show()
        logger.info("动态绘图已启动")
    
    def update_plot(self):
        """更新动态绘图"""
        if not self.enable_plot or len(self.actual_angles) < 2:
            return
        
        try:
            # 更新线条数据
            self.line.set_data(self.actual_angles[1:], self.angle_errors)
            
            # 自动调整坐标轴范围
            if len(self.actual_angles) > 1:
                self.ax.relim()
                self.ax.autoscale_view()
            
            # 刷新图表
            self.fig.canvas.draw()
            self.fig.canvas.flush_events()
            
        except Exception as e:
            logger.error(f"更新绘图失败: {str(e)}")
    
    def test_single_position(self, position):
        """测试单个位置的精度"""
        logger.info(f"\n=== 测试位置: {position} ===")
        
        # 检查是否需要停止
        if self.stop_requested:
            return None
        
        # 如果启用每个位置的使能/失能模式
        if self.enable_disable_per_position:
            # 1. 使能电机
            success, msg = self.motor_controller.enable_motor()
            if not success:
                logger.error(f"使能电机失败: {msg}")
                return None
            time.sleep(0.5)  # 等待使能完成
            
            # 检查是否需要停止
            if self.stop_requested:
                self.motor_controller.disable_motor()
                return None
        
        # 2. 移动到目标位置
        success, msg = self.motor_controller.set_position(position)
        if not success:
            logger.error(f"设置位置失败: {msg}")
            if self.enable_disable_per_position:
                self.motor_controller.disable_motor()
            return None
        
        # 3. 等待位置稳定
        logger.info(f"等待{self.position_stable_time}秒位置稳定...")
        for i in range(int(self.position_stable_time * 10)):  # 0.1秒间隔检查
            if self.stop_requested:
                if self.enable_disable_per_position:
                    self.motor_controller.disable_motor()
                return None
            time.sleep(0.1)
        
        # 如果启用每个位置的使能/失能模式，现在失能电机
        if self.enable_disable_per_position:
            success, msg = self.motor_controller.disable_motor()
            if not success:
                logger.error(f"失能电机失败: {msg}")
            time.sleep(0.5)  # 等待失能完成
        
        # 5. 等待编码器稳定并记录
        is_stable, stable_angle = self.stability_detector.wait_for_stability(
            self.encoder_reader, 
            stop_callback=lambda: self.stop_requested
        )
        
        if is_stable:
            # 检查角度跳变（除了第一个点）
            if len(self.actual_angles) > 0:
                actual_change = stable_angle - self.actual_angles[-1]
                # 检查是否发生角度跳变
                if abs(actual_change) > self.angle_jump_threshold:
                    logger.warning(f"位置 {position}: 检测到角度跳变 ({self.actual_angles[-1]:.3f}° -> {stable_angle:.3f}°, 变化: {actual_change:.3f}°), 跳过此点")
                    self.skipped_positions.append({
                        'position': position,
                        'previous_angle': self.actual_angles[-1],
                        'current_angle': stable_angle,
                        'angle_change': actual_change
                    })
                    return None
            
            # 计算角度变化误差（除了第一个点）
            angle_error = 0
            if len(self.actual_angles) > 0:  # 不是第一个点
                # 实际角度变化
                actual_change = stable_angle - self.actual_angles[-1]
                # 理论角度变化 = 理论步长
                theoretical_change = self.theoretical_step
                # 角度变化误差 = 实际角度变化 - 理论角度变化
                angle_error = actual_change - theoretical_change
                self.angle_errors.append(angle_error)
            
            # 添加到动态绘图数据
            self.actual_angles.append(stable_angle)
            
            # 更新动态绘图
            self.update_plot()
            
            result = {
                'position': position,
                'actual_angle': stable_angle
            }
            
            if len(self.actual_angles) > 1:
                actual_change = stable_angle - self.actual_angles[-2]  # 使用-2因为已经添加了新角度
                logger.info(f"位置 {position}: 实际角度={stable_angle:.3f}°, 实际变化={actual_change:.3f}°, 理论变化={self.theoretical_step:.3f}°, 变化误差={angle_error:.3f}°")
            else:
                logger.info(f"位置 {position}: 实际角度={stable_angle:.3f}° (起始点)")
            return result
        else:
            logger.error(f"位置 {position}: 编码器角度未稳定")
            return None
    
    def run_test(self):
        """运行完整的精度测试"""
        logger.info("=== 开始电机精度测试 ===")
        logger.info(f"减速比: {self.reduction_ratio}, 内部电机参数: {self.internal_motor_param}, 步长间隔: {self.step_interval}, 理论步长: {self.theoretical_step:.5f}°")
        logger.info(f"测试位置点: {len(self.test_positions)}个点")
        
        # 设置动态绘图
        self.setup_dynamic_plot()
        
        # 连接编码器
        if not self.encoder_reader.connect():
            logger.error("连接编码器失败")
            return False
        
        # 清除电机错误
        self.motor_controller.clear_errors()
        time.sleep(1)
        
        # 根据模式决定是否在测试开始时使能电机
        if not self.enable_disable_per_position:
            # 一次性使能模式：在测试开始时使能电机一次（整个测试过程中保持使能）
            success, msg = self.motor_controller.enable_motor()
            if not success:
                logger.error(f"使能电机失败: {msg}")
                self.encoder_reader.ser.close() if self.encoder_reader.ser and self.encoder_reader.ser.is_open else None
                return False
            
            logger.info("电机已使能，开始测试（一次性使能模式）")
            time.sleep(0.5)  # 等待使能完成
        else:
            logger.info("开始测试（每个位置单独使能/失能模式）")
        
        try:
            # 逐个测试每个位置
            for i, position in enumerate(self.test_positions):
                # 检查是否需要停止
                if self.stop_requested:
                    logger.info("测试被用户停止")
                    break
                    
                logger.info(f"\n进度: {i+1}/{len(self.test_positions)}")
                
                result = self.test_single_position(position)
                if result:
                    self.test_results.append(result)
                else:
                    logger.warning(f"位置 {position} 测试失败，跳过")
                
                # 检查是否需要停止（在等待间隔前再次检查）
                if self.stop_requested:
                    logger.info("测试被用户停止")
                    break
                
                # 测试间隔
                if i < len(self.test_positions) - 1:
                    time.sleep(2)
            
            # 保存测试结果（即使被停止也要保存已有结果）
            if self.test_results:
                self.save_results()
                self.print_summary()
            
            if self.stop_requested:
                logger.info("=== 精度测试被停止 ===")
                return False
            else:
                logger.info("=== 精度测试完成 ===")
                return True
            
        except KeyboardInterrupt:
            logger.info("测试被用户中断")
            return False
        except Exception as e:
            logger.error(f"测试过程中发生错误: {str(e)}")
            return False
        finally:
            # 根据模式决定是否需要失能电机
            if not self.enable_disable_per_position:
                # 一次性使能模式：在测试结束时失能电机
                success, msg = self.motor_controller.disable_motor()
                if success:
                    logger.info("电机已失能（测试结束）")
                else:
                    logger.error(f"失能电机失败: {msg}")
            else:
                logger.info("测试结束（每个位置单独使能/失能模式，无需额外失能）")
            # 关闭编码器连接
            if self.encoder_reader.ser and self.encoder_reader.ser.is_open:
                self.encoder_reader.ser.close()
            # 保持绘图窗口打开
            if self.enable_plot:
                plt.ioff()  # 关闭交互模式
                plt.show()  # 保持窗口显示
    
    def save_results(self):
        """保存测试结果到CSV文件"""
        if not self.test_results:
            logger.warning("没有测试结果需要保存")
            return
        
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        user_desc = getattr(self, 'user_description', '测试')
        filename = f"{user_desc}_{timestamp}.csv"
        
        with open(filename, 'w', newline='', encoding='utf-8') as csvfile:
            fieldnames = ['position', 'actual_angle']
            writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
            
            writer.writeheader()
            writer.writerows(self.test_results)
        
        logger.info(f"测试结果已保存到: {filename}")
    
    def print_summary(self):
        """打印测试结果摘要"""
        if not self.test_results:
            return
        
        logger.info("\n=== 测试结果摘要 ===")
        logger.info(f"有效测试点数: {len(self.test_results)}")
        if self.skipped_positions:
            logger.info(f"跳过的点数（角度跳变）: {len(self.skipped_positions)}")
            logger.info("跳过的位置详情:")
            for skipped in self.skipped_positions:
                logger.info(f"  位置 {skipped['position']}: {skipped['previous_angle']:.3f}° -> {skipped['current_angle']:.3f}° (变化: {skipped['angle_change']:.3f}°)")
        
        logger.info("有效位置 -> 实际角度:")
        for result in self.test_results:
            logger.info(f"  {result['position']} -> {result['actual_angle']:.3f}°")

def main():
    """主函数"""
    print("电机精度测试程序")
    print("确保ESP32热点已启动，编码器已连接")
    
    # 配置参数
    encoder_port = input("请输入编码器串口号 (默认: COM43): ").strip() or 'COM43'
    esp32_ip = input("请输入ESP32 IP地址 (默认: 192.168.4.1): ").strip() or '192.168.4.1'
    
    # 输入减速比
    reduction_ratio_input = input("请输入外部减速比 (默认: 19.24): ").strip()
    if reduction_ratio_input:
        try:
            reduction_ratio = float(reduction_ratio_input)
        except ValueError:
            print("输入无效，使用默认值19.24")
            reduction_ratio = 19.24
    else:
        reduction_ratio = 19.24
    
    # 输入内部电机参数
    internal_motor_param_input = input("请输入内部电机参数 (默认: 8): ").strip()
    if internal_motor_param_input:
        try:
            internal_motor_param = float(internal_motor_param_input)
        except ValueError:
            print("输入无效，使用默认值8")
            internal_motor_param = 8
    else:
        internal_motor_param = 8
    
    # 输入步长间隔
    step_interval_input = input("请输入步长间隔（电机步数，默认: 0.8): ").strip()
    if step_interval_input:
        try:
            step_interval = float(step_interval_input)
        except ValueError:
            print("输入无效，使用默认值0.8")
            step_interval = 0.8
    else:
        step_interval = 0.8
    
    # 是否启用动态绘图
    plot_choice = input("是否启用实时动态绘图? (y/n, 默认: y): ").strip().lower()
    enable_plot = plot_choice != 'n'
    
    # 选择电机控制模式
    print("\n电机控制模式选择:")
    print("1. 一次性使能/失能模式 (默认) - 测试开始时使能一次，结束时失能一次")
    print("2. 每个位置单独使能/失能模式 - 每个测试位置都会使能和失能电机")
    mode_choice = input("请选择模式 (1/2, 默认: 1): ").strip()
    enable_disable_per_position = mode_choice == '2'
    
    # 设置角度跳变阈值
    angle_jump_input = input("请输入角度跳变检测阈值 (度, 默认: 180): ").strip()
    if angle_jump_input:
        try:
            angle_jump_threshold = float(angle_jump_input)
        except ValueError:
            print("输入无效，使用默认值180°")
            angle_jump_threshold = 180.0
    else:
        angle_jump_threshold = 180.0
    
    print(f"使用减速比: {reduction_ratio}")
    print(f"内部电机参数: {internal_motor_param}")
    print(f"步长间隔: {step_interval}")
    theoretical_step = (360 / reduction_ratio / internal_motor_param) * step_interval
    print(f"理论步长: {theoretical_step:.5f}°")
    print(f"动态绘图: {'启用' if enable_plot else '禁用'}")
    print(f"电机控制模式: {'每个位置单独使能/失能' if enable_disable_per_position else '一次性使能/失能'}")
    print(f"角度跳变检测阈值: {angle_jump_threshold}°")
    
    # 创建测试器
    tester = MotorPrecisionTester(encoder_port, esp32_ip, reduction_ratio, internal_motor_param, enable_plot, enable_disable_per_position, angle_jump_threshold, step_interval)
    
    # 开始测试
    input("按回车键开始测试...")
    tester.run_test()

if __name__ == "__main__":
    main()