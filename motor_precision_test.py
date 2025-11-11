import requests
import time
import csv
from datetime import datetime
from 国测时栅编码器 import GuoCeShiShanEncoderReader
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

class SimpleMotorController:
    """简化版电机控制器，仅保留速度设置和状态获取"""
    
    def __init__(self, ip="192.168.4.1", timeout=5):
        self.base_url = f"http://{ip}"
        self.timeout = timeout
        self.session = requests.Session()
    
    def set_velocity(self, velocity: float) -> bool:
        """设置电机速度"""
        try:
            url = f"{self.base_url}/set_velocity"
            response = self.session.get(url, params={"value": velocity}, timeout=self.timeout)
            response.raise_for_status()
            return True
        except requests.RequestException:
            return False
    
    def get_motor_position(self) -> float:
        """获取电机位置（速度模式专用）- 先触发更新再获取数据"""
        try:
            # 1. 先调用debug接口触发数据更新
            update_url = f"{self.base_url}/debug/query_pos_speed"
            self.session.get(update_url, timeout=self.timeout)
            
            # 2. 再调用status接口获取更新后的数据
            status_url = f"{self.base_url}/api/motor_status"
            response = self.session.get(status_url, timeout=self.timeout)
            response.raise_for_status()
            data = response.json()
            return data.get("position", 0.0)
        except:
            return None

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
    
    def get_motor_position(self) -> float:
        """获取电机当前位置"""
        try:
            # 1. 先调用debug接口触发数据更新
            update_url = f"{self.base_url}/debug/query_pos_speed"
            self.session.get(update_url, timeout=self.timeout)
            
            # 2. 再调用status接口获取更新后的数据
            status_url = f"{self.base_url}/api/motor_status"
            response = self.session.get(status_url, timeout=self.timeout)
            response.raise_for_status()
            data = response.json()
            return data.get("position", 0.0)
        except:
            return None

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

class PositionStabilityDetector:
    """位置稳定性检测器，基于电机位置误差和编码器角度稳定性双重检测"""
    
    def __init__(self, position_tolerance=0.1, max_wait_time=30, check_interval=0.1, encoder_stability_samples=5, position_stability_samples=5):
        self.position_tolerance = position_tolerance  # 位置误差允许范围
        self.max_wait_time = max_wait_time  # 最大等待时间(秒)
        self.check_interval = check_interval  # 检查间隔(秒)
        self.encoder_stability_samples = encoder_stability_samples  # 编码器稳定性检测样本数
        self.position_stability_samples = position_stability_samples  # 位置稳定性检测样本数
        
    def wait_for_position_stable(self, motor_controller, target_position, encoder_reader, stop_callback=None):
        """
        等待电机到达目标位置并稳定，同时确保编码器角度稳定
        
        位置稳定要求：连续多次读数完全相同（0.01都不允许变化）
        角度稳定要求：允许0.001度范围内的小幅跳动
        
        返回: (是否稳定, 最终位置, 稳定角度)
        """
        logger.info(f"等待电机到达目标位置: {target_position} (误差范围: ±{self.position_tolerance})")
        start_time = time.time()
        
        # 稳定性检测缓存
        position_stable_readings = []  # 位置稳定性检测缓存
        encoder_stable_readings = []   # 编码器稳定性检测缓存
        position_reached = False       # 位置是否到达标志
        
        while time.time() - start_time < self.max_wait_time:
            # 检查是否需要停止
            if stop_callback and stop_callback():
                logger.info("位置稳定性检测被中断")
                return False, None, None
            
            try:
                # 1. 获取当前电机位置
                current_position = motor_controller.get_motor_position()
                if current_position is None:
                    logger.warning("获取电机位置失败，继续等待...")
                    time.sleep(self.check_interval)
                    continue
                
                # 2. 计算位置误差
                position_error = abs(current_position - target_position)
                
                # 3. 检查位置是否在允许误差范围内
                if position_error <= self.position_tolerance:
                    if not position_reached:
                        logger.info(f"电机已到达目标位置: 当前位置={current_position:.3f}, 目标位置={target_position}, 误差={position_error:.3f}")
                        position_reached = True
                    
                    # 4. 位置到达后，开始检测位置和编码器的稳定性
                    try:
                        # 读取编码器数据
                        position, angle, counting_error = encoder_reader.read_position()
                        if counting_error:
                            logger.warning("编码器计数错误，重新检测稳定性...")
                            position_stable_readings.clear()
                            encoder_stable_readings.clear()
                            time.sleep(self.check_interval)
                            continue
                        
                        # === 位置稳定性检测：要求完全相同 ===
                        position_stable_readings.append(current_position)
                        if len(position_stable_readings) > self.position_stability_samples:
                            position_stable_readings.pop(0)
                        
                        # 检查位置是否稳定（所有读数必须完全相同）
                        position_is_stable = False
                        if len(position_stable_readings) == self.position_stability_samples:
                            if all(abs(pos - position_stable_readings[0]) < 1e-10 for pos in position_stable_readings):
                                position_is_stable = True
                            else:
                                # 位置不稳定，清空重新开始
                                position_stable_readings.clear()
                        
                        # === 编码器角度稳定性检测：允许0.001度跳动 ===
                        encoder_stable_readings.append(angle)
                        if len(encoder_stable_readings) > self.encoder_stability_samples:
                            encoder_stable_readings.pop(0)
                        
                        # 检查编码器是否稳定（允许0.001度范围内的跳动）
                        encoder_is_stable = False
                        if len(encoder_stable_readings) == self.encoder_stability_samples:
                            angles_array = encoder_stable_readings
                            angle_range = max(angles_array) - min(angles_array)
                            if angle_range <= 0.001:  # 允许0.001度范围内的跳动
                                encoder_is_stable = True
                            else:
                                # 编码器不稳定，清空重新开始
                                encoder_stable_readings.clear()
                        
                        # === 双重稳定性检查 ===
                        if position_is_stable and encoder_is_stable:
                            stable_position = position_stable_readings[0]  # 使用稳定的位置值
                            stable_angle = sum(encoder_stable_readings) / len(encoder_stable_readings)  # 使用平均角度
                            logger.info(f"电机位置和编码器角度均已稳定:")
                            logger.info(f"  稳定位置: {stable_position:.3f} (连续{self.position_stability_samples}次完全相同)")
                            logger.info(f"  稳定角度: {stable_angle:.3f}° (连续{self.encoder_stability_samples}次跳动≤0.001°)")
                            return True, stable_position, stable_angle
                        
                        # 显示当前稳定性状态
                        if len(position_stable_readings) > 1 or len(encoder_stable_readings) > 1:
                            pos_status = f"位置稳定性: {len(position_stable_readings)}/{self.position_stability_samples}"
                            enc_status = f"角度稳定性: {len(encoder_stable_readings)}/{self.encoder_stability_samples}"
                            if len(encoder_stable_readings) > 1:
                                angle_range = max(encoder_stable_readings) - min(encoder_stable_readings)
                                enc_status += f" (跳动: {angle_range:.4f}°)"
                            logger.debug(f"稳定性检测中... {pos_status}, {enc_status}")
                        
                    except Exception as e:
                        logger.error(f"读取编码器数据失败: {str(e)}")
                        position_stable_readings.clear()
                        encoder_stable_readings.clear()
                        time.sleep(self.check_interval)
                        continue
                        
                else:
                    # 位置未到达，重置状态
                    position_reached = False
                    position_stable_readings.clear()
                    encoder_stable_readings.clear()
                    logger.debug(f"电机正在移动: 当前位置={current_position:.3f}, 目标位置={target_position}, 误差={position_error:.3f}")
                
                time.sleep(self.check_interval)
                
            except Exception as e:
                logger.error(f"检测过程中发生错误: {str(e)}")
                time.sleep(self.check_interval)
        
        logger.warning(f"等待{self.max_wait_time}秒后电机位置或编码器角度仍未稳定")
        return False, None, None

class VelocityPrecisionTester:
    """速度模式精度测试器"""
    
    def __init__(self, encoder_port='COM43', esp32_ip="192.168.4.1", velocity=0.1, total_samples=300, sample_interval=0.1, gui_callback=None):
        # 初始化组件
        self.simple_motor_controller = SimpleMotorController(esp32_ip)
        self.encoder_reader = GuoCeShiShanEncoderReader(port=encoder_port)
        
        # 速度模式参数
        self.velocity = velocity  # 外部转速(转/秒)
        self.total_samples = total_samples  # 采样点数
        self.sample_interval = sample_interval  # 采样间隔(秒)
        
        # GUI回调函数
        self.gui_callback = gui_callback
        
        # 数据存储
        self.test_results = []
        self.actual_angles = []
        self.angle_errors = []
        
        # 控制标志
        self.stop_requested = False
        
        # 用户说明文本（用于文件命名）
        self.user_description = "速度模式测试"
    
    def stop_test(self):
        """停止测试"""
        logger.info("收到停止测试请求")
        self.stop_requested = True
    
    def calculate_angle_change(self, angle1, angle2):
        """处理360度跳变的角度变化计算"""
        diff = angle2 - angle1
        if diff > 180:
            diff -= 360  # 358° -> 1° 实际变化3°
        elif diff < -180:
            diff += 360  # 1° -> 358° 实际变化-3°
        return diff
    
    def calculate_velocity_mode_error(self):
        """计算速度模式误差"""
        if len(self.actual_angles) < 2:
            return
        
        # 获取最后两个角度
        current_angle = self.actual_angles[-1]
        previous_angle = self.actual_angles[-2]
        
        # 计算实际角度变化（处理360度跳变）
        actual_change = self.calculate_angle_change(previous_angle, current_angle)
        
        # 理论角度变化 = 速度 * 采样间隔 * 360（转换为度）
        theoretical_change = self.velocity * self.sample_interval * 360
        
        # 角度变化误差
        error = actual_change - theoretical_change
        self.angle_errors.append(error)
    
    def run_test(self):
        """速度模式测试主循环"""
        logger.info("=== 开始速度模式精度测试 ===")
        logger.info(f"外部转速: {self.velocity}转/秒")
        logger.info(f"采样点数: {self.total_samples}")
        logger.info(f"采样间隔: {self.sample_interval}秒")
        logger.info(f"预计测试时长: {self.total_samples * self.sample_interval + 2}秒（包含等待时间）")
        
        # 连接编码器
        if not self.encoder_reader.connect():
            logger.error("连接编码器失败")
            return False
        
        try:
            # 1. 设置连续速度
            if not self.simple_motor_controller.set_velocity(self.velocity):
                logger.error("设置电机速度失败")
                return False
            
            logger.info("电机速度已设置，等待1秒后开始采集数据...")
            
            # 点击开始测试后1s才开始采点
            time.sleep(1.0)
            
            # 检查是否在等待期间被停止
            if self.stop_requested:
                logger.info("测试在等待期间被用户停止")
                return False
            
            logger.info("开始采集数据...")
            
            # 2. 按采样点数进行数据采集
            for sample_index in range(self.total_samples):
                if self.stop_requested:
                    logger.info("测试被用户停止")
                    break
                
                # 同时采集数据
                internal_position = self.simple_motor_controller.get_motor_position()
                external_angle = self.encoder_reader.read_angle()
                
                if internal_position is None or external_angle is None:
                    logger.warning(f"第{sample_index + 1}个采样点数据采集失败，跳过")
                    continue
                
                # 构造数据点（与位置模式格式一致）
                result = {
                    'position': internal_position,
                    'actual_angle': external_angle
                }
                
                # 重用现有数据处理流程
                self.test_results.append(result)
                self.actual_angles.append(external_angle)
                
                # 计算误差（从第二个点开始）
                if len(self.actual_angles) > 1:
                    self.calculate_velocity_mode_error()
                
                # GUI更新（重用现有回调）
                if self.gui_callback:
                    error = self.angle_errors[-1] if self.angle_errors else None
                    self.gui_callback(internal_position, external_angle, error, sample_index + 1)
                
                # 更新进度显示
                progress_percent = (sample_index + 1) / self.total_samples * 100
                logger.info(f"采样进度: {sample_index + 1}/{self.total_samples} ({progress_percent:.1f}%)")
                
                time.sleep(self.sample_interval)
            
            # 采点个数足够了等待1s再设置速度0
            if not self.stop_requested:
                logger.info("采样完成，等待1秒后停止电机...")
                time.sleep(1.0)
            
            # 停止电机
            self.simple_motor_controller.set_velocity(0.0)
            logger.info("电机已停止")
            
            # 重用现有保存和统计功能
            if self.test_results:
                self.save_results()
                self.print_summary()
                logger.info("=== 速度模式测试完成 ===")
                return True
            else:
                logger.error("无有效数据")
                return False
                
        except Exception as e:
            logger.error(f"测试过程中发生错误: {str(e)}")
            return False
        finally:
            # 停止电机
            self.simple_motor_controller.set_velocity(0.0)
            # 关闭编码器连接
            if self.encoder_reader.ser and self.encoder_reader.ser.is_open:
                self.encoder_reader.ser.close()
    
    def save_results(self):
        """保存测试结果到CSV文件"""
        if not self.test_results:
            logger.warning("没有测试结果需要保存")
            return
        
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        user_desc = getattr(self, 'user_description', '速度模式测试')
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
        
        logger.info("\n=== 速度模式测试结果摘要 ===")
        logger.info(f"有效采样点数: {len(self.test_results)}")
        
        if self.angle_errors:
            errors_array = np.array(self.angle_errors)
            logger.info(f"角度变化误差统计:")
            logger.info(f"  平均误差: {np.mean(errors_array):.3f}°")
            logger.info(f"  标准偏差: {np.std(errors_array):.3f}°")
            logger.info(f"  最大误差: {np.max(errors_array):.3f}°")
            logger.info(f"  最小误差: {np.min(errors_array):.3f}°")

class MotorPrecisionTester:
    """电机精度测试器"""
    
    def __init__(self, encoder_port='COM43', esp32_ip="192.168.4.1", reduction_ratio=19.2434, internal_motor_param=8, enable_plot=False, enable_disable_per_position=False, angle_jump_threshold=180.0, step_interval=0.8, position_tolerance=0.1):
        # 初始化组件
        self.motor_controller = MotorController(esp32_ip)
        self.encoder_reader = GuoCeShiShanEncoderReader(port=encoder_port)
        self.stability_detector = EncoderStabilityDetector()
        self.position_detector = PositionStabilityDetector(position_tolerance)
        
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
        self.actual_positions = []  # 用于计算变化量的实际位置数据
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
        
        # 3. 等待位置稳定 - 使用智能位置监控和编码器稳定性双重检测
        is_stable, final_position, stable_angle = self.position_detector.wait_for_position_stable(
            self.motor_controller, 
            position,
            self.encoder_reader,
            stop_callback=lambda: self.stop_requested
        )
        
        if not is_stable:
            logger.error(f"位置 {position}: 电机位置或编码器角度未能稳定")
            if self.enable_disable_per_position:
                self.motor_controller.disable_motor()
            return None
        
        # 如果启用每个位置的使能/失能模式，现在失能电机
        if self.enable_disable_per_position:
            success, msg = self.motor_controller.disable_motor()
            if not success:
                logger.error(f"失能电机失败: {msg}")
            time.sleep(0.5)  # 等待失能完成
        
        # 4. 使用双重稳定检测已获得的稳定角度进行后续处理
        # stable_angle已通过position_detector获得，无需再次检测编码器稳定性
        
        if stable_angle is not None:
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
                actual_angle_change = stable_angle - self.actual_angles[-1]
                
                # 实际位置变化
                actual_position_change = final_position - self.actual_positions[-1]
                
                # 理论角度变化 = 实际位置变化 * 角度转换因子
                angle_per_step = 360 / self.reduction_ratio / self.internal_motor_param
                theoretical_change = actual_position_change * angle_per_step
                
                # 角度变化误差 = 实际角度变化 - 理论角度变化
                angle_error = actual_angle_change - theoretical_change
                self.angle_errors.append(angle_error)
                
                logger.debug(f"变化计算: 位置变化={actual_position_change:.3f}, 角度变化={actual_angle_change:.3f}°, 理论变化={theoretical_change:.3f}°, 误差={angle_error:.3f}°")
            
            # 添加到动态绘图数据
            self.actual_angles.append(stable_angle)
            self.actual_positions.append(final_position)
            
            # 更新动态绘图
            self.update_plot()
            
            result = {
                'position': final_position,  # 使用实际到达的位置
                'actual_angle': stable_angle
            }
            
            if len(self.actual_angles) > 1:
                actual_angle_change = stable_angle - self.actual_angles[-2]  # 使用-2因为已经添加了新角度
                actual_position_change = final_position - self.actual_positions[-2]
                angle_per_step = 360 / self.reduction_ratio / self.internal_motor_param
                theoretical_change = actual_position_change * angle_per_step
                logger.info(f"目标位置 {position} -> 实际位置 {final_position:.3f}: 实际角度={stable_angle:.3f}°, 位置变化={actual_position_change:.3f}, 角度变化={actual_angle_change:.3f}°, 理论变化={theoretical_change:.3f}°, 变化误差={angle_error:.3f}°")
            else:
                logger.info(f"目标位置 {position} -> 实际位置 {final_position:.3f}: 实际角度={stable_angle:.3f}° (起始点)")
            return result
        else:
            logger.error(f"位置 {position}: 电机位置或编码器角度未能稳定")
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
    reduction_ratio_input = input("请输入外部减速比 (默认: 19.2434): ").strip()
    if reduction_ratio_input:
        try:
            reduction_ratio = float(reduction_ratio_input)
        except ValueError:
            print("输入无效，使用默认值19.2434")
            reduction_ratio = 19.2434
    else:
        reduction_ratio = 19.2434
    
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
    
    # 设置位置误差阈值
    position_tolerance_input = input("请输入位置误差阈值 (电机步数, 默认: 0.1): ").strip()
    if position_tolerance_input:
        try:
            position_tolerance = float(position_tolerance_input)
        except ValueError:
            print("输入无效，使用默认值0.1")
            position_tolerance = 0.1
    else:
        position_tolerance = 0.1
    
    print(f"使用减速比: {reduction_ratio}")
    print(f"内部电机参数: {internal_motor_param}")
    print(f"步长间隔: {step_interval}")
    theoretical_step = (360 / reduction_ratio / internal_motor_param) * step_interval
    print(f"理论步长: {theoretical_step:.5f}°")
    print(f"动态绘图: {'启用' if enable_plot else '禁用'}")
    print(f"电机控制模式: {'每个位置单独使能/失能' if enable_disable_per_position else '一次性使能/失能'}")
    print(f"角度跳变检测阈值: {angle_jump_threshold}°")
    print(f"位置误差阈值: {position_tolerance}步")
    
    # 创建测试器
    tester = MotorPrecisionTester(encoder_port, esp32_ip, reduction_ratio, internal_motor_param, enable_plot, enable_disable_per_position, angle_jump_threshold, step_interval, position_tolerance)
    
    # 开始测试
    input("按回车键开始测试...")
    tester.run_test()

if __name__ == "__main__":
    main()