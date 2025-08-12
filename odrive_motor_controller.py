#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
基于ODrive的电机控制器
支持命令格式：M0失能 M1使能 G1X12位置模式 G1F12速度模式 G1T12力矩模式
"""

import odrive
import time
import logging
import re
from typing import Optional
from enum import Enum

class MotorMode(Enum):
    """电机控制模式"""
    VELOCITY = 2    # 速度模式
    POSITION = 3    # 位置模式  
    TORQUE = 1      # 力矩模式

class ODriveMotorController:
    """
    基于ODrive的电机控制器
    """
    
    def __init__(self, axis_id: int = 0):
        """
        初始化ODrive电机控制器
        
        Args:
            axis_id: 轴ID (0或1)
        """
        self.axis_id = axis_id
        self.odrv = None
        self.axis = None
        self.current_mode = None
        
        # 日志设置
        self.logger = logging.getLogger(__name__)
        
    def connect(self) -> bool:
        """连接ODrive设备"""
        try:
            self.logger.info("正在搜索ODrive设备...")
            self.odrv = odrive.find_any()
            
            if self.odrv is None:
                self.logger.error("未找到ODrive设备")
                return False
            
            # 获取指定轴
            if self.axis_id == 0:
                self.axis = self.odrv.axis0
            elif self.axis_id == 1:
                self.axis = self.odrv.axis1
            else:
                self.logger.error(f"无效的轴ID: {self.axis_id}")
                return False
            
            self.logger.info(f"ODrive连接成功，轴ID: {self.axis_id}")
            self.logger.info(f"设备序列号: {self.odrv.serial_number}")
            
            return True
            
        except Exception as e:
            self.logger.error(f"ODrive连接失败: {e}")
            return False
    
    def disconnect(self):
        """断开ODrive连接"""
        if self.odrv:
            try:
                self.odrv.release()
            except:
                pass
            self.odrv = None
            self.axis = None
        self.logger.info("ODrive已断开连接")
    
    def enable_motor(self) -> bool:
        """使能电机"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            # 设置为闭环控制状态
            self.axis.requested_state = 8  # AXIS_STATE_CLOSED_LOOP_CONTROL
            self.logger.info("电机已使能")
            return True
        except Exception as e:
            self.logger.error(f"电机使能失败: {e}")
            return False
    
    def disable_motor(self) -> bool:
        """失能电机"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            # 设置为空闲状态
            self.axis.requested_state = 1  # AXIS_STATE_IDLE
            self.logger.info("电机已失能")
            return True
        except Exception as e:
            self.logger.error(f"电机失能失败: {e}")
            return False
    
    def set_position_mode(self) -> bool:
        """设置位置模式"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            # 配置为位置控制模式
            self.axis.controller.config.input_mode = 3  # INPUT_MODE_POS_FILTER
            self.axis.controller.config.control_mode = 3  # CONTROL_MODE_POSITION_CONTROL
            self.current_mode = MotorMode.POSITION
            self.logger.info("电机已设置为位置模式")
            return True
        except Exception as e:
            self.logger.error(f"设置位置模式失败: {e}")
            return False
    
    def set_position(self, position: float) -> bool:
        """设置目标位置 (转)"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            self.axis.controller.input_pos = position
            self.logger.info(f"目标位置设置为: {position:.2f} 转")
            return True
        except Exception as e:
            self.logger.error(f"设置目标位置失败: {e}")
            return False
    
    def set_velocity_mode(self) -> bool:
        """设置速度模式"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            # 配置为速度控制模式
            self.axis.controller.config.input_mode = 2  # INPUT_MODE_VEL_RAMP
            self.axis.controller.config.control_mode = 2  # CONTROL_MODE_VELOCITY_CONTROL
            self.current_mode = MotorMode.VELOCITY
            self.logger.info("电机已设置为速度模式")
            return True
        except Exception as e:
            self.logger.error(f"设置速度模式失败: {e}")
            return False
    
    def set_velocity(self, velocity: float) -> bool:
        """设置目标速度 (转/秒)"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            self.axis.controller.input_vel = velocity
            self.logger.info(f"目标速度设置为: {velocity:.2f} 转/秒")
            return True
        except Exception as e:
            self.logger.error(f"设置目标速度失败: {e}")
            return False
    
    def set_torque_mode(self) -> bool:
        """设置力矩模式"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            # 配置为力矩控制模式
            self.axis.controller.config.input_mode = 1  # INPUT_MODE_PASSTHROUGH
            self.axis.controller.config.control_mode = 1  # CONTROL_MODE_TORQUE_CONTROL
            self.current_mode = MotorMode.TORQUE
            self.logger.info("电机已设置为力矩模式")
            return True
        except Exception as e:
            self.logger.error(f"设置力矩模式失败: {e}")
            return False
    
    def set_torque(self, torque: float) -> bool:
        """设置目标力矩 (Nm)"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            self.axis.controller.input_torque = torque
            self.logger.info(f"目标力矩设置为: {torque:.2f} Nm")
            return True
        except Exception as e:
            self.logger.error(f"设置目标力矩失败: {e}")
            return False
    
    def get_status(self) -> dict:
        """获取电机状态"""
        if not self.axis:
            return {}
        
        try:
            status = {
                'position': self.axis.encoder.pos_estimate,
                'velocity': self.axis.encoder.vel_estimate,
                'current': self.axis.motor.current_control.Iq_measured,
                'voltage': self.axis.motor.current_control.v_current_control_integral_q,
                'state': self.axis.current_state,
                'errors': {
                    'axis': self.axis.error,
                    'motor': self.axis.motor.error,
                    'encoder': self.axis.encoder.error,
                    'controller': self.axis.controller.error
                }
            }
            return status
        except Exception as e:
            self.logger.error(f"获取状态失败: {e}")
            return {}
    
    def clear_errors(self) -> bool:
        """清除错误"""
        if not self.axis:
            self.logger.error("ODrive未连接")
            return False
        
        try:
            self.axis.clear_errors()
            self.logger.info("错误已清除")
            return True
        except Exception as e:
            self.logger.error(f"清除错误失败: {e}")
            return False
    
    def parse_and_execute_command(self, command_string: str) -> bool:
        """
        解析并执行命令字符串
        
        支持的命令格式:
        - M0: 失能电机
        - M1: 使能电机
        - G1X<value>: 位置模式，设置位置值
        - G1F<value>: 速度模式，设置速度值
        - G1T<value>: 力矩模式，设置力矩值
        
        Args:
            command_string: 命令字符串
            
        Returns:
            bool: 命令执行是否成功
        """
        command_string = command_string.strip().upper()
        self.logger.info(f"解析命令: {command_string}")
        
        try:
            # M0 - 失能电机
            if command_string == "M0":
                return self.disable_motor()
            
            # M1 - 使能电机
            elif command_string == "M1":
                return self.enable_motor()
            
            # G1X<value> - 位置模式
            elif command_string.startswith("G1X"):
                match = re.match(r"G1X([-+]?\d*\.?\d+)", command_string)
                if match:
                    position_value = float(match.group(1))
                    success = self.set_position_mode()
                    if success:
                        success = self.set_position(position_value)
                    return success
                else:
                    self.logger.error(f"无效的位置命令格式: {command_string}")
                    return False
            
            # G1F<value> - 速度模式
            elif command_string.startswith("G1F"):
                match = re.match(r"G1F([-+]?\d*\.?\d+)", command_string)
                if match:
                    velocity_value = float(match.group(1))
                    success = self.set_velocity_mode()
                    if success:
                        success = self.set_velocity(velocity_value)
                    return success
                else:
                    self.logger.error(f"无效的速度命令格式: {command_string}")
                    return False
            
            # G1T<value> - 力矩模式
            elif command_string.startswith("G1T"):
                match = re.match(r"G1T([-+]?\d*\.?\d+)", command_string)
                if match:
                    torque_value = float(match.group(1))
                    success = self.set_torque_mode()
                    if success:
                        success = self.set_torque(torque_value)
                    return success
                else:
                    self.logger.error(f"无效的力矩命令格式: {command_string}")
                    return False
            
            else:
                self.logger.error(f"未识别的命令: {command_string}")
                return False
                
        except Exception as e:
            self.logger.error(f"命令执行失败: {e}")
            return False
    
    def __enter__(self):
        """上下文管理器入口"""
        self.connect()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        """上下文管理器退出"""
        self.disconnect()


def main():
    """主程序"""
    # 设置日志级别
    logging.basicConfig(level=logging.INFO, 
                       format='%(asctime)s - %(name)s - %(levelname)s - %(message)s')
    
    try:
        with ODriveMotorController(axis_id=0) as motor:
            if motor.odrv:
                print("ODrive连接成功，开始命令系统演示...")
                
                print("\n=== ODrive命令系统演示 ===")
                
                # 演示命令序列
                demo_commands = [
                    "M1",        # 使能电机
                    "G1X0",      # 位置模式，归零
                    "G1X5.0",    # 位置模式，移动到位置5
                    "G1F1.0",    # 速度模式，设置速度为1转/秒
                    "G1F0",      # 停止（速度设为0）
                    "G1T0.1",    # 力矩模式，设置小力矩
                    "G1T0",      # 停止力矩输出
                    "M0"         # 失能电机
                ]
                
                print(f"执行命令序列: {demo_commands}")
                
                for i, command in enumerate(demo_commands, 1):
                    print(f"\n{i}. 执行命令: {command}")
                    success = motor.parse_and_execute_command(command)
                    if success:
                        print(f"   ✓ 命令执行成功")
                        
                        # 显示状态
                        status = motor.get_status()
                        if status:
                            print(f"   位置: {status.get('position', 0):.2f}, "
                                  f"速度: {status.get('velocity', 0):.2f}, "
                                  f"电流: {status.get('current', 0):.2f}A")
                    else:
                        print(f"   ✗ 命令执行失败")
                    
                    time.sleep(1)
                
                print("\n=== 交互式命令演示 ===")
                print("支持的命令:")
                print("  M0        - 失能电机")
                print("  M1        - 使能电机")  
                print("  G1X12     - 位置模式，位置值为12")
                print("  G1F12     - 速度模式，速度值为12")
                print("  G1T12     - 力矩模式，力矩值为12")
                print("  status    - 显示状态")
                print("  clear     - 清除错误")
                print("  quit      - 退出")
                
                while True:
                    try:
                        user_input = input("\n请输入命令: ").strip()
                        if user_input.lower() in ['quit', 'exit', 'q']:
                            break
                        elif user_input.lower() == 'status':
                            status = motor.get_status()
                            print(f"状态: {status}")
                        elif user_input.lower() == 'clear':
                            motor.clear_errors()
                        elif user_input:
                            success = motor.parse_and_execute_command(user_input)
                            if success:
                                print("命令执行成功！")
                            else:
                                print("命令执行失败！")
                    except KeyboardInterrupt:
                        break
                    except EOFError:
                        break
                
                print("\n演示完成！")
            else:
                print("ODrive连接失败，请检查设备连接")
                print("\n请确认:")
                print("1. ODrive设备已连接并通电")
                print("2. USB线缆连接正常")
                print("3. ODrive库已安装: pip install odrive")
                
    except Exception as e:
        print(f"程序运行出错: {e}")


if __name__ == "__main__":
    main()