#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
国测时栅编码器驱动 (GuoCe ShiShan Encoder)
基于RS485-NRZ协议的23bit分辨率绝对位置编码器
适配自 rs485_encoder.py，实现与多摩川编码器相同的接口
"""

import serial
import time
import threading
from typing import Optional, Tuple


class GuoCeShiShanEncoderReader:
    """国测时栅编码器读取器 - 与TamagawaEncoderReader接口兼容"""

    def __init__(self, port: str, baudrate: int = 2500000):
        """
        初始化国测时栅编码器

        Args:
            port: 串口名称，如 'COM9' (Windows) 或 '/dev/ttyUSB0' (Linux)
            baudrate: 波特率，默认2.5Mbps
        """
        self.port = port
        self.baudrate = baudrate
        self.resolution = 2 ** 23  # 23位分辨率 (8388608)
        self.ser: Optional[serial.Serial] = None
        self.is_connected = False
        self._lock = threading.Lock()  # 用于线程同步
        self.timeout = 0.1  # 100ms超时

    def connect(self) -> bool:
        """
        连接到串口

        Returns:
            连接是否成功
        """
        # 如果已经连接，先断开
        if self.is_connected:
            self.disconnect()

        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout
            )
            self.is_connected = True
            print(f"已连接到 {self.ser.name}, 波特率 {self.baudrate}")
            print("开始读取23位国测时栅编码器数据...")
            return True
        except serial.SerialException as e:
            error_msg = str(e)
            if "PermissionError" in error_msg or "拒绝访问" in error_msg:
                print(f"连接失败: 串口 {self.port} 被占用或权限不足")
                print("请检查:")
                print("1. 串口号是否正确")
                print("2. 串口是否被其他程序占用")
                print("3. 是否有足够的权限访问串口")
            else:
                print(f"连接失败: {error_msg}")
            self.is_connected = False
            return False

    def disconnect(self):
        """断开串口连接"""
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
                print(f"已断开串口 {self.port}")
            except Exception as e:
                print(f"断开串口时出错: {str(e)}")
        self.ser = None
        self.is_connected = False

    def calculate_crc8(self, data: bytes) -> int:
        """
        计算CRC-8校验码
        多项式: x^8 + 1 (简单异或方式)

        Args:
            data: 需要计算CRC的数据

        Returns:
            CRC-8校验值
        """
        crc = 0x00
        for byte in data:
            crc ^= byte
        return crc

    def parse_status_field(self, sf: int) -> dict:
        """
        解析状态字段 (Status Field)

        Args:
            sf: 状态字段字节

        Returns:
            状态信息字典
        """
        status = {
            'information': (sf >> 4) & 0x0F,  # dd0-dd3
            'encoder_error': (sf >> 2) & 0x03,  # ea0-ea1
            'communication_alarm': sf & 0x03,  # ca0-ca1
            'position_error': bool((sf >> 2) & 0x01),  # ea0: 位置信息出错
            'parity_error': bool(sf & 0x01),  # ca0: 奇偶校验错误
            'stop_bit_error': bool(sf & 0x02),  # ca1: 停止位错误
        }
        return status

    def parse_response(self, response: bytes) -> Tuple[int, bool]:
        """
        解析编码器响应

        Args:
            response: 6字节响应数据

        Returns:
            (position, counting_error) 元组

        Raises:
            ValueError: 响应格式错误
        """
        if len(response) != 6:
            raise ValueError(f"无效响应长度: {len(response)}字节 (应为6字节)")

        # 验证CRC校验
        calculated_crc = self.calculate_crc8(response[:5])
        received_crc = response[5]

        if calculated_crc != received_crc:
            raise ValueError(f"CRC校验失败: 计算值={hex(calculated_crc)}, 接收值={hex(received_crc)}")

        # 检查固定头字节
        if response[0] != 0x02:
            raise ValueError(f"无效头字节: {hex(response[0])} (应为0x02)")

        # 提取状态字段
        status_byte = response[1]
        status = self.parse_status_field(status_byte)

        # 判断计数错误 (位置信息出错标志)
        counting_error = status['position_error']

        # 提取23位位置值 (小端格式: ABS0, ABS1, ABS2)
        abs0 = response[2]
        abs1 = response[3]
        abs2 = response[4]

        position = abs0 | (abs1 << 8) | (abs2 << 16)
        position &= 0x7FFFFF  # 确保只取23位

        return position, counting_error

    def read_position(self) -> Tuple[int, float, bool]:
        """
        读取当前位置（线程安全）

        Returns:
            (position, angle, counting_error) 元组
            - position: 23位位置值 (0 ~ 8388607)
            - angle: 角度值 (0 ~ 360°)
            - counting_error: 计数错误标志

        Raises:
            RuntimeError: 串口未连接
            TimeoutError: 未收到响应
        """
        with self._lock:
            if not self.ser or not self.ser.is_open:
                raise RuntimeError("串口未连接")

            # 清空接收缓冲区
            self.ser.reset_input_buffer()

            # 发送读取命令: Data ID 0 (0x02)
            self.ser.write(bytes([0x02]))

            # 等待编码器响应
            time.sleep(0.001)  # 1ms等待

            # 读取响应 (6字节: CF + SF + ABS0 + ABS1 + ABS2 + CRC)
            response = self.ser.read(6)

            if len(response) == 0:
                raise TimeoutError("未收到响应")

            position, counting_error = self.parse_response(response)

            # 计算角度
            angle = position * 360.0 / self.resolution

            return position, angle, counting_error

    def read_angle(self) -> float:
        """
        读取当前角度（兼容性方法）

        Returns:
            角度值 (0 ~ 360°)

        Raises:
            RuntimeError: 串口未连接或编码器计数错误
        """
        if not self.ser or not self.ser.is_open:
            raise RuntimeError("串口未连接")

        _, angle, counting_error = self.read_position()

        if counting_error:
            raise RuntimeError("编码器计数错误")

        return angle

    def position_to_angle(self, position: int) -> float:
        """
        将位置值转换为角度

        Args:
            position: 位置值

        Returns:
            角度值(度)
        """
        return position * 360.0 / self.resolution

    def run(self):
        """主运行循环（用于独立测试）"""
        if not self.connect():
            return

        try:
            print("\n持续读取国测时栅编码器 (按 Ctrl+C 停止)...\n")
            while True:
                try:
                    position, angle, counting_error = self.read_position()

                    # 格式化输出
                    error_flag = " [计数错误!]" if counting_error else ""
                    print(f"位置: {position:8d} (0x{position:06X}) | 角度: {angle:8.4f}°{error_flag}")

                    # 控制读取频率
                    time.sleep(0.05)  # 约20Hz采样率

                except Exception as e:
                    print(f"错误: {str(e)}")
                    time.sleep(0.5)  # 出错后稍作等待

        except KeyboardInterrupt:
            print("\n程序已终止")
        finally:
            self.disconnect()


def main():
    """主函数 - 测试编码器"""
    # 配置参数
    PORT = 'COM9'  # 更改为您的串口号

    # 创建并运行读取器
    reader = GuoCeShiShanEncoderReader(PORT)
    reader.run()


if __name__ == "__main__":
    main()
