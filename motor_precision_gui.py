import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog, messagebox
import threading
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import numpy as np
from datetime import datetime
import csv
import logging
import time
import os
import re
from motor_precision_test import MotorPrecisionTester, MotorController, GuoCeShiShanEncoderReader, VelocityPrecisionTester
from odrive_motor_controller import ODriveMotorController
import json

class MotorPrecisionGUI:
    """电机精度测试GUI界面"""
    
    def __init__(self, root):
        self.root = root
        self.root.title("WiFi电机精度测试系统 v1.0")
        self.root.geometry("1200x800")
        self.root.configure(bg='#f0f0f0')
        
        # 测试器实例
        self.tester = None
        self.test_thread = None
        self.is_testing = False
        
        # 连接管理
        self.motor_controller = None
        self.odrive_controller = None
        self.encoder_reader = None
        self.motor_connected = False
        self.encoder_connected = False
        self.real_time_thread = None
        self.real_time_running = False
        
        # 数据存储
        self.test_results = []
        self.real_time_data = {'positions': [], 'angles': [], 'errors': [], 'cumulative_errors': []}
        self.start_angle = None  # 起始角度
        
        # 实时统计数据
        self.previous_angle = None  # 用于计算实际步长
        self.error_count = 0  # 误差>0.1次数统计
        
        # 创建界面
        self.create_widgets()
        self.load_default_settings()
        
        # 配置日志
        self.setup_logging()
        
        # 初始化控制类型状态
        self.on_control_type_change()
        
    def create_widgets(self):
        """创建界面组件"""
        # 主框架
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        # 配置网格权重
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.rowconfigure(2, weight=1)
        
        # 左侧控制面板
        self.create_control_panel(main_frame)
        
        # 右侧绘图和数据显示区域
        self.create_display_panel(main_frame)
        
    def create_control_panel(self, parent):
        """创建左侧控制面板"""
        control_frame = ttk.LabelFrame(parent, text="控制面板", padding="10")
        control_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), padx=(0, 5))
        
        # 连接设置
        conn_frame = ttk.LabelFrame(control_frame, text="连接设置", padding="5")
        conn_frame.grid(row=0, column=0, sticky=(tk.W, tk.E), pady=(0, 10))
        
        # 电机控制方式选择
        ttk.Label(conn_frame, text="电机控制方式:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.motor_control_type = tk.StringVar(value="网页API")
        control_type_frame = ttk.Frame(conn_frame)
        control_type_frame.grid(row=0, column=1, padx=(5, 0), pady=2, sticky=tk.W)
        ttk.Radiobutton(control_type_frame, text="网页API", variable=self.motor_control_type, value="网页API", command=self.on_control_type_change).grid(row=0, column=0, padx=(0, 10))
        ttk.Radiobutton(control_type_frame, text="ODrive", variable=self.motor_control_type, value="ODrive", command=self.on_control_type_change).grid(row=0, column=1)
        
        # ESP32 IP (仅网页API模式使用)
        ttk.Label(conn_frame, text="ESP32 IP:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.esp32_ip = tk.StringVar(value="192.168.4.1")
        self.esp32_ip_entry = ttk.Entry(conn_frame, textvariable=self.esp32_ip, width=15)
        self.esp32_ip_entry.grid(row=1, column=1, padx=(5, 0), pady=2)
        
        # ODrive轴ID (仅ODrive模式使用)
        ttk.Label(conn_frame, text="ODrive轴ID:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.odrive_axis_id = tk.StringVar(value="0")
        self.odrive_axis_entry = ttk.Entry(conn_frame, textvariable=self.odrive_axis_id, width=15)
        self.odrive_axis_entry.grid(row=2, column=1, padx=(5, 0), pady=2)
        
        # 编码器串口
        ttk.Label(conn_frame, text="编码器串口:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.encoder_port = tk.StringVar(value="COM43")
        ttk.Entry(conn_frame, textvariable=self.encoder_port, width=15).grid(row=3, column=1, padx=(5, 0), pady=2)
        
        # 连接状态显示
        status_frame = ttk.Frame(conn_frame)
        status_frame.grid(row=4, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=(10, 5))
        
        # 电机控制器连接状态
        ttk.Label(status_frame, text="电机状态:").grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        self.motor_status = tk.StringVar(value="未连接")
        self.motor_status_label = ttk.Label(status_frame, textvariable=self.motor_status, foreground="red")
        self.motor_status_label.grid(row=0, column=1, sticky=tk.W, padx=(0, 15))
        
        # 编码器连接状态
        ttk.Label(status_frame, text="编码器状态:").grid(row=0, column=2, sticky=tk.W, padx=(0, 5))
        self.encoder_status = tk.StringVar(value="未连接")
        self.encoder_status_label = ttk.Label(status_frame, textvariable=self.encoder_status, foreground="red")
        self.encoder_status_label.grid(row=0, column=3, sticky=tk.W)
        
        # 连接控制按钮
        button_frame = ttk.Frame(conn_frame)
        button_frame.grid(row=5, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=(5, 0))
        
        self.connect_button = ttk.Button(button_frame, text="连接", command=self.connect_devices)
        self.connect_button.grid(row=0, column=0, padx=(0, 5), pady=2)
        
        self.disconnect_button = ttk.Button(button_frame, text="断开", command=self.disconnect_devices, state=tk.DISABLED)
        self.disconnect_button.grid(row=0, column=1, pady=2)
        
        # 测试模式选择
        mode_frame = ttk.LabelFrame(control_frame, text="测试模式", padding="5")
        mode_frame.grid(row=1, column=0, sticky=(tk.W, tk.E), pady=(0, 10))
        
        self.test_mode = tk.StringVar(value="position")
        ttk.Radiobutton(mode_frame, text="位置模式", variable=self.test_mode, value="position", command=self.on_mode_change).grid(row=0, column=0, sticky=tk.W, padx=(0, 10))
        ttk.Radiobutton(mode_frame, text="速度模式", variable=self.test_mode, value="velocity", command=self.on_mode_change).grid(row=0, column=1, sticky=tk.W)
        
        # 位置模式参数
        self.position_params_frame = ttk.LabelFrame(control_frame, text="位置模式参数", padding="5")
        self.position_params_frame.grid(row=2, column=0, sticky=(tk.W, tk.E), pady=(0, 10))
        
        # 速度模式参数
        self.velocity_params_frame = ttk.LabelFrame(control_frame, text="速度模式参数", padding="5")
        self.velocity_params_frame.grid(row=2, column=0, sticky=(tk.W, tk.E), pady=(0, 10))
        
        # 创建位置模式参数控件
        self.create_position_params()
        
        # 创建速度模式参数控件
        self.create_velocity_params()
        
        # 初始显示位置模式
        self.on_mode_change()
        
        # 通用测试参数（位置和速度模式都需要）
        param_frame = ttk.LabelFrame(control_frame, text="通用参数", padding="5")
        param_frame.grid(row=3, column=0, sticky=(tk.W, tk.E), pady=(0, 10))
        
        # 外部减速比
        ttk.Label(param_frame, text="外部减速比:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.reduction_ratio = tk.StringVar(value="19.2434")
        ttk.Entry(param_frame, textvariable=self.reduction_ratio, width=15).grid(row=0, column=1, padx=(5, 0), pady=2)
        
        # 内部电机参数
        ttk.Label(param_frame, text="内部电机参数:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.internal_motor_param = tk.StringVar(value="8")
        ttk.Entry(param_frame, textvariable=self.internal_motor_param, width=15).grid(row=1, column=1, padx=(5, 0), pady=2)
        
        # 用户说明文本
        ttk.Label(param_frame, text="用户说明文本:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.user_description = tk.StringVar(value="测试")
        ttk.Entry(param_frame, textvariable=self.user_description, width=15).grid(row=2, column=1, padx=(5, 0), pady=2)
        
        # 位置误差阈值
        ttk.Label(param_frame, text="位置误差阈值:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.position_tolerance = tk.StringVar(value="0.1")
        ttk.Entry(param_frame, textvariable=self.position_tolerance, width=15).grid(row=3, column=1, padx=(5, 0), pady=2)
        
        # 控制按钮
        button_frame = ttk.Frame(control_frame)
        button_frame.grid(row=4, column=0, sticky=(tk.W, tk.E), pady=(0, 10))
        
        self.start_button = ttk.Button(button_frame, text="开始测试", command=self.start_test, state=tk.DISABLED)
        self.start_button.grid(row=0, column=0, padx=(0, 5), pady=2)
        
        self.stop_button = ttk.Button(button_frame, text="停止测试", command=self.stop_test, state=tk.DISABLED)
        self.stop_button.grid(row=0, column=1, padx=(0, 5), pady=2)
        
        self.save_button = ttk.Button(button_frame, text="保存数据", command=self.save_data)
        self.save_button.grid(row=1, column=0, padx=(0, 5), pady=2)
        
        self.load_button = ttk.Button(button_frame, text="加载数据", command=self.load_data)
        self.load_button.grid(row=1, column=1, padx=(0, 5), pady=2)
        
        self.generate_report_button = ttk.Button(button_frame, text="生成报告", command=self.generate_test_report)
        self.generate_report_button.grid(row=2, column=0, columnspan=2, pady=(5, 2))
        
        # 电机控制按钮
        motor_frame = ttk.LabelFrame(control_frame, text="电机控制", padding="5")
        motor_frame.grid(row=5, column=0, sticky=(tk.W, tk.E), pady=(0, 10))
        
        # 第一行：使能/失能按钮
        self.enable_button = ttk.Button(motor_frame, text="使能电机", command=self.enable_motor, state=tk.DISABLED)
        self.enable_button.grid(row=0, column=0, padx=(0, 5), pady=2)
        
        self.disable_button = ttk.Button(motor_frame, text="失能电机", command=self.disable_motor, state=tk.DISABLED)
        self.disable_button.grid(row=0, column=1, pady=2)
        
        # 第二行：指定位置输入框和标签
        ttk.Label(motor_frame, text="指定位置:").grid(row=1, column=0, sticky=tk.W, pady=(5, 2))
        self.target_position = tk.StringVar(value="32")
        position_entry = ttk.Entry(motor_frame, textvariable=self.target_position, width=10)
        position_entry.grid(row=1, column=1, padx=(5, 0), pady=(5, 2))
        
        # 第三行：移动到位置和清除错误按钮
        self.move_to_position_button = ttk.Button(motor_frame, text="移动到位置", command=self.move_to_position, state=tk.DISABLED)
        self.move_to_position_button.grid(row=2, column=0, padx=(0, 5), pady=2)
        
        self.clear_errors_button = ttk.Button(motor_frame, text="清除错误", command=self.clear_motor_errors, state=tk.DISABLED)
        self.clear_errors_button.grid(row=2, column=1, pady=2)
        
    def create_position_params(self):
        """创建位置模式参数控件"""
        # 起始位置
        ttk.Label(self.position_params_frame, text="起始位置:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.start_pos = tk.StringVar(value="32")
        ttk.Entry(self.position_params_frame, textvariable=self.start_pos, width=15).grid(row=0, column=1, padx=(5, 0), pady=2)
        
        # 目标角度范围
        ttk.Label(self.position_params_frame, text="目标角度范围:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.target_angle_range = tk.StringVar(value="360")
        ttk.Entry(self.position_params_frame, textvariable=self.target_angle_range, width=15).grid(row=1, column=1, padx=(5, 0), pady=2)
        
        # 步长间隔
        ttk.Label(self.position_params_frame, text="步长间隔:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.step_interval = tk.StringVar(value="0.8")
        ttk.Entry(self.position_params_frame, textvariable=self.step_interval, width=15).grid(row=2, column=1, padx=(5, 0), pady=2)
        
    def create_velocity_params(self):
        """创建速度模式参数控件"""
        # 外部转速
        ttk.Label(self.velocity_params_frame, text="外部转速(转/s):").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.target_velocity = tk.StringVar(value="0.1")
        ttk.Entry(self.velocity_params_frame, textvariable=self.target_velocity, width=15).grid(row=0, column=1, padx=(5, 0), pady=2)
        
        # 采样点数
        ttk.Label(self.velocity_params_frame, text="采样点数:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.sample_count = tk.StringVar(value="300")
        sample_entry = ttk.Entry(self.velocity_params_frame, textvariable=self.sample_count, width=15)
        sample_entry.grid(row=1, column=1, padx=(5, 0), pady=2)
        
        # 采样间隔
        ttk.Label(self.velocity_params_frame, text="采样间隔(秒):").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.sample_interval = tk.StringVar(value="0.1")
        interval_entry = ttk.Entry(self.velocity_params_frame, textvariable=self.sample_interval, width=15)
        interval_entry.grid(row=2, column=1, padx=(5, 0), pady=2)
        
        # 预计测试时长显示（只读）
        ttk.Label(self.velocity_params_frame, text="预计时长:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.estimated_duration = tk.StringVar(value="30.0秒")
        ttk.Label(self.velocity_params_frame, textvariable=self.estimated_duration, foreground="blue").grid(row=3, column=1, padx=(5, 0), pady=2)
        
        # 绑定参数变化事件
        self.sample_count.trace('w', lambda *args: self.update_estimated_duration())
        self.sample_interval.trace('w', lambda *args: self.update_estimated_duration())
        
    def on_mode_change(self):
        """测试模式切换时的处理"""
        if self.test_mode.get() == "position":
            # 显示位置模式参数，隐藏速度模式参数
            self.position_params_frame.grid()
            self.velocity_params_frame.grid_remove()
        else:
            # 显示速度模式参数，隐藏位置模式参数
            self.velocity_params_frame.grid()
            self.position_params_frame.grid_remove()
            self.update_estimated_duration()
    
    def update_estimated_duration(self):
        """更新预计测试时长显示"""
        try:
            points = int(self.sample_count.get())
            interval = float(self.sample_interval.get())
            duration = points * interval + 2  # 加上等待时间（开始前1s + 结束后1s）
            self.estimated_duration.set(f"{duration:.1f}秒")
        except:
            self.estimated_duration.set("--")
    
    def on_control_type_change(self):
        """控制类型切换时的处理"""
        control_type = self.motor_control_type.get()
        if control_type == "网页API":
            # 显示ESP32 IP输入框，隐藏ODrive轴ID输入框
            self.esp32_ip_entry.config(state=tk.NORMAL)
            self.odrive_axis_entry.config(state=tk.DISABLED)
        else:  # ODrive
            # 隐藏ESP32 IP输入框，显示ODrive轴ID输入框
            self.esp32_ip_entry.config(state=tk.DISABLED)
            self.odrive_axis_entry.config(state=tk.NORMAL)
    
    def get_motor_position(self):
        """获取电机内部位置"""
        if not self.motor_connected:
            return None
        
        try:
            control_type = self.motor_control_type.get()
            if control_type == "网页API":
                # 网页API暂时没有获取位置的功能，返回None
                return None
            else:  # ODrive
                status = self.odrive_controller.get_status()
                if status and 'position' in status:
                    return status['position']
                return None
        except Exception as e:
            self.logger.error(f"获取电机位置失败: {str(e)}")
            return None
    
    def calculate_angle_difference(self, angle1, angle2):
        """
        计算两个角度之间的差值，处理360度跳变
        返回 angle1 - angle2 的最短角度差
        """
        diff = angle1 - angle2
        # 处理跨越360度边界的情况
        while diff > 180:
            diff -= 360
        while diff < -180:
            diff += 360
        return diff
    
    def update_real_time_data(self, motor_position, encoder_angle, motor_angle, angle_error):
        """更新实时数据和绘图"""
        try:
            # 更新角度误差显示
            self.angle_error.set(f"{angle_error:.3f}°")
            
            # 添加数据到test_results数组（沿用网页API格式）
            # position -> 电机内部位置，actual_angle -> 编码器角度
            test_record = {
                'position': motor_position,
                'actual_angle': encoder_angle
            }
            self.test_results.append(test_record)
            
            # 添加数据到实时数据数组（用于绘图）
            self.real_time_data['positions'].append(motor_position)
            self.real_time_data['angles'].append(encoder_angle)
            self.real_time_data['errors'].append(angle_error)
            
            # 计算累积误差
            if len(self.real_time_data['cumulative_errors']) > 0:
                cumulative_error = self.real_time_data['cumulative_errors'][-1] + angle_error
            else:
                cumulative_error = angle_error
            self.real_time_data['cumulative_errors'].append(cumulative_error)
            
            # 限制数据数组长度（保留最近1000个点，但test_results不限制）
            max_points = 1000
            if len(self.real_time_data['positions']) > max_points:
                for key in self.real_time_data:
                    self.real_time_data[key] = self.real_time_data[key][-max_points:]
            
            # 统计误差>0.1次数
            if abs(angle_error) > 0.1:
                self.error_count += 1
                self.error_count_var.set(str(self.error_count))
            
            # 更新图形
            self.update_plot()
            
        except Exception as e:
            self.logger.error(f"更新实时数据失败: {str(e)}")
        
    def create_display_panel(self, parent):
        """创建右侧显示面板"""
        display_frame = ttk.Frame(parent)
        display_frame.grid(row=0, column=1, rowspan=3, sticky=(tk.W, tk.E, tk.N, tk.S), padx=(5, 0))
        display_frame.columnconfigure(0, weight=1)
        display_frame.rowconfigure(0, weight=0)  # 测试参数
        display_frame.rowconfigure(1, weight=0)  # 实时数据
        display_frame.rowconfigure(2, weight=2)  # 绘图区域
        display_frame.rowconfigure(3, weight=1)  # 日志区域
        
        # 测试参数显示
        param_display_frame = ttk.LabelFrame(display_frame, text="测试参数", padding="5")
        param_display_frame.grid(row=0, column=0, sticky=(tk.W, tk.E), pady=(0, 5))
        
        # 参数显示 - 使用网格布局
        param_grid = ttk.Frame(param_display_frame)
        param_grid.pack(fill=tk.X)
        
        ttk.Label(param_grid, text="减速比:").grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        self.param_reduction = tk.StringVar(value="--")
        ttk.Label(param_grid, textvariable=self.param_reduction, foreground="blue").grid(row=0, column=1, sticky=tk.W, padx=(0, 15))
        
        ttk.Label(param_grid, text="理论步长:").grid(row=0, column=2, sticky=tk.W, padx=(0, 5))
        self.param_step = tk.StringVar(value="--")
        ttk.Label(param_grid, textvariable=self.param_step, foreground="blue").grid(row=0, column=3, sticky=tk.W, padx=(0, 15))
        
        ttk.Label(param_grid, text="测试范围:").grid(row=0, column=4, sticky=tk.W, padx=(0, 5))
        self.param_range = tk.StringVar(value="--")
        ttk.Label(param_grid, textvariable=self.param_range, foreground="blue").grid(row=0, column=5, sticky=tk.W)
        
        # 实时数据显示
        data_display_frame = ttk.LabelFrame(display_frame, text="实时数据", padding="5")
        data_display_frame.grid(row=1, column=0, sticky=(tk.W, tk.E), pady=(0, 5))
        
        # 实时数据 - 使用网格布局
        data_grid = ttk.Frame(data_display_frame)
        data_grid.pack(fill=tk.X)
        
        ttk.Label(data_grid, text="电机内部位置:").grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        self.motor_position = tk.StringVar(value="--")
        ttk.Label(data_grid, textvariable=self.motor_position, foreground="blue").grid(row=0, column=1, sticky=tk.W, padx=(0, 15))
        
        ttk.Label(data_grid, text="编码器角度:").grid(row=0, column=2, sticky=tk.W, padx=(0, 5))
        self.encoder_angle = tk.StringVar(value="--")
        ttk.Label(data_grid, textvariable=self.encoder_angle, foreground="red").grid(row=0, column=3, sticky=tk.W, padx=(0, 15))
        
        ttk.Label(data_grid, text="实际步长:").grid(row=0, column=4, sticky=tk.W, padx=(0, 5))
        self.actual_step = tk.StringVar(value="--")
        ttk.Label(data_grid, textvariable=self.actual_step, foreground="purple").grid(row=0, column=5, sticky=tk.W, padx=(0, 15))
        
        # 第二行添加角度误差和误差统计
        ttk.Label(data_grid, text="角度误差:").grid(row=1, column=0, sticky=tk.W, padx=(0, 5))
        self.angle_error = tk.StringVar(value="--")
        ttk.Label(data_grid, textvariable=self.angle_error, foreground="green").grid(row=1, column=1, sticky=tk.W, padx=(0, 15))
        
        ttk.Label(data_grid, text="误差>0.1次数:").grid(row=1, column=2, sticky=tk.W, padx=(0, 5))
        self.error_count_var = tk.StringVar(value="0")
        ttk.Label(data_grid, textvariable=self.error_count_var, foreground="orange").grid(row=1, column=3, sticky=tk.W, padx=(0, 15))
        
        ttk.Label(data_grid, text="测试进度:").grid(row=1, column=4, sticky=tk.W, padx=(0, 5))
        self.progress_var = tk.StringVar(value="0/0")
        ttk.Label(data_grid, textvariable=self.progress_var).grid(row=1, column=5, sticky=tk.W)
        
        # 进度条
        self.progress_bar = ttk.Progressbar(data_display_frame, mode='determinate')
        self.progress_bar.pack(fill=tk.X, pady=(5, 0))
        
        # 绘图区域
        plot_frame = ttk.LabelFrame(display_frame, text="实时曲线", padding="5")
        plot_frame.grid(row=2, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), pady=(0, 5))
        
        # 创建matplotlib图形
        self.fig = Figure(figsize=(8, 4), dpi=100)
        self.ax = self.fig.add_subplot(111)
        self.ax.set_xlabel('实际角度 (°)')
        self.ax.set_ylabel('角度误差 (°)')
        self.ax.set_title('实时角度误差曲线')
        self.ax.grid(True, alpha=0.3)
        self.ax.axhline(y=0, color='k', linestyle='--', alpha=0.5)
        
        # 设置固定的坐标轴范围
        self.ax.set_xlim(0, 360)  # x轴固定0到360度
        self.ax.set_ylim(-0.1, 0.1)  # y轴固定-0.1到0.1度
        
        # 初始化两条线条
        self.angle_error_line, = self.ax.plot([], [], 'b-', linewidth=1, label='角度变化误差')
        self.cumulative_error_line, = self.ax.plot([], [], 'gray', linewidth=1, alpha=0.7, label='累积误差')
        self.ax.legend()
        
        self.canvas = FigureCanvasTkAgg(self.fig, plot_frame)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        # 日志显示区域
        log_frame = ttk.LabelFrame(display_frame, text="测试日志", padding="5")
        log_frame.grid(row=3, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        self.log_text = scrolledtext.ScrolledText(log_frame, height=10, width=60)
        self.log_text.pack(fill=tk.BOTH, expand=True)
        
    def setup_logging(self):
        """设置日志记录"""
        self.logger = logging.getLogger(__name__)
        self.logger.setLevel(logging.INFO)
        
        # 创建自定义处理器，将日志输出到GUI
        class GUILogHandler(logging.Handler):
            def __init__(self, text_widget):
                super().__init__()
                self.text_widget = text_widget
                
            def emit(self, record):
                msg = self.format(record)
                self.text_widget.insert(tk.END, msg + '\n')
                self.text_widget.see(tk.END)  # 自动滚动到最新内容
        
        gui_handler = GUILogHandler(self.log_text)
        gui_handler.setFormatter(logging.Formatter('%(asctime)s - %(message)s', datefmt='%H:%M:%S'))
        self.logger.addHandler(gui_handler)
        
    def load_default_settings(self):
        """加载默认设置"""
        try:
            with open('gui_settings.json', 'r') as f:
                settings = json.load(f)
                self.esp32_ip.set(settings.get('esp32_ip', '192.168.4.1'))
                self.encoder_port.set(settings.get('encoder_port', 'COM43'))
                self.reduction_ratio.set(settings.get('reduction_ratio', '19.2434'))
                self.internal_motor_param.set(settings.get('internal_motor_param', '8'))
                self.user_description.set(settings.get('user_description', '测试'))
                self.position_tolerance.set(settings.get('position_tolerance', '0.1'))
                # 位置模式参数
                self.start_pos.set(settings.get('start_pos', '32'))
                self.target_angle_range.set(settings.get('target_angle_range', '360'))
                self.step_interval.set(settings.get('step_interval', '0.8'))
                # 速度模式参数
                self.target_velocity.set(settings.get('target_velocity', '0.1'))
                self.sample_count.set(settings.get('sample_count', '300'))
                self.sample_interval.set(settings.get('sample_interval', '0.1'))
                # 测试模式
                self.test_mode.set(settings.get('test_mode', 'position'))
                # 电机控制方式
                self.motor_control_type.set(settings.get('motor_control_type', '网页API'))
                self.odrive_axis_id.set(settings.get('odrive_axis_id', '0'))
        except FileNotFoundError:
            pass  # 使用默认值
            
    def save_settings(self):
        """保存设置"""
        settings = {
            'esp32_ip': self.esp32_ip.get(),
            'encoder_port': self.encoder_port.get(),
            'reduction_ratio': self.reduction_ratio.get(),
            'internal_motor_param': self.internal_motor_param.get(),
            'user_description': self.user_description.get(),
            'position_tolerance': self.position_tolerance.get(),
            # 位置模式参数
            'start_pos': self.start_pos.get(),
            'target_angle_range': self.target_angle_range.get(),
            'step_interval': self.step_interval.get(),
            # 速度模式参数
            'target_velocity': self.target_velocity.get(),
            'sample_count': self.sample_count.get(),
            'sample_interval': self.sample_interval.get(),
            # 测试模式
            'test_mode': self.test_mode.get(),
            # 电机控制方式
            'motor_control_type': self.motor_control_type.get(),
            'odrive_axis_id': self.odrive_axis_id.get()
        }
        with open('gui_settings.json', 'w') as f:
            json.dump(settings, f, indent=4)
    
    def calculate_smart_positions(self, start_pos, target_angle_range, step_interval, reduction_ratio, internal_motor_param):
        """
        智能计算测试位置列表，避免跨越0°/360°边界
        
        Args:
            start_pos: 起始位置
            target_angle_range: 目标角度范围
            step_interval: 步长间隔
            reduction_ratio: 外部减速比
            internal_motor_param: 内部电机参数
        
        Returns:
            list: 测试位置列表
        """
        # 计算每个步长对应的角度变化
        angle_per_step = (360 / reduction_ratio / internal_motor_param) * step_interval
        
        # 计算需要的步数
        required_steps = int(target_angle_range / angle_per_step)
        
        # 生成位置列表
        positions = []
        current_pos = start_pos
        
        for i in range(required_steps + 1):
            positions.append(current_pos)
            current_pos += step_interval
        
        # 计算实际的结束位置
        end_pos = positions[-1]
        
        # 检查是否会跨越边界（简单检查）
        start_angle = self.calculate_position_angle(start_pos, reduction_ratio, internal_motor_param)
        end_angle = self.calculate_position_angle(end_pos, reduction_ratio, internal_motor_param)
        
        # 如果跨越了360度边界，警告用户
        if abs(end_angle - start_angle) > 350:  # 近似检查跨越
            self.logger.warning(f"警告：测试范围可能跨越360°边界（{start_angle:.1f}° -> {end_angle:.1f}°）")
        
        return positions
    
    def calculate_position_angle(self, position, reduction_ratio, internal_motor_param):
        """计算位置对应的角度"""
        return (position * 360 / reduction_ratio / internal_motor_param) % 360
    
    def calculate_angle_change(self, angle1, angle2):
        """
        处理360度跳变的角度变化计算
        从motor_precision_test.py复制的方法
        """
        diff = angle2 - angle1
        if diff > 180:
            diff -= 360  # 358° -> 1° 实际变化3°
        elif diff < -180:
            diff += 360  # 1° -> 358° 实际变化-3°
        return diff
            
    def start_test(self):
        """开始测试"""
        if self.is_testing:
            return
            
        try:
            # 验证通用参数
            reduction_ratio = float(self.reduction_ratio.get())
            internal_motor_param = float(self.internal_motor_param.get())
            user_description = self.user_description.get().strip()
            
            # 验证通用参数合理性
            if internal_motor_param <= 0:
                raise ValueError("内部电机参数必须大于0")
            if not user_description:
                user_description = "测试"
            
            # 检查连接状态
            if not self.motor_connected or not self.encoder_connected:
                messagebox.showerror("连接错误", "请先连接电机控制器和编码器")
                return
            
            # 根据测试模式创建不同的测试器
            test_mode = self.test_mode.get()
            
            if test_mode == "position":
                # 位置模式
                start_pos = float(self.start_pos.get())
                target_angle_range = float(self.target_angle_range.get())
                step_interval = float(self.step_interval.get())
                
                # 验证位置模式参数
                if target_angle_range <= 0 or target_angle_range > 720:
                    raise ValueError("目标角度范围必须在0-720度之间")
                if step_interval <= 0:
                    raise ValueError("步长间隔必须大于0")
                
                # 智能计算测试位置列表
                positions = self.calculate_smart_positions(
                    start_pos, target_angle_range, step_interval, 
                    reduction_ratio, internal_motor_param
                )
                
                end_pos = positions[-1]
                self.logger.info(f"开始位置模式测试：{user_description}")
                self.logger.info(f"测试参数：起始{start_pos} -> 结束{end_pos}，共{len(positions)}个位置点")
                
                # 更新测试参数显示
                theoretical_step = (360 / reduction_ratio / internal_motor_param) * step_interval
                self.param_reduction.set(f"{reduction_ratio}")
                self.param_step.set(f"{theoretical_step:.5f}°")
                self.param_range.set(f"{start_pos} ~ {end_pos:.1f} (间隔{step_interval}, 范围{target_angle_range}°)")
                
                # 设置进度条
                self.progress_bar['maximum'] = len(positions)
                self.progress_bar['value'] = 0
                self.progress_var.set(f"0/{len(positions)}")
                
                # 根据控制类型创建不同的测试器
                control_type = self.motor_control_type.get()
                if control_type == "网页API":
                    # 创建网页API测试器
                    self.tester = CustomMotorPrecisionTester(
                        encoder_port=self.encoder_port.get(),
                        esp32_ip=self.esp32_ip.get(),
                        reduction_ratio=reduction_ratio,
                        internal_motor_param=internal_motor_param,
                        user_description=user_description,
                        test_positions=positions,
                        step_interval=step_interval,
                        gui_callback=self.update_from_test,
                        motor_controller=self.motor_controller,
                        encoder_reader=self.encoder_reader,
                        position_tolerance=float(self.position_tolerance.get())
                    )
                else:
                    # 创建ODrive测试器
                    self.tester = ODriveMotorPrecisionTester(
                        encoder_reader=self.encoder_reader,
                        odrive_controller=self.odrive_controller,
                        reduction_ratio=reduction_ratio,
                        internal_motor_param=internal_motor_param,
                        user_description=user_description,
                        test_positions=positions,
                        step_interval=step_interval,
                        gui_callback=self.update_from_test,
                        position_tolerance=float(self.position_tolerance.get())
                    )
                
            else:
                # 速度模式
                velocity = float(self.target_velocity.get())
                total_samples = int(self.sample_count.get())
                sample_interval = float(self.sample_interval.get())
                
                # 验证速度模式参数
                if velocity <= 0 or velocity > 1.0:
                    raise ValueError("外部转速必须在0.01-1.0转/s之间")
                if total_samples < 50 or total_samples > 1000:
                    raise ValueError("采样点数必须在50-1000之间")
                if sample_interval < 0.05 or sample_interval > 1.0:
                    raise ValueError("采样间隔必须在0.05-1.0秒之间")
                
                estimated_duration = total_samples * sample_interval
                self.logger.info(f"开始速度模式测试：{user_description}")
                self.logger.info(f"测试参数：转速{velocity}转/s，采样{total_samples}点，间隔{sample_interval}s，预计{estimated_duration}秒")
                
                # 更新测试参数显示
                self.param_reduction.set(f"{reduction_ratio}")
                self.param_step.set(f"{velocity * sample_interval * 360:.5f}°")
                self.param_range.set(f"转速{velocity} * 采样{total_samples}点 * 间隔{sample_interval}s")
                
                # 设置进度条
                self.progress_bar['maximum'] = total_samples
                self.progress_bar['value'] = 0
                self.progress_var.set(f"0/{total_samples}")
                
                # 创建速度模式测试器
                self.tester = VelocityPrecisionTester(
                    encoder_port=self.encoder_port.get(),
                    esp32_ip=self.esp32_ip.get(),
                    velocity=velocity,
                    total_samples=total_samples,
                    sample_interval=sample_interval,
                    gui_callback=self.update_from_test
                )
                # 设置已连接的实例
                self.tester.simple_motor_controller.session = self.motor_controller.session
                self.tester.encoder_reader = self.encoder_reader
            
            # 清空之前的数据
            self.test_results = []
            self.real_time_data = {'positions': [], 'angles': [], 'errors': [], 'cumulative_errors': []}
            self.start_angle = None
            
            # 重置实时统计数据
            self.previous_angle = None
            self.error_count = 0
            self.error_count_var.set("0")
            self.actual_step.set("--")
            self.angle_error.set("--")
            
            # 更新按钮状态
            self.start_button.config(state=tk.DISABLED)
            self.stop_button.config(state=tk.NORMAL)
            self.is_testing = True
            
            # 在新线程中运行测试
            self.test_thread = threading.Thread(target=self.run_test_thread)
            self.test_thread.daemon = True
            self.test_thread.start()
            
        except ValueError as e:
            messagebox.showerror("参数错误", f"请检查输入参数: {str(e)}")
        except Exception as e:
            messagebox.showerror("启动错误", f"启动测试失败: {str(e)}")
            
    def run_test_thread(self):
        """在后台线程中运行测试"""
        try:
            success = self.tester.run_test()
            if success:
                self.root.after(0, lambda: self.logger.info("测试完成"))
            else:
                self.root.after(0, lambda: self.logger.info("测试失败或被中断"))
        except Exception as e:
            self.root.after(0, lambda: self.logger.error(f"测试过程中发生错误: {str(e)}"))
        finally:
            self.root.after(0, self.test_finished)
            
    def test_finished(self):
        """测试完成后的清理工作"""
        self.is_testing = False
        if self.motor_connected and self.encoder_connected:
            self.start_button.config(state=tk.NORMAL)
        else:
            self.start_button.config(state=tk.DISABLED)
        self.stop_button.config(state=tk.DISABLED)
        
        # 自动生成测试报告
        if len(self.real_time_data['angles']) > 0:
            try:
                self.generate_test_report(auto_save=True)
                self.logger.info("测试报告已自动生成")
            except Exception as e:
                self.logger.error(f"自动生成测试报告失败: {str(e)}")
        
        # 实时读取一直保持运行，无需重新启动
        
    def stop_test(self):
        """停止测试"""
        if self.tester and self.is_testing:
            self.logger.info("正在停止测试...")
            self.tester.stop_test()  # 调用测试器的停止方法
            self.is_testing = False
            
            # 实时角度显示一直保持运行，无需恢复
                
            # 更新按钮状态
            if self.motor_connected and self.encoder_connected:
                self.start_button.config(state=tk.NORMAL)
            self.stop_button.config(state=tk.DISABLED)
            
    def update_from_test(self, position, angle, error=None, progress=None):
        """从测试线程接收更新"""
        def update_gui():
            # 这里position是电机内部位置，不需要单独显示，因为已经在实时数据中显示了
            self.encoder_angle.set(f"{angle:.3f}°")
            
            # 计算实际步长
            if self.previous_angle is not None:
                actual_step_value = angle - self.previous_angle
                self.actual_step.set(f"{actual_step_value:.3f}°")
            else:
                self.actual_step.set("--")  # 第一个点显示"--"
            
            # 更新上一个角度值
            self.previous_angle = angle
            
            # 设置起始角度
            if self.start_angle is None:
                self.start_angle = angle
            
            # 总是记录误差数据，包括第一个点的0误差
            if error is not None:
                print(f"DEBUG: 收到误差数据 - position: {position}, angle: {angle:.3f}, error: {error:.3f}")
                self.angle_error.set(f"{error:.3f}°")
                self.real_time_data['errors'].append(error)
                
                # 实时统计误差>0.1次数（跳过第一个点的0误差）
                if abs(error) > 0.1 and len(self.real_time_data['errors']) > 1:
                    self.error_count += 1
                    self.error_count_var.set(str(self.error_count))
            else:
                print(f"DEBUG: 收到空误差数据 - position: {position}, angle: {angle:.3f}, error: None")
                # 第一个点没有误差数据，不添加到errors数组
                self.angle_error.set("--")
            
            # 计算累积误差（角度变化误差的累加）
            if error is not None:
                # 如果有角度变化误差，累加到累积误差中
                if len(self.real_time_data['cumulative_errors']) > 0:
                    # 累积误差 = 前一个累积误差 + 当前角度变化误差
                    cumulative_error = self.real_time_data['cumulative_errors'][-1] + error
                else:
                    # 第一个有误差的点，累积误差就是当前误差
                    cumulative_error = error
                self.real_time_data['cumulative_errors'].append(cumulative_error)
            else:
                # 第一个点没有角度变化误差，累积误差为0
                self.real_time_data['cumulative_errors'].append(0.0)
                
            self.real_time_data['positions'].append(position)
            self.real_time_data['angles'].append(angle)
            
            if progress is not None:
                self.progress_bar['value'] = progress
                self.progress_var.set(f"{progress}/{self.progress_bar['maximum']}")
                
            # 更新图形
            self.update_plot()
            
        self.root.after(0, update_gui)
        
    def update_plot(self):
        """更新实时图形"""
        if len(self.real_time_data['angles']) < 1:
            return
            
        try:
            angles = self.real_time_data['angles']
            errors = self.real_time_data['errors']
            cumulative_errors = self.real_time_data['cumulative_errors']
            
            # 更新角度误差曲线
            if len(errors) > 0 and len(angles) >= len(errors):
                angle_error_x = angles[-len(errors):]  # 使用对应的编码器角度作为X轴
                if len(angle_error_x) == len(errors):
                    self.angle_error_line.set_data(angle_error_x, errors)
            
            # 更新累积误差曲线
            if len(cumulative_errors) > 0 and len(angles) >= len(cumulative_errors):
                cumulative_error_x = angles[-len(cumulative_errors):]  # 确保长度匹配
                if len(cumulative_error_x) == len(cumulative_errors):
                    self.cumulative_error_line.set_data(cumulative_error_x, cumulative_errors)
            
            # 固定Y轴范围为±0.1度，便于观察误差变化
            self.ax.set_ylim(-0.1, 0.1)
            
            # 固定x轴范围
            self.ax.set_xlim(0, 360)  # x轴固定0到360度
                
            # 强制刷新画布
            self.canvas.draw()
            self.canvas.flush_events()
            
        except Exception as e:
            self.logger.error(f"更新图形失败: {str(e)}")
            
    def enable_motor(self):
        """使能电机"""
        if not self.motor_connected:
            self.logger.error("电机控制器未连接，无法使能电机")
            return
            
        try:
            control_type = self.motor_control_type.get()
            if control_type == "网页API":
                success, msg = self.motor_controller.enable_motor()
                if success:
                    self.logger.info("电机使能成功")
                else:
                    self.logger.error(f"电机使能失败: {msg}")
            else:  # ODrive
                success = self.odrive_controller.enable_motor()
                if success:
                    self.logger.info("电机使能成功")
                else:
                    self.logger.error("电机使能失败")
        except Exception as e:
            self.logger.error(f"使能电机时发生错误: {str(e)}")
            
    def disable_motor(self):
        """失能电机"""
        if not self.motor_connected:
            self.logger.error("电机控制器未连接，无法失能电机")
            return
            
        try:
            control_type = self.motor_control_type.get()
            if control_type == "网页API":
                success, msg = self.motor_controller.disable_motor()
                if success:
                    self.logger.info("电机失能成功")
                else:
                    self.logger.error(f"电机失能失败: {msg}")
            else:  # ODrive
                success = self.odrive_controller.disable_motor()
                if success:
                    self.logger.info("电机失能成功")
                else:
                    self.logger.error("电机失能失败")
        except Exception as e:
            self.logger.error(f"失能电机时发生错误: {str(e)}")
            
    def move_to_position(self):
        """移动到指定位置"""
        try:
            # 获取目标位置
            target_pos = self.target_position.get().strip()
            if not target_pos:
                messagebox.showwarning("输入错误", "请输入目标位置")
                return
                
            try:
                position = float(target_pos)
            except ValueError:
                messagebox.showerror("输入错误", "位置值必须是数字")
                return
            
            # 验证位置范围（可根据实际需要调整）
            if position < 0 or position > 360:
                if not messagebox.askyesno("位置确认", f"位置值 {position} 超出常规范围 (0-360)，确定要继续吗？"):
                    return
            
            self.logger.info(f"开始移动到位置: {position}")
            
            # 检查电机控制器连接状态
            if not self.motor_connected:
                messagebox.showerror("连接错误", "请先连接电机控制器")
                return
            
            control_type = self.motor_control_type.get()
            
            if control_type == "网页API":
                # 1. 使能电机
                success, msg = self.motor_controller.enable_motor()
                if not success:
                    self.logger.error(f"使能电机失败: {msg}")
                    messagebox.showerror("操作失败", f"使能电机失败: {msg}")
                    return
                
                self.logger.info("电机使能成功")
                time.sleep(0.5)  # 等待使能完成
                
                # 2. 移动到目标位置
                success, msg = self.motor_controller.set_position(position)
                if success:
                    self.logger.info(f"位置设置命令发送成功，移动到: {position}")
                    messagebox.showinfo("操作成功", f"电机正在移动到位置: {position}")
                else:
                    self.logger.error(f"设置位置失败: {msg}")
                    messagebox.showerror("操作失败", f"设置位置失败: {msg}")
            else:  # ODrive
                # 1. 设置位置模式
                success = self.odrive_controller.set_position_mode()
                if not success:
                    self.logger.error("设置位置模式失败")
                    messagebox.showerror("操作失败", "设置位置模式失败")
                    return
                
                # 2. 使能电机
                success = self.odrive_controller.enable_motor()
                if not success:
                    self.logger.error("使能电机失败")
                    messagebox.showerror("操作失败", "使能电机失败")
                    return
                
                self.logger.info("电机使能成功")
                time.sleep(0.5)  # 等待使能完成
                
                # 3. 移动到目标位置
                success = self.odrive_controller.set_position(position)
                if success:
                    self.logger.info(f"位置设置命令发送成功，移动到: {position}")
                    messagebox.showinfo("操作成功", f"电机正在移动到位置: {position}")
                else:
                    self.logger.error("设置位置失败")
                    messagebox.showerror("操作失败", "设置位置失败")
            
            # 3. 等待一段时间后失能电机（可选）
            # 注意：这里不自动失能，让用户手动控制
            
        except Exception as e:
            self.logger.error(f"移动到位置时发生错误: {str(e)}")
            messagebox.showerror("操作错误", f"移动到位置时发生错误: {str(e)}")
    
    def clear_motor_errors(self):
        """清除电机错误"""
        try:
            if not self.motor_connected:
                self.logger.error("电机控制器未连接，无法清除错误")
                messagebox.showerror("连接错误", "请先连接电机控制器")
                return
            
            control_type = self.motor_control_type.get()
            if control_type == "网页API":
                success, msg = self.motor_controller.clear_errors()
                if success:
                    self.logger.info("电机错误清除成功")
                    messagebox.showinfo("操作成功", "电机错误已清除")
                else:
                    self.logger.error(f"清除电机错误失败: {msg}")
                    messagebox.showerror("操作失败", f"清除电机错误失败: {msg}")
            else:  # ODrive
                success = self.odrive_controller.clear_errors()
                if success:
                    self.logger.info("电机错误清除成功")
                    messagebox.showinfo("操作成功", "电机错误已清除")
                else:
                    self.logger.error("清除电机错误失败")
                    messagebox.showerror("操作失败", "清除电机错误失败")
        except Exception as e:
            self.logger.error(f"清除电机错误时发生错误: {str(e)}")
            messagebox.showerror("操作错误", f"清除电机错误时发生错误: {str(e)}")
    
    def connect_devices(self):
        """连接电机控制器和编码器"""
        self.logger.info("开始连接设备...")
        
        # 根据控制类型连接不同的电机控制器
        control_type = self.motor_control_type.get()
        
        if control_type == "网页API":
            # 连接ESP32
            try:
                self.motor_controller = MotorController(self.esp32_ip.get())
                # 尝试连接测试
                success, msg = self.motor_controller.get_motor_status()
                if success:
                    self.motor_connected = True
                    self.motor_status.set("已连接")
                    self.motor_status_label.config(foreground="green")
                    self.logger.info(f"ESP32连接成功: {self.esp32_ip.get()}")
                    
                    # 启动实时数据读取
                    self.start_real_time_reading()
                else:
                    self.motor_connected = False
                    self.motor_status.set("连接失败")
                    self.motor_status_label.config(foreground="red")
                    self.logger.error(f"ESP32连接失败: {msg}")
            except Exception as e:
                self.motor_connected = False
                self.motor_status.set("连接错误")
                self.motor_status_label.config(foreground="red")
                self.logger.error(f"ESP32连接错误: {str(e)}")
        else:
            # 连接ODrive
            try:
                axis_id = int(self.odrive_axis_id.get())
                self.odrive_controller = ODriveMotorController(axis_id=axis_id)
                if self.odrive_controller.connect():
                    self.motor_connected = True
                    self.motor_status.set("已连接")
                    self.motor_status_label.config(foreground="green")
                    self.logger.info(f"ODrive连接成功，轴ID: {axis_id}")
                    
                    # 启动实时数据读取
                    self.start_real_time_reading()
                else:
                    self.motor_connected = False
                    self.motor_status.set("连接失败")
                    self.motor_status_label.config(foreground="red")
                    self.logger.error("ODrive连接失败")
            except ValueError:
                self.motor_connected = False
                self.motor_status.set("轴ID错误")
                self.motor_status_label.config(foreground="red")
                self.logger.error("ODrive轴ID必须是数字")
            except Exception as e:
                self.motor_connected = False
                self.motor_status.set("连接错误")
                self.motor_status_label.config(foreground="red")
                self.logger.error(f"ODrive连接错误: {str(e)}")
        
        # 连接编码器
        try:
            self.encoder_reader = GuoCeShiShanEncoderReader(port=self.encoder_port.get())
            # 先建立串口连接
            if self.encoder_reader.connect():
                # 尝试读取测试
                angle = self.encoder_reader.read_angle()
                if angle is not None:
                    self.encoder_connected = True
                    self.encoder_status.set("已连接")
                    self.encoder_status_label.config(foreground="green")
                    self.logger.info(f"编码器连接成功: {self.encoder_port.get()}")
                    
                    # 启动实时数据读取
                    self.start_real_time_reading()
                else:
                    self.encoder_connected = False
                    self.encoder_status.set("连接失败")
                    self.encoder_status_label.config(foreground="red")
                    self.logger.error("编码器连接失败: 无法读取角度")
            else:
                self.encoder_connected = False
                self.encoder_status.set("连接失败")
                self.encoder_status_label.config(foreground="red")
                self.logger.error("编码器串口连接失败")
        except Exception as e:
            self.encoder_connected = False
            self.encoder_status.set("连接错误")
            self.encoder_status_label.config(foreground="red")
            self.logger.error(f"编码器连接错误: {str(e)}")
        
        # 更新按钮状态
        if self.motor_connected or self.encoder_connected:
            self.connect_button.config(state=tk.DISABLED)
            self.disconnect_button.config(state=tk.NORMAL)
        
        # 根据连接状态更新其他按钮
        if self.motor_connected:
            self.enable_button.config(state=tk.NORMAL)
            self.disable_button.config(state=tk.NORMAL)
            self.move_to_position_button.config(state=tk.NORMAL)
            self.clear_errors_button.config(state=tk.NORMAL)
        
        if self.motor_connected and self.encoder_connected:
            self.start_button.config(state=tk.NORMAL)
    
    def disconnect_devices(self):
        """断开电机控制器和编码器连接"""
        self.logger.info("断开设备连接...")
        
        # 停止实时读取
        self.stop_real_time_reading()
        
        # 断开电机控制器连接
        if self.motor_controller:
            try:
                # 可以添加断开连接的清理代码
                self.motor_controller = None
                self.motor_connected = False
                self.motor_status.set("未连接")
                self.motor_status_label.config(foreground="red")
                self.logger.info("ESP32连接已断开")
            except Exception as e:
                self.logger.error(f"断开ESP32连接时发生错误: {str(e)}")
        
        if self.odrive_controller:
            try:
                self.odrive_controller.disconnect()
                self.odrive_controller = None
                self.motor_connected = False
                self.motor_status.set("未连接")
                self.motor_status_label.config(foreground="red")
                self.logger.info("ODrive连接已断开")
            except Exception as e:
                self.logger.error(f"断开ODrive连接时发生错误: {str(e)}")
        
        # 断开编码器连接
        if self.encoder_reader:
            try:
                self.encoder_reader.disconnect()
                self.encoder_reader = None
                self.encoder_connected = False
                self.encoder_status.set("未连接")
                self.encoder_status_label.config(foreground="red")
                self.logger.info("编码器连接已断开")
            except Exception as e:
                self.logger.error(f"断开编码器连接时发生错误: {str(e)}")
        
        # 更新按钮状态
        self.connect_button.config(state=tk.NORMAL)
        self.disconnect_button.config(state=tk.DISABLED)
        self.enable_button.config(state=tk.DISABLED)
        self.disable_button.config(state=tk.DISABLED)
        self.move_to_position_button.config(state=tk.DISABLED)
        self.clear_errors_button.config(state=tk.DISABLED)
        self.start_button.config(state=tk.DISABLED)
        
        # 清空实时数据显示
        self.encoder_angle.set("--")
        self.motor_position.set("--")
        self.angle_error.set("--")
        self.error_count_var.set("0")
    
    def start_real_time_reading(self):
        """启动实时数据读取"""
        if (self.encoder_connected or self.motor_connected) and not self.real_time_running:
            self.real_time_running = True
            self.real_time_thread = threading.Thread(target=self.real_time_reading_thread)
            self.real_time_thread.daemon = True
            self.real_time_thread.start()
            self.logger.info("启动实时数据读取")
    
    def stop_real_time_reading(self):
        """停止实时数据读取"""
        if self.real_time_running:
            self.real_time_running = False
            self.logger.info("停止实时数据读取")
    
    def real_time_reading_thread(self):
        """实时读取编码器角度和电机位置的后台线程"""
        import time
        while self.real_time_running and (self.encoder_connected or self.motor_connected):
            try:
                encoder_angle = None
                motor_position = None
                motor_angle = None
                
                # 读取编码器角度
                if self.encoder_reader:
                    encoder_angle = self.encoder_reader.read_angle()
                    if encoder_angle is not None:
                        # 更新GUI显示
                        self.root.after(0, lambda a=encoder_angle: self.encoder_angle.set(f"{a:.3f}°"))
                
                # 读取电机内部位置
                if self.motor_connected:
                    motor_position = self.get_motor_position()
                    if motor_position is not None:
                        # 更新GUI显示
                        self.root.after(0, lambda p=motor_position: self.motor_position.set(f"{p:.3f}"))
                        
                        # 将电机位置转换为角度，使用与网页API相同的计算方法
                        try:
                            reduction_ratio = float(self.reduction_ratio.get())
                            internal_motor_param = float(self.internal_motor_param.get())
                            motor_angle = self.calculate_position_angle(motor_position, reduction_ratio, internal_motor_param)
                        except ValueError:
                            # 如果参数无效，跳过角度计算
                            motor_angle = None
                
                # 实时读取线程在测试模式下不计算误差
                # 测试模式下的误差计算由测试器的GUI回调处理
                # 这里只负责实时监控显示
                    
                time.sleep(0.1)  # 每100ms读取一次
            except Exception as e:
                error_msg = str(e)
                self.root.after(0, lambda msg=error_msg: self.logger.error(f"实时读取错误: {msg}"))
                break
            
    def save_data(self):
        """保存测试数据"""
        if not self.test_results:
            messagebox.showwarning("警告", "没有测试数据需要保存")
            return
        
        # 生成默认文件名（使用用户说明文本和时间戳）
        user_desc = self.user_description.get().strip()
        if not user_desc:
            user_desc = "测试"
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        default_filename = f"{user_desc}_{timestamp}.csv"
            
        filename = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            title="保存测试数据",
            initialfile=default_filename
        )
        
        if filename:
            try:
                with open(filename, 'w', newline='', encoding='utf-8') as csvfile:
                    fieldnames = ['position', 'actual_angle']
                    writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
                    writer.writeheader()
                    writer.writerows(self.test_results)
                self.logger.info(f"数据已保存到: {filename}")
            except Exception as e:
                messagebox.showerror("保存错误", f"保存数据失败: {str(e)}")
                
    def load_data(self):
        """加载测试数据"""
        filename = filedialog.askopenfilename(
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            title="加载测试数据"
        )
        
        if filename:
            try:
                with open(filename, 'r', encoding='utf-8') as csvfile:
                    reader = csv.DictReader(csvfile)
                    self.test_results = list(reader)
                    
                # 重新计算实时数据用于绘图
                self.real_time_data = {'positions': [], 'angles': [], 'errors': [], 'cumulative_errors': []}
                self.start_angle = None
                
                for i, result in enumerate(self.test_results):
                    position = float(result['position'])
                    angle = float(result['actual_angle'])
                    
                    # 设置起始角度
                    if self.start_angle is None:
                        self.start_angle = angle
                    
                    self.real_time_data['positions'].append(position)
                    self.real_time_data['angles'].append(angle)
                    
                    # 计算角度变化误差和累积误差
                    if i > 0:
                        # 计算角度变化误差，使用实际位置变化和跳变处理
                        previous_angle = float(self.test_results[i-1]['actual_angle'])
                        actual_angle_change = self.calculate_angle_change(previous_angle, angle)
                        actual_position_change = position - float(self.test_results[i-1]['position'])
                        angle_per_step = 360 / float(self.reduction_ratio.get()) / float(self.internal_motor_param.get())
                        theoretical_change = actual_position_change * angle_per_step
                        error = actual_angle_change - theoretical_change
                        self.real_time_data['errors'].append(error)
                        
                        # 累积误差 = 前一个累积误差 + 当前角度变化误差
                        if len(self.real_time_data['cumulative_errors']) > 0:
                            cumulative_error = self.real_time_data['cumulative_errors'][-1] + error
                        else:
                            cumulative_error = error
                        self.real_time_data['cumulative_errors'].append(cumulative_error)
                    else:
                        # 第一个点的累积误差为0
                        self.real_time_data['cumulative_errors'].append(0.0)
                        
                self.update_plot()
                self.logger.info(f"已加载数据: {filename}, 共{len(self.test_results)}个数据点")
                
            except Exception as e:
                messagebox.showerror("加载错误", f"加载数据失败: {str(e)}")
    
    def sanitize_filename(self, filename):
        """清理文件名，移除不安全字符"""
        # 移除或替换不安全的文件名字符
        filename = re.sub(r'[<>:"/\\|?*]', '_', filename)
        # 移除多余的空格和点
        filename = re.sub(r'\s+', '_', filename.strip())
        filename = filename.strip('.')
        # 限制长度
        if len(filename) > 50:
            filename = filename[:50]
        return filename
    
    def generate_unique_filename(self, base_filename):
        """生成唯一的文件名，避免重名"""
        if not os.path.exists(base_filename):
            return base_filename
        
        base, ext = os.path.splitext(base_filename)
        counter = 1
        while True:
            new_filename = f"{base}_{counter}{ext}"
            if not os.path.exists(new_filename):
                return new_filename
            counter += 1
    
    def generate_test_report(self, auto_save=False):
        """生成综合测试报告图片"""
        if len(self.real_time_data['angles']) == 0:
            if not auto_save:
                messagebox.showwarning("警告", "没有测试数据，无法生成报告")
            return
        
        try:
            # 设置中文字体，修复乱码问题
            import matplotlib.font_manager as fm
            
            # 尝试多种中文字体
            chinese_fonts = ['SimHei', 'Microsoft YaHei', 'WenQuanYi Micro Hei', 'DejaVu Sans']
            available_font = None
            
            # 查找系统可用的中文字体
            for font_name in chinese_fonts:
                try:
                    font_prop = fm.FontProperties(fname=fm.findfont(fm.FontProperties(family=[font_name])))
                    if font_prop.get_name() != 'DejaVu Sans' or font_name == 'DejaVu Sans':
                        available_font = font_name
                        break
                except:
                    continue
            
            if available_font:
                plt.rcParams['font.sans-serif'] = [available_font]
            else:
                # 如果没有中文字体，使用默认字体
                plt.rcParams['font.sans-serif'] = ['DejaVu Sans']
            
            plt.rcParams['axes.unicode_minus'] = False
            
            # 创建图形，使用单一曲线图布局，信息显示在图上
            fig = plt.figure(figsize=(14, 8))
            
            # 单一曲线图，占据整个空间
            ax = fig.add_subplot(111)
            self._plot_curves_with_overlay_info(ax)
            
            # 设置整体标题
            user_desc = self.user_description.get().strip() or "测试"
            timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
            fig.suptitle(f'电机精度测试报告 - {user_desc}\n生成时间: {timestamp}', 
                        fontsize=16, fontweight='bold', y=0.95)
            
            # 调整子图间距
            plt.tight_layout(rect=[0, 0, 1, 0.92])
            
            if auto_save:
                # 自动保存
                filename = self._generate_report_filename()
                filepath = self.generate_unique_filename(filename)
                fig.savefig(filepath, dpi=300, bbox_inches='tight', 
                           facecolor='white', edgecolor='none')
                self.logger.info(f"测试报告已保存: {filepath}")
                plt.close(fig)  # 关闭图形以释放内存
            else:
                # 手动保存 - 让用户选择保存位置
                user_desc_clean = self.sanitize_filename(user_desc)
                timestamp_str = datetime.now().strftime('%Y%m%d_%H%M%S')
                default_filename = f"{timestamp_str}_{user_desc_clean}.png"
                
                filename = filedialog.asksaveasfilename(
                    defaultextension=".png",
                    filetypes=[("PNG files", "*.png"), ("All files", "*.*")],
                    title="保存测试报告",
                    initialfile=default_filename
                )
                
                if filename:
                    fig.savefig(filename, dpi=300, bbox_inches='tight', 
                               facecolor='white', edgecolor='none')
                    self.logger.info(f"测试报告已保存: {filename}")
                    messagebox.showinfo("保存成功", f"测试报告已保存:\n{filename}")
                    plt.close(fig)
                else:
                    plt.show()  # 如果用户取消保存，则显示图形
                    
        except Exception as e:
            self.logger.error(f"生成测试报告失败: {str(e)}")
            if not auto_save:
                messagebox.showerror("生成报告失败", f"生成测试报告时发生错误:\n{str(e)}")
    
    def _generate_report_filename(self):
        """生成报告文件名"""
        user_desc = self.user_description.get().strip() or "测试"
        user_desc_clean = self.sanitize_filename(user_desc)
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        return f"{timestamp}_{user_desc_clean}.png"
    
    def _plot_curves_with_info(self, ax):
        """绘制增强的曲线图，包含信息"""
        angles = self.real_time_data['angles']
        errors = self.real_time_data['errors']
        cumulative_errors = self.real_time_data['cumulative_errors']
        
        # 绘制角度变化误差曲线（跳过第一个点）
        if len(errors) > 0 and len(angles) > len(errors):
            angle_error_x = angles[1:len(errors)+1]  # 确保x和y数组长度一致
            if len(angle_error_x) == len(errors):
                ax.plot(angle_error_x, errors, 'b-', linewidth=2, label='角度变化误差', alpha=0.8)
        
        # 绘制累积误差曲线（灰色）
        if len(cumulative_errors) > 0 and len(angles) >= len(cumulative_errors):
            cumulative_error_x = angles[:len(cumulative_errors)]
            if len(cumulative_error_x) == len(cumulative_errors):
                ax.plot(cumulative_error_x, cumulative_errors, 'gray', linewidth=2, label='累积误差', alpha=0.8)
        
        ax.set_xlabel('实际角度 (°)', fontsize=12)
        ax.set_ylabel('角度误差 (°)', fontsize=12)
        ax.set_title('实时角度误差曲线', fontsize=14, fontweight='bold')
        ax.grid(True, alpha=0.3)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.5)
        ax.legend(fontsize=10)
        
        # 设置坐标轴范围
        ax.set_xlim(0, 360)
        if len(errors + cumulative_errors) > 0:
            all_errors = errors + cumulative_errors
            error_range = max(all_errors) - min(all_errors) if all_errors else 0.1
            margin = max(0.001, error_range * 0.1)
            ax.set_ylim(min(all_errors) - margin, max(all_errors) + margin)
    
    def _plot_curves_with_overlay_info(self, ax):
        """绘制曲线图，并在图上叠加显示信息"""
        angles = self.real_time_data['angles']
        errors = self.real_time_data['errors']
        cumulative_errors = self.real_time_data['cumulative_errors']
        
        # 绘制角度变化误差曲线（跳过第一个点）
        if len(errors) > 0 and len(angles) > len(errors):
            angle_error_x = angles[1:len(errors)+1]  # 确保x和y数组长度一致
            if len(angle_error_x) == len(errors):
                ax.plot(angle_error_x, errors, 'b-', linewidth=2, label='角度变化误差', alpha=0.8)
        
        # 绘制累积误差曲线（灰色）
        if len(cumulative_errors) > 0 and len(angles) >= len(cumulative_errors):
            cumulative_error_x = angles[:len(cumulative_errors)]
            if len(cumulative_error_x) == len(cumulative_errors):
                ax.plot(cumulative_error_x, cumulative_errors, 'gray', linewidth=2, label='累积误差', alpha=0.8)
        
        ax.set_xlabel('实际角度 (°)', fontsize=12)
        ax.set_ylabel('角度误差 (°)', fontsize=12)
        ax.set_title('实时角度误差曲线', fontsize=14, fontweight='bold')
        ax.grid(True, alpha=0.3)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.5)
        ax.legend(fontsize=10, loc='upper left')
        
        # 设置坐标轴范围
        ax.set_xlim(0, 360)
        if len(errors + cumulative_errors) > 0:
            all_errors = errors + cumulative_errors
            error_range = max(all_errors) - min(all_errors) if all_errors else 0.1
            margin = max(0.001, error_range * 0.1)
            ax.set_ylim(min(all_errors) - margin, max(all_errors) + margin)
        
        # 在图上叠加显示信息
        self._add_info_overlay(ax)
    
    def _add_info_overlay(self, ax):
        """在曲线图上添加信息叠加"""
        # 准备所有信息文本
        info_lines = []
        
        # 测试参数
        info_lines.append("测试参数:")
        info_lines.append(f"  减速比: {self.reduction_ratio.get()}")
        info_lines.append(f"  内部电机参数: {self.internal_motor_param.get()}")
        info_lines.append("")
        
        # 统计数据
        errors = self.real_time_data['errors']
        cumulative_errors = self.real_time_data['cumulative_errors']
        
        info_lines.append("统计数据:")
        info_lines.append(f"  测试点数: {len(self.real_time_data['angles'])}")
        info_lines.append(f"  误差>0.1次数: {self.error_count}")
        
        if errors:
            max_error = max([abs(e) for e in errors])
            avg_error = sum([abs(e) for e in errors]) / len(errors)
            info_lines.append(f"  最大角度误差: {max_error:.4f}°")
            info_lines.append(f"  平均角度误差: {avg_error:.4f}°")
        
        if cumulative_errors:
            max_cum_error = max([abs(e) for e in cumulative_errors])
            final_cum_error = cumulative_errors[-1] if cumulative_errors else 0
            info_lines.append(f"  最大累积误差: {max_cum_error:.4f}°")
            info_lines.append(f"  最终累积误差: {final_cum_error:.4f}°")
        
        # 用户说明（如果有）
        user_desc = self.user_description.get().strip()
        if user_desc and user_desc != "测试":
            info_lines.append("")
            info_lines.append("用户说明:")
            # 自动换行处理长文本
            import textwrap
            wrapped_lines = textwrap.wrap(user_desc, width=30)
            for line in wrapped_lines:
                info_lines.append(f"  {line}")
        
        # 在图的右上角显示信息
        info_text = '\n'.join(info_lines)
        ax.text(0.98, 0.98, info_text, ha='right', va='top', 
                fontsize=9, 
                bbox=dict(boxstyle="round,pad=0.5", facecolor='white', alpha=0.8, edgecolor='gray'),
                transform=ax.transAxes)
    
    def _plot_combined_info(self, ax):
        """绘制合并的信息区域"""
        ax.axis('off')  # 隐藏坐标轴
        
        # 准备所有信息文本
        info_text = []
        
        # 测试参数
        info_text.append("【测试参数】")
        info_text.append(f"外部减速比: {self.reduction_ratio.get()}")
        info_text.append(f"内部电机参数: {self.internal_motor_param.get()}")
        info_text.append("")
        
        # 统计数据
        errors = self.real_time_data['errors']
        cumulative_errors = self.real_time_data['cumulative_errors']
        
        info_text.append("【统计数据】")
        info_text.append(f"测试点数: {len(self.real_time_data['angles'])}")
        info_text.append(f"误差>0.1次数: {self.error_count}")
        
        if errors:
            max_error = max([abs(e) for e in errors])
            avg_error = sum([abs(e) for e in errors]) / len(errors)
            info_text.append(f"最大角度误差: {max_error:.4f}°")
            info_text.append(f"平均角度误差: {avg_error:.4f}°")
        
        if cumulative_errors:
            max_cum_error = max([abs(e) for e in cumulative_errors])
            final_cum_error = cumulative_errors[-1] if cumulative_errors else 0
            info_text.append(f"最大累积误差: {max_cum_error:.4f}°")
            info_text.append(f"最终累积误差: {final_cum_error:.4f}°")
        
        info_text.append("")
        
        # 用户说明
        user_desc = self.user_description.get().strip()
        if user_desc and user_desc != "测试":
            info_text.append("【用户说明】")
            # 自动换行处理长文本
            import textwrap
            wrapped_lines = textwrap.wrap(user_desc, width=20)
            info_text.extend(wrapped_lines)
        
        # 在ax上显示文本
        full_text = '\n'.join(info_text)
        ax.text(0.05, 0.95, full_text, ha='left', va='top', 
                fontsize=9, family='monospace',
                bbox=dict(boxstyle="round,pad=0.3", facecolor='lightblue', alpha=0.1),
                transform=ax.transAxes)
    
    def _plot_curves(self, ax):
        """绘制曲线图"""
        angles = self.real_time_data['angles']
        errors = self.real_time_data['errors']
        cumulative_errors = self.real_time_data['cumulative_errors']
        
        # 绘制角度变化误差曲线（跳过第一个点）
        if len(errors) > 0 and len(angles) > len(errors):
            angle_error_x = angles[1:len(errors)+1]  # 确保x和y数组长度一致
            if len(angle_error_x) == len(errors):
                ax.plot(angle_error_x, errors, 'b-', linewidth=2, label='角度变化误差', alpha=0.8)
        
        # 绘制累积误差曲线（改为灰色）
        if len(cumulative_errors) > 0 and len(angles) >= len(cumulative_errors):
            cumulative_error_x = angles[:len(cumulative_errors)]
            if len(cumulative_error_x) == len(cumulative_errors):
                ax.plot(cumulative_error_x, cumulative_errors, 'gray', linewidth=2, label='累积误差', alpha=0.8)
        
        ax.set_xlabel('实际角度 (°)')
        ax.set_ylabel('角度误差 (°)')
        ax.set_title('实时角度误差曲线')
        ax.grid(True, alpha=0.3)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.5)
        ax.legend()
        
        # 设置坐标轴范围
        ax.set_xlim(0, 360)
        if len(errors + cumulative_errors) > 0:
            all_errors = errors + cumulative_errors
            error_range = max(all_errors) - min(all_errors)
            margin = max(0.001, error_range * 0.1)
            ax.set_ylim(min(all_errors) - margin, max(all_errors) + margin)
    
    def _plot_parameters_table(self, ax):
        """绘制测试参数表格"""
        ax.axis('off')  # 隐藏坐标轴
        
        # 准备参数数据（简化显示）
        params_data = [
            ['参数名称', '数值'],
            ['外部减速比', f"{self.reduction_ratio.get()}"],
            ['内部电机参数', f"{self.internal_motor_param.get()}"]
        ]
        
        # 创建表格
        table = ax.table(cellText=params_data, loc='center', cellLoc='left')
        table.auto_set_font_size(False)
        table.set_fontsize(9)
        table.scale(1, 1.8)
        
        # 设置表格样式
        for i in range(len(params_data)):
            for j in range(len(params_data[i])):
                cell = table[(i, j)]
                if i == 0:  # 标题行
                    cell.set_facecolor('#4CAF50')
                    cell.set_text_props(weight='bold', color='white')
                else:
                    cell.set_facecolor('#f0f0f0' if i % 2 == 0 else 'white')
        
        ax.set_title('测试参数', fontweight='bold', pad=20)
    
    def _plot_statistics_summary(self, ax):
        """绘制实时数据统计汇总"""
        ax.axis('off')  # 隐藏坐标轴
        
        # 计算统计数据
        errors = self.real_time_data['errors']
        cumulative_errors = self.real_time_data['cumulative_errors']
        
        stats_data = [
            ['统计项目', '数值'],
            ['测试点数', f"{len(self.real_time_data['angles'])}"],
            ['误差>0.1次数', f"{self.error_count}"]
        ]
        
        if errors:
            max_error = max([abs(e) for e in errors])
            avg_error = sum([abs(e) for e in errors]) / len(errors)
            stats_data.extend([
                ['最大角度误差', f"{max_error:.4f}°"],
                ['平均角度误差', f"{avg_error:.4f}°"]
            ])
        
        if cumulative_errors:
            max_cum_error = max([abs(e) for e in cumulative_errors])
            final_cum_error = cumulative_errors[-1] if cumulative_errors else 0
            stats_data.extend([
                ['最大累积误差', f"{max_cum_error:.4f}°"],
                ['最终累积误差', f"{final_cum_error:.4f}°"]
            ])
        
        # 创建表格
        table = ax.table(cellText=stats_data, loc='center', cellLoc='left')
        table.auto_set_font_size(False)
        table.set_fontsize(9)
        table.scale(1, 1.8)
        
        # 设置表格样式
        for i in range(len(stats_data)):
            for j in range(len(stats_data[i])):
                cell = table[(i, j)]
                if i == 0:  # 标题行
                    cell.set_facecolor('#2196F3')
                    cell.set_text_props(weight='bold', color='white')
                else:
                    cell.set_facecolor('#f0f0f0' if i % 2 == 0 else 'white')
        
        ax.set_title('统计数据汇总', fontweight='bold', pad=20)
    
    def _plot_user_description(self, ax):
        """绘制用户说明文本"""
        ax.axis('off')  # 隐藏坐标轴
        
        user_desc = self.user_description.get().strip()
        if not user_desc:
            user_desc = "无说明文本"
        
        # 添加说明文本
        ax.text(0.5, 0.5, user_desc, ha='center', va='center', 
                fontsize=12, wrap=True, 
                bbox=dict(boxstyle="round,pad=0.5", facecolor='lightyellow', alpha=0.8))
        
        ax.set_title('用户说明', fontweight='bold', pad=20)
    
    def generate_report_button_clicked(self):
        """手动生成测试报告按钮点击事件"""
        self.generate_test_report(auto_save=False)
                
    def on_closing(self):
        """窗口关闭事件"""
        self.save_settings()
        if self.is_testing:
            result = messagebox.askyesno("确认", "测试正在进行中，确定要退出吗？")
            if not result:
                return
        
        # 停止所有后台线程
        self.stop_real_time_reading()
        
        # 断开所有连接
        if self.motor_connected or self.encoder_connected:
            self.disconnect_devices()
                
        self.root.destroy()

class CustomMotorPrecisionTester(MotorPrecisionTester):
    """自定义的电机精度测试器，支持GUI回调"""
    
    def __init__(self, encoder_port, esp32_ip, reduction_ratio, internal_motor_param, user_description, 
                 test_positions, step_interval=0.8, gui_callback=None, motor_controller=None, encoder_reader=None, position_tolerance=0.1):
        super().__init__(encoder_port, esp32_ip, reduction_ratio, internal_motor_param, enable_plot=False, step_interval=step_interval, position_tolerance=position_tolerance)
        self.test_positions = test_positions
        self.gui_callback = gui_callback
        self.user_description = user_description
        
        # 如果传入了已连接的实例，使用它们
        if motor_controller is not None:
            self.motor_controller = motor_controller
        if encoder_reader is not None:
            self.encoder_reader = encoder_reader
        
    def run_test(self):
        """重写测试方法，跳过编码器连接步骤"""
        import time
        import matplotlib.pyplot as plt
        from motor_precision_test import logger
        
        logger.info("=== 开始电机精度测试 ===")
        logger.info(f"减速比: {self.reduction_ratio}, 内部电机参数: {self.internal_motor_param}, 步长间隔: {self.step_interval}, 理论步长: {self.theoretical_step:.5f}°")
        logger.info(f"测试位置点: {len(self.test_positions)}个点")
        
        # 设置动态绘图
        self.setup_dynamic_plot()
        
        # 跳过编码器连接，因为GUI已经连接了
        # 检查编码器是否已连接
        if not self.encoder_reader or not self.encoder_reader.is_connected:
            logger.error("编码器未连接")
            return False
        
        # 清除电机错误
        self.motor_controller.clear_errors()
        time.sleep(1)
        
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
            # 确保电机失能
            self.motor_controller.disable_motor()
            # 不关闭编码器连接，因为GUI还要使用
            # 保持绘图窗口打开
            if self.enable_plot:
                plt.ioff()  # 关闭交互模式
                plt.show()  # 保持窗口显示

    def test_single_position(self, position):
        """重写单个位置测试方法，添加GUI回调"""
        result = super().test_single_position(position)
        
        if result and self.gui_callback:
            error = None
            if len(self.actual_angles) > 1 and len(self.actual_positions) > 1:
                actual_angle_change = self.actual_angles[-1] - self.actual_angles[-2]
                actual_position_change = self.actual_positions[-1] - self.actual_positions[-2]
                angle_per_step = 360 / self.reduction_ratio / self.internal_motor_param
                theoretical_change = actual_position_change * angle_per_step
                error = actual_angle_change - theoretical_change
                
            # 回调GUI更新
            progress = len(self.actual_angles)
            self.gui_callback(position, result['actual_angle'], error, progress)
            
        return result

class ODriveMotorPrecisionTester:
    """基于ODrive的电机精度测试器"""
    
    def __init__(self, encoder_reader, odrive_controller, reduction_ratio, internal_motor_param, 
                 user_description, test_positions, step_interval=0.8, gui_callback=None, position_tolerance=0.1):
        self.encoder_reader = encoder_reader
        self.odrive_controller = odrive_controller
        self.reduction_ratio = reduction_ratio
        self.internal_motor_param = internal_motor_param
        self.user_description = user_description
        self.test_positions = test_positions
        self.step_interval = step_interval
        self.gui_callback = gui_callback
        self.position_tolerance = position_tolerance
        
        # 测试数据
        self.test_results = []
        self.actual_angles = []
        self.actual_positions = []
        self.stop_requested = False
        
        # 日志
        self.logger = logging.getLogger(__name__)
        
    def run_test(self):
        """运行ODrive测试"""
        import time
        
        self.logger.info("=== 开始ODrive电机精度测试 ===")
        self.logger.info(f"减速比: {self.reduction_ratio}, 内部电机参数: {self.internal_motor_param}")
        self.logger.info(f"测试位置点: {len(self.test_positions)}个点")
        
        try:
            # 配置位置控制模式
            if not self.odrive_controller.set_position_mode():
                self.logger.error("设置位置模式失败")
                return False
            
            # 使能电机
            if not self.odrive_controller.enable_motor():
                self.logger.error("使能电机失败")
                return False
            
            time.sleep(1)  # 等待使能完成
            
            # 逐个测试每个位置
            for i, position in enumerate(self.test_positions):
                if self.stop_requested:
                    self.logger.info("测试被用户停止")
                    break
                    
                self.logger.info(f"\n进度: {i+1}/{len(self.test_positions)}")
                self.logger.info(f"=== 测试位置: {position} ===")
                
                result = self.test_single_position(position)
                if result:
                    self.test_results.append(result)
                    self.actual_positions.append(position)
                    self.actual_angles.append(result['actual_angle'])
                else:
                    self.logger.warning(f"位置 {position} 测试失败，跳过")
                
                if self.stop_requested:
                    break
                
                # 测试间隔
                if i < len(self.test_positions) - 1:
                    time.sleep(2)
            
            # 失能电机
            self.odrive_controller.disable_motor()
            
            if self.stop_requested:
                self.logger.info("=== ODrive精度测试被停止 ===")
                return False
            else:
                self.logger.info("=== ODrive精度测试完成 ===")
                return True
                
        except Exception as e:
            self.logger.error(f"ODrive测试过程中发生错误: {str(e)}")
            return False
        finally:
            # 确保电机失能
            self.odrive_controller.disable_motor()
    
    def test_single_position(self, position):
        """测试单个位置"""
        import time
        
        try:
            # 移动到目标位置
            if not self.odrive_controller.set_position(position):
                self.logger.error(f"设置位置到 {position} 失败")
                return None
            
            # 等待到达位置
            max_wait_time = 5.0  # 最大等待5秒
            start_time = time.time()
            
            while time.time() - start_time < max_wait_time:
                if self.stop_requested:
                    return None
                
                # 获取当前位置
                status = self.odrive_controller.get_status()
                if status and 'position' in status:
                    current_pos = status['position']
                    error = abs(current_pos - position)
                    
                    # 检查是否到达目标位置
                    if error < self.position_tolerance:
                        self.logger.info(f"到达目标位置！当前位置: {current_pos:.3f}")
                        break
                else:
                    self.logger.warning("无法获取电机位置")
                
                time.sleep(0.1)
            
            # 等待位置稳定并连续读取确认
            time.sleep(0.5)  # 等待稳定
            
            # 连续读取电机位置，确保稳定
            position_readings = []
            required_stable_readings = 5  # 需要5次连续稳定读取
            stability_threshold = 0.001   # 位置稳定阈值
            max_wait_time = 30.0  # 最长等待30秒
            
            start_time = time.time()
            while time.time() - start_time < max_wait_time:
                if self.stop_requested:
                    return None
                    
                status = self.odrive_controller.get_status()
                if status and 'position' in status:
                    current_pos = status['position']
                    position_readings.append(current_pos)
                    
                    # 保持最近的读取记录
                    if len(position_readings) > required_stable_readings:
                        position_readings.pop(0)
                    
                    # 检查最近的读取是否都稳定
                    if len(position_readings) >= required_stable_readings:
                        # 检查最近5个读数的最大差值是否小于阈值
                        max_pos = max(position_readings)
                        min_pos = min(position_readings)
                        if (max_pos - min_pos) < stability_threshold:
                            # 连续读数稳定，使用平均值
                            final_position = sum(position_readings) / len(position_readings)
                            self.logger.info(f"电机位置稳定: {final_position:.4f} (变化范围: {max_pos - min_pos:.4f})")
                            break
                
                time.sleep(0.1)
            else:
                # 30秒内未达到稳定要求
                if position_readings:
                    final_position = sum(position_readings) / len(position_readings)
                    if len(position_readings) >= required_stable_readings:
                        max_pos = max(position_readings[-required_stable_readings:])
                        min_pos = min(position_readings[-required_stable_readings:])
                        self.logger.warning(f"电机位置30秒内未稳定，最大变化: {max_pos - min_pos:.4f}，使用平均值")
                    else:
                        self.logger.warning(f"电机位置30秒内未稳定，读取数不足，使用最后值")
                else:
                    final_position = position
                    self.logger.warning("电机位置30秒内无有效读取，使用目标值")
            
            # 连续读取编码器角度，确保稳定
            angle_readings = []
            angle_stability_threshold = 0.01   # 角度稳定阈值（度）
            
            start_time = time.time()
            while time.time() - start_time < max_wait_time:
                if self.stop_requested:
                    return None
                    
                current_angle = self.encoder_reader.read_angle()
                if current_angle is not None:
                    angle_readings.append(current_angle)
                    
                    # 保持最近的读取记录
                    if len(angle_readings) > required_stable_readings:
                        angle_readings.pop(0)
                    
                    # 检查最近的读取是否都稳定
                    if len(angle_readings) >= required_stable_readings:
                        # 检查最近5个读数的最大差值是否小于阈值
                        max_angle = max(angle_readings)
                        min_angle = min(angle_readings)
                        angle_range = max_angle - min_angle
                        
                        # 处理角度跨越360度边界的情况
                        if angle_range > 180:
                            # 可能跨越了360度边界，重新计算
                            normalized_angles = []
                            base_angle = angle_readings[0]
                            for a in angle_readings:
                                diff = a - base_angle
                                while diff > 180:
                                    diff -= 360
                                while diff < -180:
                                    diff += 360
                                normalized_angles.append(base_angle + diff)
                            
                            max_angle = max(normalized_angles)
                            min_angle = min(normalized_angles)
                            angle_range = max_angle - min_angle
                        
                        if angle_range < angle_stability_threshold:
                            # 连续读数稳定，使用平均值
                            angle = sum(angle_readings) / len(angle_readings)
                            self.logger.info(f"编码器角度稳定: {angle:.3f}° (变化范围: {angle_range:.3f}°)")
                            break
                
                time.sleep(0.1)
            else:
                # 30秒内未达到稳定要求
                if angle_readings:
                    angle = sum(angle_readings) / len(angle_readings)
                    if len(angle_readings) >= required_stable_readings:
                        max_angle = max(angle_readings[-required_stable_readings:])
                        min_angle = min(angle_readings[-required_stable_readings:])
                        self.logger.warning(f"编码器角度30秒内未稳定，最大变化: {max_angle - min_angle:.3f}°，使用平均值")
                    else:
                        self.logger.warning(f"编码器角度30秒内未稳定，读取数不足，使用最后值")
                else:
                    self.logger.error("编码器角度30秒内无有效读取")
                    return None
            
            self.logger.info(f"目标位置: {position:.3f}, 实际位置: {final_position:.3f}, 编码器角度: {angle:.3f}°")
            
            result = {
                'position': final_position,
                'actual_angle': angle
            }
            
            # GUI回调
            if self.gui_callback:
                error = None
                if len(self.actual_angles) > 0:
                    # 计算角度变化误差
                    previous_angle = self.actual_angles[-1]
                    actual_angle_change = angle - previous_angle
                    # 处理360度跳变
                    while actual_angle_change > 180:
                        actual_angle_change -= 360
                    while actual_angle_change < -180:
                        actual_angle_change += 360
                    
                    # 计算理论角度变化
                    previous_position = self.actual_positions[-1]
                    position_change = final_position - previous_position
                    angle_per_step = 360 / self.reduction_ratio / self.internal_motor_param
                    theoretical_change = position_change * angle_per_step
                    
                    error = actual_angle_change - theoretical_change
                
                progress = len(self.actual_angles) + 1
                self.gui_callback(final_position, angle, error, progress)
            
            return result
            
        except Exception as e:
            self.logger.error(f"测试位置 {position} 时发生错误: {str(e)}")
            return None
    
    def stop_test(self):
        """停止测试"""
        self.stop_requested = True

def main():
    """主函数"""
    root = tk.Tk()
    app = MotorPrecisionGUI(root)
    
    # 设置窗口关闭事件
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    
    # 启动GUI
    root.mainloop()

if __name__ == "__main__":
    main()