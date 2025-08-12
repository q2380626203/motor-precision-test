#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ODrive电机位置监控示例
"""

import odrive
import time

def monitor_position():
    """监控电机位置"""
    try:
        # 连接ODrive
        print("正在连接ODrive...")
        odrv0 = odrive.find_any()
        
        if odrv0 is None:
            print("未找到ODrive设备")
            return
        
        print("ODrive连接成功！")
        print("开始监控电机位置...")
        print("按Ctrl+C停止监控")
        print()
        
        axis = odrv0.axis0  # 使用轴0
        
        # 实时监控位置
        try:
            while True:
                # 获取位置信息
                position = axis.encoder.pos_estimate      # 位置估计值（转）
                velocity = axis.encoder.vel_estimate      # 速度估计值（转/秒）
                count = axis.encoder.count_in_cpr         # CPR内计数
                shadow_count = axis.encoder.shadow_count  # 影子计数
                
                # 获取电流信息
                current_q = axis.motor.current_control.Iq_measured  # Q轴电流
                current_d = axis.motor.current_control.Id_measured  # D轴电流
                
                # 获取状态
                state = axis.current_state
                
                # 显示信息
                print(f"位置: {position:8.3f} 转 | "
                      f"速度: {velocity:8.3f} 转/秒 | "
                      f"电流: {current_q:6.2f}A | "
                      f"状态: {state}")
                
                time.sleep(0.1)  # 100ms更新间隔
                
        except KeyboardInterrupt:
            print("\n监控已停止")
            
    except Exception as e:
        print(f"错误: {e}")
    
    finally:
        if 'odrv0' in locals():
            odrv0.release()

def position_test():
    """位置控制测试"""
    try:
        print("正在连接ODrive...")
        odrv0 = odrive.find_any()
        
        if odrv0 is None:
            print("未找到ODrive设备")
            return
        
        axis = odrv0.axis0
        
        print("配置位置控制模式...")
        # 配置位置控制
        axis.controller.config.input_mode = 3   # INPUT_MODE_POS_FILTER
        axis.controller.config.control_mode = 3 # CONTROL_MODE_POSITION_CONTROL
        
        print("使能电机...")
        axis.requested_state = 8  # AXIS_STATE_CLOSED_LOOP_CONTROL
        
        time.sleep(1)
        
        # 测试几个位置
        test_positions = [0, 1, 2, 0, -1, 0]
        
        for target_pos in test_positions:
            print(f"\n移动到位置: {target_pos} 转")
            axis.controller.input_pos = target_pos
            
            # 等待到达位置
            start_time = time.time()
            while time.time() - start_time < 3:  # 最多等待3秒
                current_pos = axis.encoder.pos_estimate
                error = abs(current_pos - target_pos)
                
                print(f"当前位置: {current_pos:.3f} 转, 误差: {error:.3f}")
                
                if error < 0.05:  # 误差小于0.05转认为到达
                    print("到达目标位置！")
                    break
                    
                time.sleep(0.1)
        
        print("\n失能电机...")
        axis.requested_state = 1  # AXIS_STATE_IDLE
        
    except Exception as e:
        print(f"错误: {e}")
    
    finally:
        if 'odrv0' in locals():
            odrv0.release()

if __name__ == "__main__":
    print("ODrive位置监控程序")
    print("1. 实时监控位置")
    print("2. 位置控制测试")
    
    choice = input("请选择功能 (1/2): ").strip()
    
    if choice == '1':
        monitor_position()
    elif choice == '2':
        position_test()
    else:
        print("无效选择")