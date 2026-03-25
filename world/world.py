import numpy as np

def generate_smooth_sdf():
    # 参数设置
    radius = 3.0          # 边界半径
    height = 1.0          # 墙高
    num_segments = 72     # 分段数（越多越圆，72表示每5度一段）
    wall_thickness = 0.1  # 墙厚
    
    # 物理参数 (防止穿模/空转)
    physics_params = """<surface><contact><ode><kp>1e8</kp><kd>1.0</kd><minDepth>0.001</minDepth><maxVel>0.1</maxVel></ode></contact></surface>"""

    # 1. 计算每一段的尺寸
    # 为了保证连续，宽度需要稍微大一点点以产生重叠
    angle_step = 2 * np.pi / num_segments
    # 弦长公式 + 额外重叠量
    segment_width = 2 * radius * np.tan(angle_step / 2) + 0.02

    # 2. 生成边界墙体的 XML (所有段在一个Link里，性能更好)
    boundary_xml = '    <model name="boundary_ring">\n      <static>true</static>\n      <link name="wall_link">\n'
    
    for i in range(num_segments):
        theta = i * angle_step
        x = radius * np.cos(theta)
        y = radius * np.sin(theta)
        # 墙体朝向：切线方向 (theta + 90度)
        yaw = theta + np.pi / 2
        
        boundary_xml += f"""
        <visual name="v_{i}">
          <pose>{x:.4f} {y:.4f} {height/2} 0 0 {yaw:.4f}</pose>
          <geometry><box><size>{segment_width:.4f} {wall_thickness} {height}</size></box></geometry>
          <material><diffuse>0.7 0.7 0.7 1</diffuse></material>
        </visual>
        <collision name="c_{i}">
          <pose>{x:.4f} {y:.4f} {height/2} 0 0 {yaw:.4f}</pose>
          <geometry><box><size>{segment_width:.4f} {wall_thickness} {height}</size></box></geometry>
          {physics_params}
        </collision>"""
        
    boundary_xml += '\n      </link>\n    </model>'

    # 3. 生成障碍物 (3x3 矩阵, 避开 (0,0))
    obs_xml = '\n    <model name="obstacles">\n      <static>true</static>'
    obs_indices = [-1, 0, 1]
    spacing = 1.6 # 间距
    count = 1
    
    for ix in obs_indices:
        for iy in obs_indices:
            if ix == 0 and iy == 0: continue # 跳过原点
            
            x = ix * spacing
            y = iy * spacing
            obs_xml += f"""
      <link name="obs_{count}"><pose>{x} {y} 0.5 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>0.25</radius><length>1.0</length></cylinder></geometry>
        {physics_params}
        </collision>
        <visual name="v"><geometry><cylinder><radius>0.25</radius><length>1.0</length></cylinder></geometry>
        <material><ambient>0.3 0.3 0.8 1</ambient><diffuse>0.3 0.3 0.8 1</diffuse></material></visual>
      </link>"""
            count += 1
    obs_xml += '\n    </model>'

    print(boundary_xml)
    print(obs_xml)

# 运行函数查看生成的 XML 片段
if __name__ == "__main__":
    generate_smooth_sdf()
