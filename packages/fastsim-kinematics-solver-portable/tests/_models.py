from __future__ import annotations

import math

TWO_LINK_URDF = f"""
<robot name="two_link">
  <link name="base"/><link name="link1"/><link name="link2"/><link name="tool"/>
  <joint name="shoulder" type="revolute">
    <parent link="base"/><child link="link1"/><axis xyz="0 0 1"/>
    <limit lower="{-math.pi}" upper="{math.pi}" effort="1" velocity="1"/>
  </joint>
  <joint name="elbow" type="continuous">
    <parent link="link1"/><child link="link2"/><origin xyz="1 0 0"/><axis xyz="0 0 2"/>
  </joint>
  <joint name="tool_fixed" type="fixed">
    <parent link="link2"/><child link="tool"/><origin xyz="1 0 0"/>
  </joint>
</robot>
"""

LIMITED_ONE_LINK_URDF = """
<robot name="limited">
  <link name="base"/><link name="arm"/><link name="tool"/>
  <joint name="joint" type="revolute">
    <parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
    <limit lower="-0.2" upper="0.2" effort="1" velocity="1"/>
  </joint>
  <joint name="tool_fixed" type="fixed">
    <parent link="arm"/><child link="tool"/><origin xyz="1 0 0"/>
  </joint>
</robot>
"""

VIRTUAL_PRISMATIC_URDF = """
<robot name="virtual_base">
  <link name="world"/><link name="virtual_x_link"/><link name="tool"/>
  <joint name="virtual_x" type="prismatic">
    <parent link="world"/><child link="virtual_x_link"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <joint name="tool_fixed" type="fixed">
    <parent link="virtual_x_link"/><child link="tool"/><origin xyz="0.2 0 0"/>
  </joint>
</robot>
"""

ROTATED_PRISMATIC_URDF = f"""
<robot name="rotated_prismatic">
  <link name="base"/><link name="mount"/><link name="slider"/><link name="tool"/>
  <joint name="mount_fixed" type="fixed">
    <parent link="base"/><child link="mount"/><origin xyz="1 0 0" rpy="0 0 {math.pi / 2.0}"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="mount"/><child link="slider"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="1" effort="1" velocity="1"/>
  </joint>
  <joint name="tool_fixed" type="fixed">
    <parent link="slider"/><child link="tool"/><origin xyz="0.2 0 0"/>
  </joint>
</robot>
"""

DOUBLE_ARM_URDF = """
<robot name="double_arm">
  <link name="base"/>
  <link name="left_shoulder"/><link name="left_tool"/>
  <link name="right_shoulder"/><link name="right_tool"/>
  <joint name="left_joint" type="revolute">
    <parent link="base"/><child link="left_shoulder"/><origin xyz="0 0.5 0"/><axis xyz="0 0 1"/>
    <limit lower="-1.5" upper="1.5" effort="1" velocity="1"/>
  </joint>
  <joint name="left_tip" type="fixed">
    <parent link="left_shoulder"/><child link="left_tool"/><origin xyz="1 0 0"/>
  </joint>
  <joint name="right_joint" type="revolute">
    <parent link="base"/><child link="right_shoulder"/><origin xyz="0 -0.5 0"/><axis xyz="0 0 1"/>
    <limit lower="-1.5" upper="1.5" effort="1" velocity="1"/>
  </joint>
  <joint name="right_tip" type="fixed">
    <parent link="right_shoulder"/><child link="right_tool"/><origin xyz="1 0 0"/>
  </joint>
</robot>
"""

_SEVEN_AXES = ("0 0 1", "0 1 0", "0 1 0", "1 0 0", "0 1 0", "1 0 0", "0 0 1")
_SEVEN_LINKS = "".join(f'<link name="link{index}"/>' for index in range(8)) + '<link name="tool"/>'
_SEVEN_JOINTS = "".join(
    f"""<joint name="joint{index}" type="revolute">
      <parent link="link{index}"/><child link="link{index + 1}"/>
      <origin xyz="0.2 0 0"/><axis xyz="{axis}"/>
      <limit lower="-2.5" upper="2.5" effort="1" velocity="1"/>
    </joint>"""
    for index, axis in enumerate(_SEVEN_AXES)
)
SEVEN_DOF_URDF = (
    f'<robot name="seven_dof">{_SEVEN_LINKS}{_SEVEN_JOINTS}'
    '<joint name="tip_fixed" type="fixed"><parent link="link7"/><child link="tool"/>'
    '<origin xyz="0.15 0 0"/></joint></robot>'
)
