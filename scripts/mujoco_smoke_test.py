"""MuJoCo 环境冒烟测试：验证 MJCF 模型能加载、能前进、能渲染一帧。

用法（在项目根目录 遥操作项目/ 下）:
    python scripts/mujoco_smoke_test.py            # 只做无界面验证
    python scripts/mujoco_smoke_test.py --viewer   # 额外打开交互窗口

前置依赖: pip install "mujoco>=3.2,<4" numpy
"""
import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

# scripts/ 的父目录即项目根，assets 在其下；用绝对路径避免 cwd 差异
ROOT = Path(__file__).resolve().parent.parent
MODEL_XML = ROOT / "assets" / "workcell_so101.xml"


def main() -> int:
    if not MODEL_XML.exists():
        print(f"[FAIL] 找不到模型: {MODEL_XML}", file=sys.stderr)
        return 1

    print(f"[INFO] MuJoCo {mujoco.__version__}")
    print(f"[INFO] 加载模型: {MODEL_XML}")

    # MjModel 是不可变的模型描述，MjData 是可变的状态；二者分离是 MuJoCo 的核心设计
    model = mujoco.MjModel.from_xml_path(str(MODEL_XML))
    data = mujoco.MjData(model)

    print(f"[INFO] nq(位置自由度)={model.nq}  nv(速度自由度)={model.nv}")
    print(f"[INFO] 关节数={model.njnt}  执行器数={model.nu}  geom数={model.ngeom}")

    # mj_forward 只算运动学，不推进时间；适合做 FK / IK 与位姿检查
    mujoco.mj_forward(model, data)
    grasp = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "grasp_center")
    if grasp >= 0:
        print(f"[INFO] 初始 grasp_center 位置 = {np.array(data.site_xpos[grasp])}")

    # mj_step 才真正推进动力学一个 timestep；这里跑 100 步确认不发散
    for _ in range(100):
        mujoco.mj_step(model, data)
    if not np.isfinite(data.qpos).all():
        print("[FAIL] qpos 出现非有限值，仿真发散", file=sys.stderr)
        return 1
    print("[OK] 100 步动力学推进正常，qpos 全部有限")

    # 离屏渲染一帧，验证渲染后端可用（不依赖窗口）
    try:
        renderer = mujoco.Renderer(model, height=240, width=320)
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera="phone_rgb")
        renderer.render()
        print("[OK] 离屏渲染成功 (camera=phone_rgb)")
    except Exception as exc:  # noqa: BLE001 - 冒烟测试需报告任何渲染失败
        print(f"[WARN] 离屏渲染不可用: {exc}")

    if "--viewer" in sys.argv:
        print("[INFO] 启动交互窗口，按 ESC 退出")
        mujoco.viewer.launch(model, data)

    print("[OK] 冒烟测试通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
