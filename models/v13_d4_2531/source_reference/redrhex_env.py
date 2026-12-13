# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

"""
=============================================================================
RedRhex 六足機器人環境 - 使用 RHex 風格的「旋轉步態」運動方式
=============================================================================

【給初學者的說明】
這個檔案定義了機器人如何在虛擬環境中「學習走路」。
想像你在教一隻機器狗學走路：
- 你給它一個「訓練場」（這個環境）
- 告訴它「往前走」的命令（速度指令）
- 當它做對了就給「獎勵」，做錯就「扣分」（獎勵函數）
- 機器人透過不斷嘗試，學會如何走得又快又穩

【RHex 機器人的特殊之處】
一般機器人的腿是「擺動」的（像人走路），但 RHex 的腿是「旋轉」的！

想像這樣：
┌────────────────────────────────────────────────────────────────┐
│ 普通走路機器人：腿前後擺動 ← → ← →                            │
│ RHex 機器人：腿像輪子一樣旋轉 ↻ ↻ ↻                          │
│                                                                │
│ RHex 的 C 型腿（半圓形）旋轉時：                              │
│   1. 腿的底部接觸地面 → 把身體往前推                          │
│   2. 腿的頂部離開地面 → 快速轉到下一個位置                    │
│   3. 重複這個過程 → 機器人就前進了！                          │
└────────────────────────────────────────────────────────────────┘

【三種關節的功能】
┌─────────────────────────────────────────────────────────────────┐
│ 1. 主驅動關節 (Main Drive)                                     │
│    - 編號: 15, 7, 12, 18, 23, 24                               │
│    - 功能: 讓腿持續旋轉，像馬達帶動輪子                        │
│    - 控制方式: 速度控制（告訴它轉多快）                        │
│                                                                 │
│ 2. ABAD 關節 (外展/內收)                                        │
│    - 編號: 14, 6, 11, 17, 22, 21                               │
│    - 功能: 讓腿往外或往內擺，用於轉彎和保持平衡                │
│    - 控制方式: 位置控制（告訴它擺到什麼角度）                  │
│                                                                 │
│ 3. 避震關節 (Damper)                                           │
│    - 編號: 5, 8, 13, 25, 26, 27                                │
│    - 功能: 吸收衝擊，保護機身（像汽車的避震器）                │
│    - 控制方式: 被動式（不用控制，自動吸震）                    │
└─────────────────────────────────────────────────────────────────┘
"""

from __future__ import annotations

import math
import torch
from collections.abc import Sequence

# =============================================================================
# 【匯入模組說明】
# =============================================================================
# Isaac Lab 是 NVIDIA 開發的機器人模擬平台，以下是各模組的功能：

import isaaclab.sim as sim_utils                    # 模擬工具（設定物理環境）
from isaaclab.assets import Articulation            # 關節式機器人（有關節可動的機器人）
from isaaclab.envs import DirectRLEnv               # 強化學習環境基礎類別
from isaaclab.sensors import ContactSensor          # 接觸感測器（偵測碰撞）
from isaaclab.utils.math import quat_apply_inverse, quat_apply, sample_uniform  # 數學工具
import isaaclab.utils.math as math_utils           # 更多數學工具（四元數、旋轉等）

# 可視化工具：用來在畫面上畫箭頭，顯示速度方向
from isaaclab.markers import VisualizationMarkers
from isaaclab.markers.config import GREEN_ARROW_X_MARKER_CFG, RED_ARROW_X_MARKER_CFG

# 從同目錄匯入配置檔案（定義了機器人的各種參數）
from .redrhex_env_cfg import RedrhexEnvCfg
from .abad_target_mapping import map_abad_targets, scale_asymmetric_actions
from .reference_physics import apply_reference_physics, author_reference_stage_physics
from .target_delay import advance_target_delay
from .torsion_spring import (
    actuator_gains,
    energy_work_residual,
    mechanical_power,
    potential_energy,
    reorder_joint_parameters,
    restoring_torque,
    trapezoidal_energy_increment,
    unwrap_ambiguity_mask,
    unwrap_continuous_position,
)


class RedrhexEnv(DirectRLEnv):
    """
    ==========================================================================
    RedRhex 六足機器人強化學習環境
    ==========================================================================
    
    【這個類別是什麼？】
    這是機器人的「訓練場」！它定義了：
    1. 機器人能「看到」什麼（觀測空間）
    2. 機器人能「做」什麼（動作空間）
    3. 什麼是「好」的行為（獎勵函數）
    4. 什麼時候「遊戲結束」（終止條件）
    
    【運動方式說明 - RHex 非對稱 Duty Cycle 步態】
    ┌─────────────────────────────────────────────────────────────────┐
    │ RHex 旋轉步態的工作原理：                                       │
    │                                                                 │
    │ 六隻腳分成兩組，交替運動：                                      │
    │ • Tripod A（三角支撐組 A）：Leg 0, 3, 5 一起動                  │
    │ • Tripod B（三角支撐組 B）：Leg 1, 2, 4 一起動                  │
    │                                                                 │
    │ ★ 核心機制（非對稱 Duty Cycle）：                               │
    │ • 著地相位：腿在小角度範圍內（如 -30°~+30°）緩慢轉動           │
    │            佔時間的 65%，但只轉過約 60° 的角度                  │
    │ • 擺動相位：腿快速轉過剩餘的 300°，準備下一次著地              │
    │            佔時間的 35%，速度是著地的 ~10 倍                    │
    │                                                                 │
    │ 由於 duty_cycle > 50%，兩組著地時間有 30% 重疊                  │
    │ → 任何時刻都至少有一組著地，永不騰空！                          │
    │                                                                 │
    │ ABAD 關節的作用：                                               │
    │ • 直走時：不需要動                                              │
    │ • 轉彎時：調整腿的角度來改變方向                                │
    │ • 側移時：讓腿往外擺，產生側向推力                              │
    └─────────────────────────────────────────────────────────────────┘
    """

    cfg: RedrhexEnvCfg

    def __init__(self, cfg: RedrhexEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)

        # The imported USD contains explicit 1.8 kg CAD masses and continuous
        # AB/AD joints. Apply the audited reference mass/inertia distribution
        # and hard stops before any reward, DR, or reset buffer snapshots them.
        self._reference_physics_application = apply_reference_physics(
            self.robot, self.cfg
        )
        if self._reference_physics_application is not None:
            print(
                "[Reference physics] "
                f"mass={self._reference_physics_application['target_total_mass_kg']:.3f} kg, "
                f"leg={self._reference_physics_application['target_leg_module_mass_kg']:.3f} kg, "
                "AB/AD=-12..+30 deg"
            )

        if hasattr(self, "_foot_contact_sensor"):
            print("[INFO] Exact terminal-foot ContactSensor enabled")
        else:
            print("[INFO] ContactSensor disabled - using height/orientation for body contact detection")

        # 獲取關節索引
        self._setup_joint_indices()

        # 初始化緩衝區
        self._setup_buffers()

        # 初始化速度命令
        self._setup_commands()

        # 初始化步態相位
        self._setup_gait()

        # 打印診斷信息
        self._debug_print_info()

        print(f"[RedrhexEnv] 環境初始化完成")
        if getattr(self.cfg, "spring_run_contract_id", None):
            print(
                f"[RedrhexEnv] 動作空間: {self.cfg.action_space} "
                "(6 main-drive direct targets; ABAD fixed at neutral)"
            )
        else:
            print(
                f"[RedrhexEnv] 動作空間: {self.cfg.action_space} "
                f"({self.num_main_drive_joints} main_drive + {self.num_abad_joints} ABAD)"
            )
        print(f"[RedrhexEnv] 觀測空間: {self.cfg.observation_space}")

        # 自動啟用 debug visualization（如果配置啟用且有 GUI）
        if hasattr(self.cfg, 'draw_debug_vis') and self.cfg.draw_debug_vis:
            if self.sim.has_gui():
                self.set_debug_vis(True)
                print("[RedrhexEnv] Debug visualization 已啟用")
            else:
                print("[RedrhexEnv] 無 GUI 模式，跳過 debug visualization")

        # ★★★ 簡化獎勵模式初始化 ★★★
        self._use_simplified_rewards = getattr(self.cfg, 'use_simplified_rewards', False)
        self._ablation_flags = getattr(self.cfg, 'ablation_flags', {})
        
        if getattr(self.cfg, "spring_run_contract_id", None):
            print("=" * 70)
            print("[RedrhexEnv] SpringRun objective enabled")
            print(
                "[RedrhexEnv] symmetric speed tracking + estimated motor-input / distance"
            )
            print("[RedrhexEnv] legacy gait/reward presets are not active in this task")
            print("=" * 70)
        elif self._use_simplified_rewards:
            print("=" * 70)
            print("[RedrhexEnv] ★★★ 簡化獎勵模式已啟用 ★★★")
            print("[RedrhexEnv] 只使用 8 項核心獎勵，移除 20+ 項冗餘/衝突獎勵")
            active_rewards = [k for k, v in self._ablation_flags.items() if v]
            print(f"[RedrhexEnv] 啟用的獎勵: {active_rewards}")
            print("=" * 70)
        else:
            print("[RedrhexEnv] 使用完整獎勵模式（向後相容）")

    def _setup_joint_indices(self):
        """
        【設置關節索引映射】
        
        這個函數的目的：找出每個關節在「關節列表」中的位置（索引）
        
        為什麼需要索引？
        想像機器人有 18 個關節，程式需要知道「主驅動關節」是第幾個，
        才能正確地讀取它的狀態或發送控制命令。
        
        比喻：就像點名簿，我們需要知道「小明」是第幾號，才能找到他的資料。
        """
        # 獲取所有關節名稱（像是拿到一份點名簿）
        joint_names = self.robot.data.joint_names
        self.num_main_drive_joints = len(self.cfg.main_drive_joint_names)
        self.num_abad_joints = len(self.cfg.abad_joint_names)
        self.num_damper_joints = len(self.cfg.damper_joint_names)
        self._main_action_slice = slice(0, self.num_main_drive_joints)
        self._abad_action_slice = slice(
            self.num_main_drive_joints,
            self.num_main_drive_joints + self.num_abad_joints,
        )
        self._right_leg_indices = [
            idx for idx in getattr(self.cfg, "right_leg_indices", []) if idx < self.num_main_drive_joints
        ]
        self._left_leg_indices = [
            idx for idx in getattr(self.cfg, "left_leg_indices", []) if idx < self.num_main_drive_joints
        ]
        
        # 主驅動關節索引
        self._main_drive_indices = []
        for name in self.cfg.main_drive_joint_names:
            if name in joint_names:
                self._main_drive_indices.append(joint_names.index(name))
            else:
                print(f"⚠️ 警告: 找不到主驅動關節 {name}")
        self._main_drive_indices = torch.tensor(
            self._main_drive_indices, device=self.device, dtype=torch.long
        )

        # ABAD 關節索引
        self._abad_indices = []
        for name in self.cfg.abad_joint_names:
            if name in joint_names:
                self._abad_indices.append(joint_names.index(name))
            else:
                print(f"⚠️ 警告: 找不到 ABAD 關節 {name}")
        self._abad_indices = torch.tensor(
            self._abad_indices, device=self.device, dtype=torch.long
        )
        
        # 避震關節索引
        self._damper_indices = []
        for name in self.cfg.damper_joint_names:
            if name in joint_names:
                self._damper_indices.append(joint_names.index(name))
            else:
                print(f"⚠️ 警告: 找不到避震關節 {name}")
        self._damper_indices = torch.tensor(
            self._damper_indices, device=self.device, dtype=torch.long
        )

        missing_groups = {
            "main_drive": [
                name for name in self.cfg.main_drive_joint_names if name not in joint_names
            ],
            "abad": [name for name in self.cfg.abad_joint_names if name not in joint_names],
            "damper": [name for name in self.cfg.damper_joint_names if name not in joint_names],
        }
        missing_groups = {key: names for key, names in missing_groups.items() if names}
        if missing_groups:
            raise RuntimeError(
                f"Configured RedRHex joints are missing from the USD articulation: {missing_groups}. "
                f"Available joints: {joint_names}"
            )
        if len(self.cfg.leg_direction_multiplier) != self.num_main_drive_joints:
            raise RuntimeError(
                "leg_direction_multiplier length must match main_drive_joint_names length: "
                f"{len(self.cfg.leg_direction_multiplier)} != {self.num_main_drive_joints}"
            )
        
        # Tripod 分組
        self._tripod_a_indices = torch.tensor(
            self.cfg.tripod_a_leg_indices, device=self.device, dtype=torch.long
        )
        self._tripod_b_indices = torch.tensor(
            self.cfg.tripod_b_leg_indices, device=self.device, dtype=torch.long
        )
        
        # 方向乘數 - 從配置讀取
        # 右側腿 (idx 0,1,2) → -1, 左側腿 (idx 3,4,5) → +1
        self._direction_multiplier = torch.tensor(
            self.cfg.leg_direction_multiplier, device=self.device
        ).unsqueeze(0)
        
        print(f"[關節索引] 主驅動: {self._main_drive_indices.tolist()}")
        print(f"[關節索引] ABAD: {self._abad_indices.tolist()}")
        print(f"[關節索引] 避震: {self._damper_indices.tolist()}")
        print(f"[方向乘數] {self.cfg.leg_direction_multiplier}")
        print(f"[Tripod A] indices: {self._tripod_a_indices.tolist()}")
        print(f"[Tripod B] indices: {self._tripod_b_indices.tolist()}")

    def _side_pattern(self, right_value: float, left_value: float, width: int | None = None) -> torch.Tensor:
        """Create a [1, num_joints] tensor from configured right/left leg groups."""
        width = self.num_main_drive_joints if width is None else width
        pattern = torch.zeros(width, device=self.device)
        right_ids = [idx for idx in self._right_leg_indices if idx < width]
        left_ids = [idx for idx in self._left_leg_indices if idx < width]
        if right_ids:
            pattern[right_ids] = right_value
        if left_ids:
            pattern[left_ids] = left_value
        if not right_ids and not left_ids:
            pattern[:] = right_value
        return pattern.unsqueeze(0)

    def _mean_for_leg_indices(self, values: torch.Tensor, indices: Sequence[int]) -> torch.Tensor:
        valid_indices = [idx for idx in indices if idx < values.shape[1]]
        if not valid_indices:
            return torch.zeros(values.shape[0], device=values.device, dtype=values.dtype)
        return values[:, valid_indices].mean(dim=1)

    def _setup_buffers(self):
        """
        【設置內部緩衝區】
        
        緩衝區（Buffer）= 用來暫時存放資料的「記憶空間」
        
        為什麼需要緩衝區？
        1. 儲存機器人的當前狀態（位置、速度等）
        2. 記住上一次的動作（讓動作更平滑）
        3. 追蹤各種獎勵的累積值（用於訓練分析）
        
        這就像是機器人的「短期記憶」，讓它知道自己現在是什麼狀態。
        """
        # 關節位置和速度（機器人現在各個關節的狀態）
        self.joint_pos = self.robot.data.joint_pos.clone()  # clone() = 複製一份
        self.joint_vel = self.robot.data.joint_vel.clone()
        
        # =================================================================
        # 動作緩衝區（儲存 AI 輸出的控制指令）
        # =================================================================
        # actions 是 AI 神經網路輸出的動作，總共 12 個數值：
        # - 前 6 個: 控制 6 個主驅動關節的旋轉速度
        # - 後 6 個: 控制 6 個 ABAD 關節的位置
        self.actions = torch.zeros(self.num_envs, self.cfg.action_space, device=self.device)
        # last_actions = 上一次的動作（用來計算動作變化率，讓動作更平滑）
        self.last_actions = torch.zeros_like(self.actions)
        self._action_nan_count = torch.zeros(self.num_envs, device=self.device)
        
        # 主驅動關節上一次的速度（用來計算加速度，避免動作太劇烈）
        self.last_main_drive_vel = torch.zeros(self.num_envs, self.num_main_drive_joints, device=self.device)

        # ABAD rest pose: policy commands offsets around the configured init-state pose.
        abad_init_angles = []
        for joint_name in self.cfg.abad_joint_names:
            angle = self.cfg.robot_cfg.init_state.joint_pos.get(joint_name, 0.0)
            abad_init_angles.append(angle)
        self._abad_rest_pos = torch.tensor(abad_init_angles, device=self.device).unsqueeze(0)
        self._abad_min_offset_rad = float(
            getattr(self.cfg, "abad_min_offset_rad", math.radians(-12.0))
        )
        self._abad_max_offset_rad = float(
            getattr(self.cfg, "abad_max_offset_rad", math.radians(30.0))
        )
        if not self._abad_min_offset_rad < 0.0 < self._abad_max_offset_rad:
            raise ValueError("ABAD physical offsets must straddle the neutral pose")
        self._abad_pos_limit_rad = max(
            abs(self._abad_min_offset_rad), abs(self._abad_max_offset_rad)
        )
        self._abad_action_scale = self._abad_pos_limit_rad
        abad_scale = tuple(getattr(self.cfg, "sim2real_abad_target_scale", (1.0,) * self.num_abad_joints))
        abad_offset = tuple(
            getattr(self.cfg, "sim2real_abad_target_offset_rad", (0.0,) * self.num_abad_joints)
        )
        if len(abad_scale) != self.num_abad_joints or len(abad_offset) != self.num_abad_joints:
            raise ValueError("ABAD target mapping length must match abad_joint_names")
        self._sim2real_abad_target_scale = torch.tensor(
            abad_scale, device=self.device, dtype=self._abad_rest_pos.dtype
        ).unsqueeze(0).expand(self.num_envs, -1)
        self._sim2real_abad_target_offset = torch.tensor(
            abad_offset, device=self.device, dtype=self._abad_rest_pos.dtype
        ).unsqueeze(0).expand(self.num_envs, -1)
        if not torch.isfinite(self._sim2real_abad_target_scale).all() or torch.any(
            self._sim2real_abad_target_scale <= 0.0
        ):
            raise ValueError("ABAD target mapping scale must be positive and finite")
        if not torch.isfinite(self._sim2real_abad_target_offset).all():
            raise ValueError("ABAD target mapping offset must be finite")
        print(f"[ABAD休止角度] {[f'{a*180/3.14159:.1f}°' for a in abad_init_angles]}")
        print(
            f"[ABAD限制] {self._abad_min_offset_rad:.3f}.."
            f"+{self._abad_max_offset_rad:.3f} rad, piecewise action scale"
        )

        # Passive torsion-spring rest positions and effective physics parameters.
        damper_init_angles = []
        for joint_name in self.cfg.damper_joint_names:
            angle = self.cfg.robot_cfg.init_state.joint_pos.get(joint_name, 0.0)
            damper_init_angles.append(angle)
        self._damper_initial_pos = torch.tensor(damper_init_angles, device=self.device).unsqueeze(0)
        self._damper_rest_pos = self._damper_initial_pos.clone()
        self._spring_rest_pos = self._damper_rest_pos
        self._spring_backend = str(getattr(self.cfg, "spring_backend", "explicit"))
        actuator_gains(self._spring_backend, stiffness=1.0, damping=1.0)
        stiffness_values = tuple(
            getattr(
                self.cfg,
                "spring_stiffness_nm_per_rad",
                (float(getattr(self.cfg, "damper_stiffness", 200.0)),) * self.num_damper_joints,
            )
        )
        damping_values = tuple(
            getattr(
                self.cfg,
                "spring_damping_nm_s_per_rad",
                (float(getattr(self.cfg, "damper_damping", 0.0)),) * self.num_damper_joints,
            )
        )
        if len(stiffness_values) != self.num_damper_joints or len(damping_values) != self.num_damper_joints:
            raise ValueError("torsion-spring stiffness and damping must match damper_joint_names")
        self._spring_k = torch.tensor(stiffness_values, device=self.device).unsqueeze(0).expand(
            self.num_envs, -1
        ).clone()
        self._spring_d = torch.tensor(damping_values, device=self.device).unsqueeze(0).expand(
            self.num_envs, -1
        ).clone()
        if not torch.isfinite(self._spring_k).all() or torch.any(self._spring_k < 0.0):
            raise ValueError("torsion-spring stiffness must be finite and non-negative")
        if not torch.isfinite(self._spring_d).all() or torch.any(self._spring_d < 0.0):
            raise ValueError("torsion-spring damping must be finite and non-negative")
        self._spring_wrapped_pos = self.robot.data.joint_pos[
            :, self._damper_indices
        ].clone()
        self._spring_unwrapped_pos = self._spring_wrapped_pos.clone()
        self._spring_unwrap_velocity = self.robot.data.joint_vel[
            :, self._damper_indices
        ].clone()
        self._spring_unwrap_ambiguous = torch.zeros(
            self.num_envs,
            self.num_damper_joints,
            dtype=torch.bool,
            device=self.device,
        )
        self._spring_calibrated = bool(getattr(self.cfg, "spring_calibrated", False))
        self._configure_torsion_spring_backend()
        self._initialize_torsion_spring_accounting()
        print(f"[扭轉彈簧中性角度] {[f'{a*180/3.14159:.1f}°' for a in damper_init_angles]}")
        print(
            f"[扭轉彈簧] backend={self._spring_backend}, calibrated={self._spring_calibrated}, "
            f"k={stiffness_values}, c={damping_values}"
        )
        self._robot_mass = float(
            self.robot.root_physx_view.get_masses()[0].sum().item()
        )
        self._energy_per_distance_max = float(getattr(self.cfg, "energy_per_distance_max", 500.0))
        self._energy_distance_eps = float(getattr(self.cfg, "energy_distance_eps", 1e-4))
        self._energy_command_threshold = float(getattr(self.cfg, "energy_command_threshold", 0.05))
        self._main_drive_torque_estimate_damping = float(
            getattr(self.cfg, "main_drive_torque_estimate_damping", 50.0)
        )
        self._main_drive_torque_estimate_limit = float(
            getattr(self.cfg, "main_drive_torque_estimate_limit", 100.0)
        )
        self._abad_torque_estimate_stiffness = float(
            getattr(self.cfg, "abad_torque_estimate_stiffness", 40.0)
        )
        self._abad_torque_estimate_damping = float(
            getattr(self.cfg, "abad_torque_estimate_damping", 4.0)
        )
        self._abad_torque_estimate_limit = float(
            getattr(self.cfg, "abad_torque_estimate_limit", 8.0)
        )

        # =================================================================
        # 機身狀態緩衝區
        # =================================================================
        # base_lin_vel = 機身的線速度（移動速度），3 維向量 [vx, vy, vz]
        #   vx = 前後速度，vy = 左右速度，vz = 上下速度
        self.base_lin_vel = torch.zeros(self.num_envs, 3, device=self.device)
        
        # base_ang_vel = 機身的角速度（旋轉速度），3 維向量 [wx, wy, wz]
        #   wx = 繞 X 軸旋轉（側滾），wy = 繞 Y 軸旋轉（俯仰），wz = 繞 Z 軸旋轉（偏航）
        self.base_ang_vel = torch.zeros(self.num_envs, 3, device=self.device)
        
        # projected_gravity = 投影重力方向
        # 用來判斷機器人有沒有傾斜（如果傾斜，重力方向就不是正下方）
        self.projected_gravity = torch.zeros(self.num_envs, 3, device=self.device)

        # 計算初始狀態下的參考重力方向（用來比較現在傾斜了多少）
        init_rot = self.cfg.robot_cfg.init_state.rot
        init_quat = torch.tensor(
            [init_rot[0], init_rot[1], init_rot[2], init_rot[3]],
            device=self.device
        ).unsqueeze(0).expand(self.num_envs, 4)
        gravity_vec = torch.tensor([0.0, 0.0, -1.0], device=self.device).expand(self.num_envs, 3)
        self.reference_projected_gravity = quat_apply_inverse(init_quat, gravity_vec)
        # 快取世界座標重力方向，避免 _update_state 每步重新配置張量
        self._gravity_vec_w = gravity_vec

        # =================================================================
        # 獎勵追蹤緩衝區（用於訓練監控和分析）
        # =================================================================
        # TensorBoard 是一個視覺化工具，可以畫出訓練過程中各種數值的變化曲線
        # 這裡追蹤各種獎勵和診斷數據，方便我們了解機器人學得怎麼樣
        # 
        # 命名規則：
        # - rew_xxx = 獎勵項目（正值是獎勵，負值是懲罰）
        # - diag_xxx = 診斷數據（不是獎勵，只是用來觀察的）
        self.episode_sums = {
            # 核心獎勵
            "rew_alive": torch.zeros(self.num_envs, device=self.device),
            "rew_forward_vel": torch.zeros(self.num_envs, device=self.device),
            "rew_vel_tracking": torch.zeros(self.num_envs, device=self.device),
            # 簡化獎勵彙總（確保 TensorBoard 從第一個 episode 就能看到）
            "rew_forward": torch.zeros(self.num_envs, device=self.device),
            "rew_tracking": torch.zeros(self.num_envs, device=self.device),
            "rew_mode": torch.zeros(self.num_envs, device=self.device),
            "rew_forward_gait": torch.zeros(self.num_envs, device=self.device),
            "rew_axis_suppression": torch.zeros(self.num_envs, device=self.device),
            "rew_height": torch.zeros(self.num_envs, device=self.device),
            "rew_stall": torch.zeros(self.num_envs, device=self.device),
            "rew_smooth": torch.zeros(self.num_envs, device=self.device),
            "rew_fall": torch.zeros(self.num_envs, device=self.device),
            # 步態獎勵 - RHex 非對稱 Duty Cycle
            "rew_gait_sync": torch.zeros(self.num_envs, device=self.device),
            "rew_tripod_sync": torch.zeros(self.num_envs, device=self.device),
            "rew_tripod_support": torch.zeros(self.num_envs, device=self.device),      # 連續支撐
            "rew_airborne_penalty": torch.zeros(self.num_envs, device=self.device),    # 騰空懲罰
            "rew_double_support": torch.zeros(self.num_envs, device=self.device),      # 雙支撐獎勵
            "rew_velocity_match": torch.zeros(self.num_envs, device=self.device),      # 速度匹配
            "rew_alternation": torch.zeros(self.num_envs, device=self.device),         # 交替步態
            "rew_frequency": torch.zeros(self.num_envs, device=self.device),           # 頻率一致
            # 舊版步態獎勵（保留向後相容）
            "rew_rotation_dir": torch.zeros(self.num_envs, device=self.device),
            "rew_correct_dir": torch.zeros(self.num_envs, device=self.device),
            "rew_all_legs": torch.zeros(self.num_envs, device=self.device),
            "rew_mean_vel": torch.zeros(self.num_envs, device=self.device),
            "rew_min_vel": torch.zeros(self.num_envs, device=self.device),
            "rew_continuous_support": torch.zeros(self.num_envs, device=self.device),
            "rew_smooth_rotation": torch.zeros(self.num_envs, device=self.device),
            # 穩定性懲罰
            "rew_orientation": torch.zeros(self.num_envs, device=self.device),
            "rew_base_height": torch.zeros(self.num_envs, device=self.device),
            "rew_lin_vel_z": torch.zeros(self.num_envs, device=self.device),
            "rew_ang_vel_xy": torch.zeros(self.num_envs, device=self.device),
            # ABAD 獎勵
            "rew_abad_action": torch.zeros(self.num_envs, device=self.device),
            "rew_abad_stability": torch.zeros(self.num_envs, device=self.device),
            # ★★★ 新增：側移專用獎勵 ★★★
            "rew_abad_alternation": torch.zeros(self.num_envs, device=self.device),    # ABAD 交替
            "rew_abad_amplitude": torch.zeros(self.num_envs, device=self.device),      # ABAD 幅度
            "rew_abad_jitter": torch.zeros(self.num_envs, device=self.device),         # ABAD 抖動懲罰
            "rew_sync_jitter": torch.zeros(self.num_envs, device=self.device),         # 全身抖動懲罰
            "rew_abad_action_rate": torch.zeros(self.num_envs, device=self.device),    # ABAD 變化率懲罰
            "rew_lateral_alternating_stance": torch.zeros(self.num_envs, device=self.device),  # 側移交替著地
            # ★★★ 新增：時間基準步態獎勵 ★★★
            "rew_gait_phase": torch.zeros(self.num_envs, device=self.device),          # 步態相位正確性
            "rew_abad_smooth": torch.zeros(self.num_envs, device=self.device),         # ABAD 平滑獎勵
            "rew_both_stance_penalty": torch.zeros(self.num_envs, device=self.device), # 雙側著地懲罰
            "rew_lateral_direction": torch.zeros(self.num_envs, device=self.device),   # 側移方向一致性
            # ★★★ 新增：直走專用獎勵 ★★★
            "rew_high_stance": torch.zeros(self.num_envs, device=self.device),         # 高站姿獎勵
            "rew_abad_zero_forward": torch.zeros(self.num_envs, device=self.device),   # 直走 ABAD 歸零
            "rew_abad_diagonal": torch.zeros(self.num_envs, device=self.device),       # 斜向 ABAD 使用
            # Forward gait prior（只在 FWD mode 生效）
            "rew_forward_prior_coherence": torch.zeros(self.num_envs, device=self.device),
            "rew_forward_prior_antiphase": torch.zeros(self.num_envs, device=self.device),
            "rew_forward_prior_duty": torch.zeros(self.num_envs, device=self.device),
            "rew_forward_prior_vel_ratio": torch.zeros(self.num_envs, device=self.device),
            "rew_forward_prior_overlap": torch.zeros(self.num_envs, device=self.device),
            # ★★★ 新增：側移專用獎勵 ★★★
            "rew_lateral_drive_lock": torch.zeros(self.num_envs, device=self.device),  # 側移主驅動鎖定
            "rew_lateral_low_freq": torch.zeros(self.num_envs, device=self.device),    # 側移低頻獎勵
            "rew_lateral_correct_dir": torch.zeros(self.num_envs, device=self.device), # 側移正確方向
            # ★★★ 新增：旋轉專用獎勵 ★★★
            "rew_rotation_slow_penalty": torch.zeros(self.num_envs, device=self.device),  # 旋轉太慢懲罰
            "rew_rotation_abad_assist": torch.zeros(self.num_envs, device=self.device),   # 旋轉 ABAD 輔助
            "rew_rotation_correct": torch.zeros(self.num_envs, device=self.device),       # 旋轉方向正確
            "rew_yaw_track": torch.zeros(self.num_envs, device=self.device),              # 旋轉追蹤專項
            "rew_yaw_stability": torch.zeros(self.num_envs, device=self.device),          # 旋轉穩定專項
            "rew_yaw_cheat": torch.zeros(self.num_envs, device=self.device),              # 旋轉作弊懲罰
            "rew_lateral_soft_lock": torch.zeros(self.num_envs, device=self.device),      # 側移主驅動軟鎖
            "rew_lateral_speed_deficit": torch.zeros(self.num_envs, device=self.device),  # 側移速度不足懲罰
            "rew_lateral_speed_bonus": torch.zeros(self.num_envs, device=self.device),    # 側移速度主動性獎勵
            "rew_diag_sign": torch.zeros(self.num_envs, device=self.device),              # 斜向符號一致性
            "rew_diag_speed": torch.zeros(self.num_envs, device=self.device),             # 斜向速度協同
            "rew_yaw_spin": torch.zeros(self.num_envs, device=self.device),               # 旋轉速度比例獎勵
            # ★★★ 新增：移動獎勵（防消極）★★★
            "rew_leg_moving": torch.zeros(self.num_envs, device=self.device),            # 腿轉動獎勵
            "rew_direction_bonus": torch.zeros(self.num_envs, device=self.device),       # 方向正確額外獎勵
            # 平滑性
            "rew_action_rate": torch.zeros(self.num_envs, device=self.device),
            # 診斷指標 (非獎勵)
            "diag_forward_vel": torch.zeros(self.num_envs, device=self.device),
            "diag_lateral_vel": torch.zeros(self.num_envs, device=self.device),
            "diag_cmd_vx": torch.zeros(self.num_envs, device=self.device),
            "diag_cmd_vy": torch.zeros(self.num_envs, device=self.device),
            "diag_vel_error": torch.zeros(self.num_envs, device=self.device),
            "diag_base_height": torch.zeros(self.num_envs, device=self.device),
            "diag_tilt": torch.zeros(self.num_envs, device=self.device),
            "diag_drive_vel_mean": torch.zeros(self.num_envs, device=self.device),
            "diag_main_drive_target_vel_mean": torch.zeros(self.num_envs, device=self.device),
            "diag_main_drive_vel_mean": torch.zeros(self.num_envs, device=self.device),
            "diag_main_drive_vel_error": torch.zeros(self.num_envs, device=self.device),
            "diag_rotating_legs": torch.zeros(self.num_envs, device=self.device),
            "diag_min_leg_vel": torch.zeros(self.num_envs, device=self.device),
            "diag_abad_magnitude": torch.zeros(self.num_envs, device=self.device),
            "diag_abad_target_max_abs": torch.zeros(self.num_envs, device=self.device),
            "diag_abad_pos_max_abs": torch.zeros(self.num_envs, device=self.device),
            "diag_abad_pos_limit_violation": torch.zeros(self.num_envs, device=self.device),
            "diag_abad_forward_lock_error": torch.zeros(self.num_envs, device=self.device),
            # 旋轉追蹤診斷
            "diag_cmd_wz": torch.zeros(self.num_envs, device=self.device),
            "diag_actual_wz": torch.zeros(self.num_envs, device=self.device),
            "diag_wz_error": torch.zeros(self.num_envs, device=self.device),
            # 腿速度診斷
            "diag_target_leg_vel": torch.zeros(self.num_envs, device=self.device),
            "diag_leg_vel_error": torch.zeros(self.num_envs, device=self.device),
            # ★★★ 新增：RHex 步態診斷 ★★★
            "diag_stance_count_a": torch.zeros(self.num_envs, device=self.device),    # A組著地腿數
            "diag_stance_count_b": torch.zeros(self.num_envs, device=self.device),    # B組著地腿數
            "diag_phase_diff": torch.zeros(self.num_envs, device=self.device),        # 相位差
            "diag_mean_velocity": torch.zeros(self.num_envs, device=self.device),     # 平均腿速
            "diag_stance_velocity": torch.zeros(self.num_envs, device=self.device),   # 著地組速度
            "diag_swing_velocity": torch.zeros(self.num_envs, device=self.device),    # 擺動組速度
            "diag_airborne_count": torch.zeros(self.num_envs, device=self.device),    # 騰空次數
            "diag_lateral_lift_count": torch.zeros(self.num_envs, device=self.device),  # 側移抬腿數
            "diag_forward_duty_ema": torch.zeros(self.num_envs, device=self.device),
            "diag_forward_vel_ratio_proxy": torch.zeros(self.num_envs, device=self.device),
            "diag_forward_transition_weight": torch.zeros(self.num_envs, device=self.device),
            # 模式與 gating 診斷（TensorBoard）
            "diag_mode_id": torch.zeros(self.num_envs, device=self.device),
            "diag_contact_count": torch.zeros(self.num_envs, device=self.device),
            "diag_pose_error": torch.zeros(self.num_envs, device=self.device),
            "diag_lateral_fsm_state": torch.zeros(self.num_envs, device=self.device),
            "diag_lateral_time_in_state": torch.zeros(self.num_envs, device=self.device),
            "diag_masked_action_norm_main": torch.zeros(self.num_envs, device=self.device),
            "diag_masked_action_norm_abad": torch.zeros(self.num_envs, device=self.device),
            "diag_roll_rms": torch.zeros(self.num_envs, device=self.device),
            "diag_pitch_rms": torch.zeros(self.num_envs, device=self.device),
            "diag_yaw_slip_proxy": torch.zeros(self.num_envs, device=self.device),
            "diag_curriculum_stage": torch.zeros(self.num_envs, device=self.device),
            "diag_dr_mass_scale": torch.zeros(self.num_envs, device=self.device),
            "diag_dr_friction_scale": torch.zeros(self.num_envs, device=self.device),
            "diag_dr_main_strength": torch.zeros(self.num_envs, device=self.device),
            "diag_dr_abad_strength": torch.zeros(self.num_envs, device=self.device),
            "diag_fault_active": torch.zeros(self.num_envs, device=self.device),
            "diag_fault_strength": torch.zeros(self.num_envs, device=self.device),
            "diag_obs_latency_steps": torch.zeros(self.num_envs, device=self.device),
            "diag_push_events": torch.zeros(self.num_envs, device=self.device),
            "diag_terrain_level": torch.zeros(self.num_envs, device=self.device),
            "diag_action_warmup": torch.zeros(self.num_envs, device=self.device),
            "diag_action_nan_count": torch.zeros(self.num_envs, device=self.device),
            # 簡化獎勵診斷彙總
            "diag_leg_speed": torch.zeros(self.num_envs, device=self.device),
            "diag_stance_count": torch.zeros(self.num_envs, device=self.device),
            # Single active energy reward and its diagnostics.
            "rew_energy_per_distance": torch.zeros(self.num_envs, device=self.device),
            "diag_energy_cost": torch.zeros(self.num_envs, device=self.device),
            "diag_progress_distance": torch.zeros(self.num_envs, device=self.device),
            "diag_energy_per_distance": torch.zeros(self.num_envs, device=self.device),
            "diag_damper_pos_error": torch.zeros(self.num_envs, device=self.device),
            "diag_damper_vel_rms": torch.zeros(self.num_envs, device=self.device),
            "diag_damper_pos_mean": torch.zeros(self.num_envs, device=self.device),
            "diag_spring_deflection_mean": torch.zeros(self.num_envs, device=self.device),
            "diag_spring_torque_rms": torch.zeros(self.num_envs, device=self.device),
            "diag_spring_energy": torch.zeros(self.num_envs, device=self.device),
            "diag_spring_power": torch.zeros(self.num_envs, device=self.device),
            "diag_spring_passivity_residual": torch.zeros(self.num_envs, device=self.device),
            "diag_spring_unwrap_ambiguous": torch.zeros(self.num_envs, device=self.device),
        }

        # 初始化目標速度緩衝
        self._target_drive_vel = torch.zeros(self.num_envs, self.num_main_drive_joints, device=self.device)
        self._target_abad_pos = self._abad_rest_pos.expand(self.num_envs, -1).clone()
        self._requested_target_drive_vel = self._target_drive_vel.clone()
        self._requested_target_abad_pos = self._target_abad_pos.clone()
        self._sim2real_command_delay_steps = int(
            getattr(self.cfg, "sim2real_command_delay_steps", 0)
        )
        if self._sim2real_command_delay_steps < 0:
            raise ValueError("sim2real_command_delay_steps must be non-negative")
        if self._sim2real_command_delay_steps:
            self._drive_command_delay_history = torch.zeros(
                self.num_envs,
                self._sim2real_command_delay_steps,
                self.num_main_drive_joints,
                device=self.device,
            )
            self._abad_command_delay_history = self._abad_rest_pos.unsqueeze(1).expand(
                self.num_envs,
                self._sim2real_command_delay_steps,
                self.num_abad_joints,
            ).clone()
        else:
            self._drive_command_delay_history = None
            self._abad_command_delay_history = None
        self._command_delay_cursor = 0
        self.robot.set_joint_position_target(self._target_abad_pos, joint_ids=self._abad_indices)
        self._reset_torsion_spring_backend()
        self._base_velocity = torch.zeros(self.num_envs, self.num_main_drive_joints, device=self.device)  # 基礎速度（未經AI調節）
        
        # 模式與 gating 狀態緩衝
        self._mode_id = torch.full((self.num_envs,), 4, dtype=torch.long, device=self.device)  # 0:FWD 1:LAT 2:DIAG 3:YAW 4:OTHER
        self._mode_fwd = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._mode_lat = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._mode_diag = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._mode_yaw = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        
        # 側移模式 state machine
        self._is_lateral_mode = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._is_lateral_preparing = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._lateral_ready = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._lateral_gait_phase = torch.zeros(self.num_envs, device=self.device)
        self._lateral_gait_freq = getattr(self.cfg, 'lateral_gait_frequency', 0.5)
        self._lateral_fsm_state = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)  # 0:NORMAL 1:GO_TO_STAND 2:LATERAL_STEP
        self._lateral_state_time = torch.zeros(self.num_envs, device=self.device)
        self._lateral_timeout_cooldown = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self._contact_count = torch.zeros(self.num_envs, device=self.device)
        self._stand_pose_error = torch.zeros(self.num_envs, device=self.device)
        self._masked_action_norm_main = torch.zeros(self.num_envs, device=self.device)
        self._masked_action_norm_abad = torch.zeros(self.num_envs, device=self.device)
        self._roll_rms = torch.zeros(self.num_envs, device=self.device)
        self._pitch_rms = torch.zeros(self.num_envs, device=self.device)
        self._yaw_slip_proxy = torch.zeros(self.num_envs, device=self.device)
        self._current_leg_in_stance = torch.zeros(
            self.num_envs, self.num_main_drive_joints, dtype=torch.bool, device=self.device
        )
        # 終止條件狀態（避免 reset 後沿用上一回合的 body contact 狀態）
        self._body_contact = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._body_tilt = torch.zeros(self.num_envs, device=self.device)
        # Forward gait prior 的狀態估計（duty/contact/transition）
        self._forward_stance_frac_ema = torch.full(
            (self.num_envs,),
            float(getattr(self.cfg, "forward_duty_target", self.cfg.stance_duty_cycle)),
            device=self.device,
        )
        self._forward_vel_ratio_proxy = torch.zeros(self.num_envs, device=self.device)
        self._forward_transition_weight = torch.zeros(self.num_envs, device=self.device)
        self._action_warmup_scale = torch.ones(self.num_envs, device=self.device)
        # 每個 control step 只計算一次 action targets（見 _apply_action）
        self._action_targets_computed = False

        # 站姿高度參考（給 simplified reward 使用）
        init_height = 0.30
        try:
            init_height = float(self.cfg.robot_cfg.init_state.pos[2])
        except Exception:
            init_height = float(getattr(self.cfg, "target_base_height", 0.30))
        self._reward_target_base_height = float(getattr(self.cfg, "reward_target_base_height", init_height))
        
        # 側移前回站姿：主驅動目標角（右側 +45°，左側 -45°）
        main_init_angles = [
            self.cfg.robot_cfg.init_state.joint_pos.get(joint_name, 0.0)
            for joint_name in self.cfg.main_drive_joint_names
        ]
        self._main_drive_initial_pos = torch.tensor(main_init_angles, device=self.device).unsqueeze(0)

        # Curriculum + domain randomization 狀態
        self._global_step_count = 0
        self._curriculum_stage = int(getattr(self.cfg, "stage", 5))
        self._last_curriculum_stage = self._curriculum_stage
        self._dr_stage_id = torch.full((self.num_envs,), float(self._curriculum_stage), device=self.device)
        self._dr_stage_scale = torch.ones(self.num_envs, device=self.device)
        self._mass_scale = torch.ones(self.num_envs, device=self.device)
        self._friction_scale = torch.ones(self.num_envs, device=self.device)
        self._main_strength_scale = torch.ones(self.num_envs, device=self.device)
        self._abad_strength_scale = torch.ones(self.num_envs, device=self.device)
        self._main_strength_scale_per_leg = torch.ones(
            self.num_envs, self.num_main_drive_joints, device=self.device
        )
        self._abad_strength_scale_per_leg = torch.ones(self.num_envs, self.num_abad_joints, device=self.device)
        self._fault_mask = torch.zeros(
            self.num_envs, self.num_main_drive_joints, dtype=torch.bool, device=self.device
        )
        self._fault_strength_scale = torch.ones(self.num_envs, self.num_main_drive_joints, device=self.device)
        self._obs_noise_scale = torch.ones(self.num_envs, device=self.device)
        self._terrain_level = torch.zeros(self.num_envs, device=self.device)

        latency_cfg = getattr(self.cfg, "dr_obs_latency_steps_range", [0, 0])
        self._obs_latency_steps = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        max_latency = int(max(latency_cfg))
        obs_history_len = max(1, max_latency + 1)
        self._obs_history = torch.zeros(
            self.num_envs, obs_history_len, self.cfg.observation_space, device=self.device
        )
        self._policy_history_length = max(2, int(getattr(self.cfg, "policy_history_length", 5)))
        self._policy_obs_history = torch.zeros(
            self.num_envs, self._policy_history_length, self.cfg.observation_space, device=self.device
        )

        self._last_push_step = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self._push_events = torch.zeros(self.num_envs, device=self.device)
        self._push_events_step = torch.zeros(self.num_envs, device=self.device)

        # 預設關閉物理層 material DR，避免在不相容的 PhysX device 組態下刷錯誤。
        self._physical_dr_enabled = bool(getattr(self.cfg, "dr_try_physical_material_randomization", False))
        self._physical_dr_warned = False
        self._mass_physical_randomized = False
        self._friction_physical_randomized = False
        self._default_body_masses = None
        self._default_body_inertias = None
        self._default_material_properties = None

    def _setup_commands(self):
        """
        【設置速度命令系統】
        
        這個系統負責「告訴機器人要往哪裡走」。
        
        訓練過程中，系統會隨機給機器人不同的移動命令：
        - 「往前走」
        - 「往左走」
        - 「原地轉圈」
        - 等等...
        
        機器人必須學會「聽命令」，這樣訓練完成後，
        我們才能用命令控制機器人去任何地方！
        """
        # 速度命令向量 [vx, vy, wz]：
        # - vx = 前後速度（正值向前，負值向後）
        # - vy = 左右速度（正值向左，負值向右）
        # - wz = 旋轉速度（正值逆時針，負值順時針）
        self.commands = torch.zeros(self.num_envs, 3, device=self.device)
        
        # 命令切換計時器
        self.command_time_left = torch.zeros(self.num_envs, device=self.device)
        
        # 離散方向（10個方向：8個移動方向 + 2個原地旋轉）
        if hasattr(self.cfg, 'discrete_directions') and self.cfg.use_discrete_directions:
            self.discrete_directions = torch.tensor(
                self.cfg.discrete_directions, device=self.device, dtype=torch.float32
            )
            self.num_directions = self.discrete_directions.shape[0]
            
            # 檢查方向格式（是否包含 wz）
            if self.discrete_directions.shape[1] == 2:
                # 舊格式 [vx, vy]，添加 wz=0
                zeros = torch.zeros(self.num_directions, 1, device=self.device)
                self.discrete_directions = torch.cat([self.discrete_directions, zeros], dim=1)
            
            print(f"[命令系統] 使用離散方向模式，共 {self.num_directions} 個方向")
            if hasattr(self.cfg, 'direction_names'):
                print(f"   方向: {', '.join(self.cfg.direction_names)}")
        else:
            self.discrete_directions = None
            self.num_directions = 0
            print(f"[命令系統] 使用連續速度範圍")
        
        # 當前方向索引（用於追蹤）
        self.current_direction_idx = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        
        # ★★★ 外部控制標誌 ★★★
        # 當設為 True 時，禁用自動命令重採樣，讓外部（如鍵盤）控制
        self.external_control = False
        
        # 初始化命令
        self._resample_commands(torch.arange(self.num_envs, device=self.device))

    def _resample_commands(self, env_ids: torch.Tensor):
        """
        【重新採樣速度命令】
        
        功能：隨機給指定的環境一個新的移動命令
        
        參數：
            env_ids: 需要更換命令的環境編號列表
            （訓練時會同時跑很多個環境，每個環境有自己的編號）
        
        這就像教練隨機喊口令：「往前跑！」「往左移！」「原地轉！」
        機器人必須學會正確執行每個口令。
        """
        if len(env_ids) == 0:
            return

        # 重置計時器
        self.command_time_left[env_ids] = self.cfg.command_resample_time

        stage = self._update_curriculum_stage()

        # Stage 1: Forward-only
        if stage == 1:
            if getattr(self.cfg, "stage1_use_discrete_directions", False):
                self._sample_commands_from_table(env_ids, getattr(self.cfg, "stage1_discrete_directions", [[0.4, 0.0, 0.0]]))
            else:
                vx_min, vx_max = getattr(self.cfg, "stage1_forward_vx_range", self.cfg.lin_vel_x_range)
                vx_min = max(vx_min, 0.0)
                vx_max = max(vx_max, vx_min + 1e-3)
                self.commands[env_ids, 0] = sample_uniform(vx_min, vx_max, (len(env_ids),), self.device)
                self.commands[env_ids, 1] = 0.0
                self.commands[env_ids, 2] = 0.0

        # Stage 2: Lateral-only
        elif stage == 2:
            if getattr(self.cfg, "stage2_use_discrete_directions", False):
                self._sample_commands_from_table(env_ids, getattr(self.cfg, "stage2_discrete_directions", [[0.0, 0.3, 0.0], [0.0, -0.3, 0.0]]))
            else:
                vy_min, vy_max = getattr(self.cfg, "stage2_lateral_vy_abs_range", [0.2, 0.4])
                vy_min = max(vy_min, 1e-3)
                vy_max = max(vy_max, vy_min + 1e-3)
                vy_abs = sample_uniform(vy_min, vy_max, (len(env_ids),), self.device)
                signs = torch.where(torch.rand(len(env_ids), device=self.device) > 0.5, 1.0, -1.0)
                self.commands[env_ids, 0] = 0.0
                self.commands[env_ids, 1] = vy_abs * signs
                self.commands[env_ids, 2] = 0.0

        # Stage 3: Diagonal-only
        elif stage == 3:
            if getattr(self.cfg, "stage3_use_discrete_directions", True):
                self._sample_commands_from_table(
                    env_ids,
                    getattr(self.cfg, "stage3_discrete_directions", [[0.28, 0.24, 0.0], [0.28, -0.24, 0.0]]),
                )
            else:
                vx_min, vx_max = getattr(self.cfg, "stage3_diag_vx_range", [0.22, 0.40])
                vy_min, vy_max = getattr(self.cfg, "stage3_diag_vy_abs_range", [0.18, 0.30])
                vx_min = max(float(vx_min), 1e-3)
                vx_max = max(float(vx_max), vx_min + 1e-3)
                vy_min = max(float(vy_min), 1e-3)
                vy_max = max(float(vy_max), vy_min + 1e-3)
                vx = sample_uniform(vx_min, vx_max, (len(env_ids),), self.device)
                vy_abs = sample_uniform(vy_min, vy_max, (len(env_ids),), self.device)
                signs = torch.where(torch.rand(len(env_ids), device=self.device) > 0.5, 1.0, -1.0)
                self.commands[env_ids, 0] = vx
                self.commands[env_ids, 1] = vy_abs * signs
                self.commands[env_ids, 2] = 0.0

        # Stage 4: Yaw-only
        elif stage == 4:
            if getattr(self.cfg, "stage4_use_discrete_directions", True):
                self._sample_commands_from_table(
                    env_ids,
                    getattr(self.cfg, "stage4_discrete_directions", [[0.0, 0.0, 0.8], [0.0, 0.0, -0.8]]),
                )
            else:
                wz_min, wz_max = getattr(self.cfg, "stage4_yaw_wz_abs_range", [0.35, 0.95])
                wz_min = max(float(wz_min), 1e-3)
                wz_max = max(float(wz_max), wz_min + 1e-3)
                wz_abs = sample_uniform(wz_min, wz_max, (len(env_ids),), self.device)
                signs = torch.where(torch.rand(len(env_ids), device=self.device) > 0.5, 1.0, -1.0)
                self.commands[env_ids, 0] = 0.0
                self.commands[env_ids, 1] = 0.0
                self.commands[env_ids, 2] = wz_abs * signs

        # Stage 5: Mixed skills (FWD/LAT/DIAG/YAW)
        else:
            use_discrete = getattr(
                self.cfg,
                "stage5_use_discrete_directions",
                getattr(self.cfg, "stage3_use_discrete_directions", True),
            )
            if use_discrete:
                default_dirs = getattr(self.cfg, "discrete_directions", [[0.4, 0.0, 0.0]])
                self._sample_commands_from_table(
                    env_ids,
                    getattr(
                        self.cfg,
                        "stage5_discrete_directions",
                        getattr(self.cfg, "stage3_discrete_directions", default_dirs),
                    ),
                )
            elif self.discrete_directions is not None and self.cfg.use_discrete_directions:
                dir_indices = torch.randint(0, self.num_directions, (len(env_ids),), device=self.device)
                self.current_direction_idx[env_ids] = dir_indices
                self.commands[env_ids, 0] = self.discrete_directions[dir_indices, 0]
                self.commands[env_ids, 1] = self.discrete_directions[dir_indices, 1]
                self.commands[env_ids, 2] = self.discrete_directions[dir_indices, 2]
            else:
                self._sample_stage5_continuous(env_ids)

    def _update_commands(self):
        """更新命令
        """
        # 步數計數與外部控制無關（curriculum/push 排程依賴它，play/eval 也要前進）
        self._global_step_count += 1

        # 外部控制時跳過自動命令重採樣
        if self.external_control:
            return

        stage = self._update_curriculum_stage()
        if stage != self._last_curriculum_stage:
            self._last_curriculum_stage = stage
            self._apply_terrain_curriculum_if_available(stage)

        if not getattr(self.cfg, "command_resample_on_timer", False):
            return

        self.command_time_left -= self.step_dt
        resample_mask = self.command_time_left <= 0.0
        if torch.any(resample_mask):
            env_ids = torch.nonzero(resample_mask, as_tuple=False).squeeze(-1)
            self._resample_commands(env_ids)

    def _update_curriculum_stage(self) -> int:
        """解析當前 curriculum stage（可固定 stage，或按步數自動遞進）。"""
        if not getattr(self.cfg, "curriculum_enable", True):
            self._curriculum_stage = 5
            return self._curriculum_stage

        if getattr(self.cfg, "curriculum_auto_progress", False):
            stage1_steps = int(getattr(self.cfg, "curriculum_stage1_steps", 400_000))
            stage2_steps = int(getattr(self.cfg, "curriculum_stage2_steps", 1_000_000))
            stage3_steps = int(getattr(self.cfg, "curriculum_stage3_steps", 1_600_000))
            stage4_steps = int(getattr(self.cfg, "curriculum_stage4_steps", 2_200_000))
            if self._global_step_count < stage1_steps:
                stage = 1
            elif self._global_step_count < stage2_steps:
                stage = 2
            elif self._global_step_count < stage3_steps:
                stage = 3
            elif self._global_step_count < stage4_steps:
                stage = 4
            else:
                stage = 5
        else:
            stage = int(getattr(self.cfg, "stage", 5))

        self._curriculum_stage = int(max(1, min(5, stage)))
        return self._curriculum_stage

    def _get_stage_scale(self, stage: int | None = None) -> float:
        if stage is None:
            stage = self._curriculum_stage
        scales = getattr(self.cfg, "curriculum_stage_scales", [0.20, 0.35, 0.55, 0.80, 1.0])
        idx = max(0, min(len(scales) - 1, int(stage) - 1))
        return float(scales[idx])

    def _get_stage_value(self, attr_name: str, default_value):
        """讀取 stage 專屬配置（可用 list/tuple 指定 1..5 各 stage）。"""
        stage = int(max(1, min(5, self._curriculum_stage)))
        value = getattr(self.cfg, attr_name, default_value)
        if isinstance(value, (list, tuple)):
            if len(value) == 0:
                return default_value
            idx = min(stage - 1, len(value) - 1)
            value = value[idx]
        if isinstance(default_value, bool):
            return bool(value)
        if isinstance(default_value, int) and not isinstance(default_value, bool):
            try:
                return int(value)
            except Exception:
                return default_value
        if isinstance(default_value, float):
            try:
                return float(value)
            except Exception:
                return default_value
        return value

    def _sample_commands_from_table(self, env_ids: torch.Tensor, directions: Sequence[Sequence[float]]) -> None:
        table = torch.tensor(directions, device=self.device, dtype=torch.float32)
        if table.numel() == 0:
            return
        if table.shape[1] == 2:
            zeros = torch.zeros(table.shape[0], 1, device=self.device, dtype=torch.float32)
            table = torch.cat([table, zeros], dim=1)
        pick = torch.randint(0, table.shape[0], (len(env_ids),), device=self.device)
        self.current_direction_idx[env_ids] = pick
        self.commands[env_ids, :] = table[pick]

    def _sample_stage5_continuous(self, env_ids: torch.Tensor) -> None:
        """Stage5 的連續命令採樣，保證含 FWD/LAT/DIAG/YAW。"""
        probs = torch.tensor(
            getattr(
                self.cfg,
                "stage5_mode_probabilities",
                getattr(self.cfg, "stage3_mode_probabilities", [0.30, 0.25, 0.20, 0.25]),
            ),
            device=self.device,
            dtype=torch.float32,
        )
        probs = probs / torch.clamp(probs.sum(), min=1e-6)
        modes = torch.multinomial(probs, len(env_ids), replacement=True)

        self.commands[env_ids, :] = 0.0

        fwd_ids = env_ids[modes == 0]
        lat_ids = env_ids[modes == 1]
        diag_ids = env_ids[modes == 2]
        yaw_ids = env_ids[modes == 3]

        if len(fwd_ids) > 0:
            vx_min, vx_max = getattr(self.cfg, "stage5_forward_vx_range", [0.22, 0.45])
            vx_min = max(float(vx_min), 0.05)
            vx_max = max(float(vx_max), vx_min + 1e-3)
            self.commands[fwd_ids, 0] = sample_uniform(vx_min, vx_max, (len(fwd_ids),), self.device)

        if len(lat_ids) > 0:
            vy_abs_min, vy_abs_max = getattr(self.cfg, "stage5_lateral_vy_abs_range", [0.18, 0.38])
            vy_abs_min = max(float(vy_abs_min), 0.08)
            vy_abs_max = max(float(vy_abs_max), vy_abs_min + 1e-3)
            vy = sample_uniform(vy_abs_min, vy_abs_max, (len(lat_ids),), self.device)
            sign = torch.where(torch.rand(len(lat_ids), device=self.device) > 0.5, 1.0, -1.0)
            self.commands[lat_ids, 1] = vy * sign

        if len(diag_ids) > 0:
            diag_vx_min, diag_vx_max = getattr(self.cfg, "stage5_diag_vx_range", [0.22, 0.42])
            diag_vy_min, diag_vy_max = getattr(self.cfg, "stage5_diag_vy_abs_range", [0.16, 0.30])
            diag_vx_min = max(float(diag_vx_min), 0.05)
            diag_vx_max = max(float(diag_vx_max), diag_vx_min + 1e-3)
            diag_vy_min = max(float(diag_vy_min), 0.08)
            diag_vy_max = max(float(diag_vy_max), diag_vy_min + 1e-3)
            vx = sample_uniform(diag_vx_min, diag_vx_max, (len(diag_ids),), self.device)
            vy = sample_uniform(diag_vy_min, diag_vy_max, (len(diag_ids),), self.device)
            sign = torch.where(torch.rand(len(diag_ids), device=self.device) > 0.5, 1.0, -1.0)
            self.commands[diag_ids, 0] = vx
            self.commands[diag_ids, 1] = vy * sign

        if len(yaw_ids) > 0:
            wz_abs_min, wz_abs_max = getattr(self.cfg, "stage5_yaw_wz_abs_range", [0.35, 0.75])
            wz_abs_min = max(float(wz_abs_min), 0.15)
            wz_abs_max = max(float(wz_abs_max), wz_abs_min + 1e-3)
            wz = sample_uniform(wz_abs_min, wz_abs_max, (len(yaw_ids),), self.device)
            sign = torch.where(torch.rand(len(yaw_ids), device=self.device) > 0.5, 1.0, -1.0)
            self.commands[yaw_ids, 2] = wz * sign

    def _sample_domain_randomization(self, env_ids: torch.Tensor) -> None:
        """每次 reset 後重採樣 DR 參數。"""
        if len(env_ids) == 0:
            return

        stage = self._update_curriculum_stage()
        stage_scale = self._get_stage_scale(stage)
        self._dr_stage_id[env_ids] = float(stage)
        self._dr_stage_scale[env_ids] = stage_scale

        if not getattr(self.cfg, "domain_randomization_enable", True):
            self._mass_scale[env_ids] = 1.0
            self._friction_scale[env_ids] = 1.0
            self._main_strength_scale[env_ids] = 1.0
            self._abad_strength_scale[env_ids] = 1.0
            self._main_strength_scale_per_leg[env_ids] = 1.0
            self._abad_strength_scale_per_leg[env_ids] = 1.0
            self._fault_mask[env_ids] = False
            self._fault_strength_scale[env_ids] = 1.0
            self._obs_noise_scale[env_ids] = 1.0
            self._obs_latency_steps[env_ids] = 0
            return

        def _scaled_range(base_range: Sequence[float]) -> tuple[float, float]:
            low, high = float(base_range[0]), float(base_range[1])
            low_eff = 1.0 - (1.0 - low) * stage_scale
            high_eff = 1.0 + (high - 1.0) * stage_scale
            return low_eff, max(high_eff, low_eff + 1e-6)

        if getattr(self.cfg, "dr_randomize_mass", True):
            low, high = _scaled_range(getattr(self.cfg, "dr_mass_range", [0.9, 1.1]))
            self._mass_scale[env_ids] = sample_uniform(low, high, (len(env_ids),), self.device)
        else:
            self._mass_scale[env_ids] = 1.0

        if getattr(self.cfg, "dr_randomize_friction", True):
            low, high = _scaled_range(getattr(self.cfg, "dr_friction_range", [0.5, 1.25]))
            self._friction_scale[env_ids] = sample_uniform(low, high, (len(env_ids),), self.device)
        else:
            self._friction_scale[env_ids] = 1.0

        if getattr(self.cfg, "dr_randomize_actuator_strength", True):
            main_low, main_high = _scaled_range(getattr(self.cfg, "dr_main_actuator_strength_range", [0.85, 1.15]))
            abad_low, abad_high = _scaled_range(getattr(self.cfg, "dr_abad_actuator_strength_range", [0.85, 1.15]))
            self._main_strength_scale_per_leg[env_ids] = sample_uniform(
                main_low, main_high, (len(env_ids), self.num_main_drive_joints), self.device
            )
            self._abad_strength_scale_per_leg[env_ids] = sample_uniform(
                abad_low, abad_high, (len(env_ids), self.num_abad_joints), self.device
            )
        else:
            self._main_strength_scale_per_leg[env_ids] = 1.0
            self._abad_strength_scale_per_leg[env_ids] = 1.0

        self._fault_mask[env_ids] = False
        self._fault_strength_scale[env_ids] = 1.0
        if getattr(self.cfg, "dr_fault_enable", False):
            stage_fault_scale = float(self._get_stage_value("stage_fault_probability_scale", 1.0))
            fault_prob = float(getattr(self.cfg, "dr_fault_probability", 0.0)) * max(stage_fault_scale, 0.0)
            if fault_prob > 0.0:
                fault_env_mask = torch.rand(len(env_ids), device=self.device) < fault_prob
                fault_env_ids = env_ids[fault_env_mask]
                if len(fault_env_ids) > 0:
                    fault_low = max(0.01, float(getattr(self.cfg, "dr_fault_strength_range", [0.15, 0.60])[0]))
                    fault_high = max(fault_low + 1.0e-3, float(getattr(self.cfg, "dr_fault_strength_range", [0.15, 0.60])[1]))
                    fault_max_legs = min(
                        self.num_main_drive_joints,
                        max(1, int(getattr(self.cfg, "dr_fault_max_legs", 1))),
                    )
                    fault_apply_to_abad = bool(getattr(self.cfg, "dr_fault_apply_to_abad", True))
                    for env_id in fault_env_ids.tolist():
                        num_fault_legs = int(torch.randint(1, fault_max_legs + 1, (1,), device=self.device).item())
                        leg_perm = torch.randperm(self.num_main_drive_joints, device=self.device)[:num_fault_legs]
                        fault_scale = sample_uniform(fault_low, fault_high, (num_fault_legs,), self.device)
                        self._fault_mask[env_id, leg_perm] = True
                        self._fault_strength_scale[env_id, leg_perm] = fault_scale
                        self._main_strength_scale_per_leg[env_id, leg_perm] *= fault_scale
                        if fault_apply_to_abad:
                            self._abad_strength_scale_per_leg[env_id, leg_perm] *= fault_scale

        self._main_strength_scale[env_ids] = self._main_strength_scale_per_leg[env_ids].mean(dim=1)
        self._abad_strength_scale[env_ids] = self._abad_strength_scale_per_leg[env_ids].mean(dim=1)

        if getattr(self.cfg, "dr_obs_noise_enable", True):
            noise_low = max(0.25, 1.0 - 0.4 * stage_scale)
            noise_high = 1.0 + 0.4 * stage_scale
            self._obs_noise_scale[env_ids] = sample_uniform(noise_low, noise_high, (len(env_ids),), self.device)
        else:
            self._obs_noise_scale[env_ids] = 1.0

        if getattr(self.cfg, "dr_obs_latency_enable", True):
            lat_min, lat_max = getattr(self.cfg, "dr_obs_latency_steps_range", [0, 2])
            lat_min = int(lat_min)
            lat_max = int(lat_max)
            lat_max_eff = max(lat_min, int(round(lat_min + (lat_max - lat_min) * stage_scale)))
            if lat_max_eff > lat_min:
                self._obs_latency_steps[env_ids] = torch.randint(lat_min, lat_max_eff + 1, (len(env_ids),), device=self.device)
            else:
                self._obs_latency_steps[env_ids] = lat_min
        else:
            self._obs_latency_steps[env_ids] = 0

        self._terrain_level[env_ids] = self._resolve_terrain_level(stage)
        self._last_push_step[env_ids] = self._global_step_count
        self._try_apply_physical_domain_randomization(env_ids)

    def _resolve_terrain_level(self, stage: int | None = None) -> float:
        if stage is None:
            stage = self._curriculum_stage
        levels = getattr(self.cfg, "terrain_curriculum_levels", [0.0, 0.2, 0.45, 0.7, 1.0])
        idx = max(0, min(len(levels) - 1, int(stage) - 1))
        return float(levels[idx])

    def _apply_terrain_curriculum_if_available(self, stage: int) -> None:
        if not getattr(self.cfg, "terrain_curriculum_enable", True):
            return
        level = self._resolve_terrain_level(stage)
        self._terrain_level[:] = level
        terrain_generator = getattr(self.cfg.terrain, "terrain_generator", None)
        if terrain_generator is not None and hasattr(terrain_generator, "difficulty_range"):
            try:
                terrain_generator.difficulty_range = (0.0, level)
            except Exception:
                pass

    def _try_apply_physical_domain_randomization(self, env_ids: torch.Tensor) -> None:
        """Write mass/inertia and friction DR to PhysX or disable it fail-closed."""
        if (not self._physical_dr_enabled) or len(env_ids) == 0:
            return
        view = getattr(self.robot, "root_physx_view", None)
        if view is None:
            return

        # mass
        if getattr(self.cfg, "dr_randomize_mass", True):
            try:
                if (
                    self._default_body_masses is None
                    and hasattr(view, "get_masses")
                    and hasattr(view, "get_inertias")
                ):
                    default_masses = view.get_masses()
                    default_inertias = view.get_inertias()
                    self._default_body_masses = torch.as_tensor(default_masses).clone()
                    self._default_body_inertias = torch.as_tensor(default_inertias).clone()
                if (
                    self._default_body_masses is not None
                    and self._default_body_inertias is not None
                    and hasattr(view, "set_masses")
                    and hasattr(view, "set_inertias")
                ):
                    physx_ids = env_ids.to(
                        device=self._default_body_masses.device, dtype=torch.long
                    )
                    mass_scale = self._mass_scale[env_ids].to(
                        device=self._default_body_masses.device,
                        dtype=self._default_body_masses.dtype,
                    )
                    masses = self._default_body_masses[physx_ids] * mass_scale.unsqueeze(1)
                    inertias = self._default_body_inertias[physx_ids] * mass_scale.reshape(-1, 1, 1)
                    view.set_masses(masses, physx_ids)
                    view.set_inertias(inertias, physx_ids)
                    self._mass_physical_randomized = True
            except Exception as exc:
                self._mass_physical_randomized = False
                self._physical_dr_enabled = False
                if not self._physical_dr_warned:
                    print(f"[DR] physical mass randomization disabled due to device mismatch: {exc}")
                    self._physical_dr_warned = True
                return

        # friction
        if getattr(self.cfg, "dr_randomize_friction", True):
            try:
                if self._default_material_properties is None and hasattr(view, "get_material_properties"):
                    props = view.get_material_properties()
                    # 保留 PhysX 回傳 tensor 的原生 device（避免 setMaterialProperties device mismatch）
                    self._default_material_properties = torch.as_tensor(props).clone()
                if self._default_material_properties is not None and hasattr(view, "set_material_properties"):
                    default_props = self._default_material_properties
                    physx_ids = env_ids.to(device=default_props.device, dtype=torch.long)
                    friction_scale = self._friction_scale[env_ids].to(
                        device=default_props.device, dtype=default_props.dtype
                    )
                    props = default_props[physx_ids].clone()
                    props[:, :, 0] *= friction_scale.unsqueeze(1)
                    props[:, :, 1] *= friction_scale.unsqueeze(1)
                    view.set_material_properties(props, physx_ids)
                    self._friction_physical_randomized = True
            except Exception as exc:
                self._friction_physical_randomized = False
                self._physical_dr_enabled = False
                if not self._physical_dr_warned:
                    print(f"[DR] physical friction randomization disabled due to device mismatch: {exc}")
                    self._physical_dr_warned = True
                return

    def _apply_observation_domain_randomization(self, obs: torch.Tensor) -> torch.Tensor:
        if obs.shape[-1] != self._obs_history.shape[-1]:
            self._obs_history = torch.zeros(
                self.num_envs, self._obs_history.shape[1], obs.shape[-1], device=self.device
            )

        if getattr(self.cfg, "domain_randomization_enable", True) and getattr(self.cfg, "dr_obs_noise_enable", True):
            noise_scale = (self._dr_stage_scale * self._obs_noise_scale).unsqueeze(1)

            obs[:, 0:3] += torch.randn_like(obs[:, 0:3]) * float(getattr(self.cfg, "noise_lin_vel", 0.1)) * noise_scale
            obs[:, 3:6] += torch.randn_like(obs[:, 3:6]) * float(getattr(self.cfg, "noise_ang_vel", 0.2)) * noise_scale
            obs[:, 6:9] += torch.randn_like(obs[:, 6:9]) * float(getattr(self.cfg, "noise_gravity", 0.05)) * noise_scale
            # Obs layout: sin(9:15) cos(15:21) main_vel(21:27) abad_pos(27:33) abad_vel(33:39)
            sincos_end = 9 + 2 * self.num_main_drive_joints
            main_vel_end = sincos_end + self.num_main_drive_joints
            abad_pos_end = main_vel_end + self.num_abad_joints
            abad_vel_end = abad_pos_end + self.num_abad_joints
            noise_joint_pos = float(getattr(self.cfg, "noise_joint_pos", 0.01)) * noise_scale
            noise_joint_vel = float(getattr(self.cfg, "noise_joint_vel", 1.5)) * noise_scale
            obs[:, 9:sincos_end] += torch.randn_like(obs[:, 9:sincos_end]) * noise_joint_pos
            obs[:, main_vel_end:abad_pos_end] += (
                torch.randn_like(obs[:, main_vel_end:abad_pos_end]) * noise_joint_pos
            )
            obs[:, sincos_end:main_vel_end] += (
                torch.randn_like(obs[:, sincos_end:main_vel_end]) * noise_joint_vel
            )
            obs[:, abad_pos_end:abad_vel_end] += (
                torch.randn_like(obs[:, abad_pos_end:abad_vel_end]) * noise_joint_vel
            )

            if getattr(self.cfg, "dr_obs_noise_bias_enable", False):
                bias = (torch.rand(self.num_envs, 1, device=self.device) - 0.5) * 0.02 * noise_scale
                obs = obs + bias

        if self.cfg.add_noise:
            noise = torch.randn_like(obs) * 0.01 * float(getattr(self.cfg, "noise_level", 1.0))
            obs = obs + noise

        # latency: 先寫入當前，再按每個 env 的延遲步數讀出
        self._obs_history = torch.roll(self._obs_history, shifts=1, dims=1)
        self._obs_history[:, 0, :] = obs
        latency = torch.clamp(self._obs_latency_steps, min=0, max=self._obs_history.shape[1] - 1)
        env_ids = torch.arange(self.num_envs, device=self.device)
        return self._obs_history[env_ids, latency, :]

    def _append_policy_history(self, policy_obs: torch.Tensor) -> None:
        if policy_obs.shape[-1] != self._policy_obs_history.shape[-1]:
            self._policy_obs_history = torch.zeros(
                self.num_envs, self._policy_history_length, policy_obs.shape[-1], device=self.device
            )
        self._policy_obs_history = torch.roll(self._policy_obs_history, shifts=1, dims=1)
        self._policy_obs_history[:, 0, :] = policy_obs

    def _get_history_observations(self) -> torch.Tensor:
        history = self._policy_obs_history[:, 1:, :]
        return history.reshape(self.num_envs, -1)

    def _get_privileged_observations(self) -> torch.Tensor:
        drive_scale = max(float(getattr(self.cfg, "main_drive_vel_scale", 8.0)), 1.0)
        abad_scale = max(float(getattr(self.cfg, "abad_pos_scale", 0.5)), 1.0e-6)
        abad_target_offset = self._target_abad_pos - self._abad_rest_pos.expand(self.num_envs, -1)
        base_height = self.robot.data.root_pos_w[:, 2:3]
        contact_frac = torch.clamp(
            self._contact_count.unsqueeze(1) / max(float(self.num_main_drive_joints), 1.0),
            min=0.0,
            max=1.0,
        )

        privileged_obs = torch.cat(
            [
                self._target_drive_vel / drive_scale,
                abad_target_offset / abad_scale,
                self._current_leg_in_stance.float(),
                self._main_strength_scale_per_leg,
                self._abad_strength_scale_per_leg,
                self._fault_mask.float(),
                self._mass_scale.unsqueeze(1),
                self._friction_scale.unsqueeze(1),
                self._terrain_level.unsqueeze(1),
                self._dr_stage_scale.unsqueeze(1),
                contact_frac,
                self._action_warmup_scale.unsqueeze(1),
                self._body_tilt.unsqueeze(1),
                base_height,
                self._forward_stance_frac_ema.unsqueeze(1),
                self._forward_vel_ratio_proxy.unsqueeze(1),
                self._push_events_step.unsqueeze(1),
            ],
            dim=-1,
        )
        return torch.nan_to_num(privileged_obs, nan=0.0, posinf=10.0, neginf=-10.0)

    def _maybe_apply_random_pushes(self) -> None:
        self._push_events_step[:] = 0.0

        if (not getattr(self.cfg, "domain_randomization_enable", True)) or (not getattr(self.cfg, "dr_push_enable", True)):
            return

        interval_s = float(getattr(self.cfg, "dr_push_interval_s", 12.0))
        interval_steps = max(1, int(round(interval_s / max(self.step_dt, 1e-6))))
        elapsed = self._global_step_count - self._last_push_step
        eligible = elapsed >= interval_steps
        if not torch.any(eligible):
            return

        candidate_ids = torch.nonzero(eligible, as_tuple=False).squeeze(-1)
        stage_prob = float(getattr(self.cfg, "dr_push_probability", 0.5))
        stage_push_scale = self._get_stage_value("stage_push_probability_scale", 1.0)
        stage_push_scale = float(min(max(stage_push_scale, 0.0), 1.0))
        random_vals = torch.rand(len(candidate_ids), device=self.device)
        push_mask = random_vals < (stage_prob * stage_push_scale * self._dr_stage_scale[candidate_ids])
        push_ids = candidate_ids[push_mask]
        if len(push_ids) == 0:
            return

        max_xy = float(getattr(self.cfg, "dr_push_max_vel_xy", 0.6))
        max_z = float(getattr(self.cfg, "dr_push_max_vel_z", 0.0))
        push_scale = self._dr_stage_scale[push_ids]
        delta_xy = (torch.rand(len(push_ids), 2, device=self.device) * 2.0 - 1.0) * (max_xy * push_scale).unsqueeze(1)
        delta_z = (torch.rand(len(push_ids), 1, device=self.device) * 2.0 - 1.0) * (max_z * push_scale).unsqueeze(1)
        delta_lin = torch.cat([delta_xy, delta_z], dim=1)

        root_lin_vel = self.robot.data.root_lin_vel_w[push_ids].clone()
        root_ang_vel = self.robot.data.root_ang_vel_w[push_ids].clone()
        new_root_vel = torch.cat([root_lin_vel + delta_lin, root_ang_vel], dim=1)
        self.robot.write_root_velocity_to_sim(new_root_vel, push_ids)

        self._last_push_step[push_ids] = self._global_step_count
        self._push_events[push_ids] += 1.0
        self._push_events_step[push_ids] = 1.0

    def _setup_gait(self):
        """
        【設置步態相位系統】 - RHex 非對稱 Duty Cycle 步態
        
        ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★
        ★ RHex 步態的核心概念                                      ★
        ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★
        
        【傳統錯誤理解】
        很多人以為 RHex 的兩組腿（Tripod A 和 B）是簡單的 180° 反相，
        或者以為著地佔 65% 時間就轉過 65% 的角度。
        這些都是錯的！
        
        【正確的 RHex 步態】★★★ 角度 vs 時間 的區別 ★★★
        
        RHex 使用「非對稱 duty cycle」步態，關鍵是：
        著地時間長，但轉過的角度少！
        
        1. 著地相位（Stance Phase）
           - 時間佔比：~65%（時間長）
           - 角度範圍：~60°（如 -30° ~ +30°）（角度小！）
           - 腿底部在地面上，只能在小範圍內緩慢轉動
           - 速度約為基礎速度的 15%（非常慢！）
        
        2. 擺動相位（Swing Phase）
           - 時間佔比：~35%（時間短）
           - 角度範圍：~300°（角度大！）
           - 腿要快速轉過大部分角度，回到著地位置
           - 速度約為基礎速度的 150%（10 倍於著地速度！）
        
        【關鍵：為什麼不會騰空？】
        因為 duty_cycle > 0.5，兩組的著地時間有「重疊」！
        
        重疊時間 = (2 × 0.65 - 1) × T = 0.30 × T
        
        這表示在每個週期中，有 30% 的時間是「兩組都著地」的超穩定狀態。
        
        ┌───────────────────────────────────────────────────────────────┐
        │ 時間軸：                                                      │
        │                                                               │
        │ A組: ████████████████████████████████░░░░░░░░░░░░░░           │
        │      ←──── 著地 (65%) ──────────────→←─ 擺動 ─→              │
        │                                                               │
        │ B組: ░░░░░░░░░░████████████████████████████████████░░░░       │
        │      ←擺動→←────────── 著地 (65%) ─────────────→             │
        │                                                               │
        │ 支撐:████████████████████████████████████████████████████     │
        │      ←─ A ─→←─ 重疊 ─→←─── B ───→←─ 重疊 ─→←─ A ─→          │
        │              ↑                    ↑                          │
        │         兩組都著地            兩組都著地                      │
        │         (超級穩定!)           (超級穩定!)                     │
        └───────────────────────────────────────────────────────────────┘
        """
        # 全局步態相位計數器（主時鐘）
        # 這是一個從 0 到 2π 循環的計數器，代表整個步態週期的進度
        self.gait_phase = torch.zeros(self.num_envs, device=self.device)
        
        # 每條腿的相位偏移量
        # Tripod A (腿 0, 3, 5): 偏移 0（跟著主時鐘）
        # Tripod B (腿 1, 2, 4): 偏移值由 tripod_phase_offset 決定
        self.leg_phase_offsets = torch.zeros(self.num_main_drive_joints, device=self.device)
        self.leg_phase_offsets[self._tripod_a_indices] = 0.0
        self.leg_phase_offsets[self._tripod_b_indices] = self.cfg.tripod_phase_offset
        
        # =====================================================================
        # 【預計算步態參數】
        # =====================================================================

        # 著地相位邊界（弧度）
        # 注意：stance_phase_start 可能是負數（如 -π/6）
        # 需要正規化到 [0, 2π] 範圍進行比較
        self.stance_phase_start = self.cfg.stance_phase_start  # 如 -π/6 (-30°)
        self.stance_phase_end = self.cfg.stance_phase_end      # 如 +π/6 (+30°)

        # 著地角度區間大小（弧度）
        stance_angle_range = self.stance_phase_end - self.stance_phase_start  # 如 π/3 (60°)
        swing_angle_range = 2 * math.pi - stance_angle_range  # 如 5π/3 (300°)

        # 著地和擺動的目標速度（弧度/秒）
        base_vel = self.cfg.base_gait_angular_vel  # 6.28 rad/s
        self.stance_velocity = base_vel * self.cfg.stance_velocity_ratio  # ~0.94 rad/s (很慢)
        self.swing_velocity = base_vel * self.cfg.swing_velocity_ratio    # ~9.42 rad/s (快)

        # 速度比值（用於獎勵計算）
        self.velocity_ratio = self.swing_velocity / self.stance_velocity  # ~10x

        # 記錄上一步的相位狀態（用於檢測相位轉換）
        self.last_leg_in_stance = torch.ones(
            self.num_envs, self.num_main_drive_joints, dtype=torch.bool, device=self.device
        )

        print(f"\n[步態系統初始化] ★ 著地角度小、時間長；擺動角度大、時間短 ★")
        print(f"  著地相位角度範圍: {math.degrees(self.stance_phase_start):.1f}° ~ {math.degrees(self.stance_phase_end):.1f}° (共 {math.degrees(stance_angle_range):.1f}°)")
        print(f"  擺動相位角度範圍: {math.degrees(self.stance_phase_end):.1f}° ~ {math.degrees(self.stance_phase_start + 2*math.pi):.1f}° (共 {math.degrees(swing_angle_range):.1f}°)")
        print(f"  著地時間佔比: {self.cfg.stance_duty_cycle * 100:.1f}%")
        print(f"  著地速度: {self.stance_velocity:.2f} rad/s ({math.degrees(self.stance_velocity):.1f}°/s)")
        print(f"  擺動速度: {self.swing_velocity:.2f} rad/s ({math.degrees(self.swing_velocity):.1f}°/s)")
        print(f"  速度比值 (swing/stance): {self.velocity_ratio:.1f}x")

    def _setup_scene(self):
        """
        【設置模擬場景】
        
        這個函數創建虛擬世界中的所有東西：
        1. 機器人本身
        2. 地面
        3. 燈光
        4. 感測器（目前禁用）
        
        就像在遊戲裡「生成」角色和地圖一樣！
        """
        # 創建機器人並加入場景
        self.robot = Articulation(self.cfg.robot_cfg)
        self.scene.articulations["robot"] = self.robot
        self._reference_stage_physics_application = author_reference_stage_physics(
            self.scene.stage,
            f"{self.scene.env_regex_ns.replace('.*', '0')}/Robot",
            self.cfg,
        )

        # The legacy tasks keep their historical proxy-only behavior.  An
        # opt-in task may request the exact six-terminal-foot sensor already
        # validated by the characterization route.
        if bool(getattr(self.cfg, "enable_foot_contact_sensor", False)):
            foot_contact_cfg = self.cfg.foot_contact_sensor.replace(
                prim_path=self.cfg.foot_contact_sensor.prim_path.format(
                    ENV_REGEX_NS=self.scene.env_regex_ns
                )
            )
            self._foot_contact_sensor = ContactSensor(foot_contact_cfg)
            self.scene.sensors["foot_contact_sensor"] = self._foot_contact_sensor
        if bool(
            getattr(self.cfg, "enable_ground_filtered_foot_contact_sensors", False)
        ):
            foot_prim_paths = tuple(
                getattr(self.cfg, "ground_filtered_foot_contact_prim_paths", ())
            )
            if len(foot_prim_paths) != 6 or len(set(foot_prim_paths)) != 6:
                raise RuntimeError(
                    "Ground-filtered foot sensors require six unique body paths"
                )
            ground_filter_path = str(
                getattr(self.cfg, "ground_contact_filter_prim_path", "")
            )
            if not ground_filter_path.startswith("/World/ground/"):
                raise RuntimeError(
                    "Ground-filtered foot sensors require an explicit ground shape path"
                )
            self._ground_filtered_foot_contact_sensors = []
            for leg_index, foot_prim_path in enumerate(foot_prim_paths):
                sensor_cfg = self.cfg.foot_contact_sensor.replace(
                    prim_path=str(foot_prim_path).format(
                        ENV_REGEX_NS=self.scene.env_regex_ns
                    ),
                    filter_prim_paths_expr=[ground_filter_path],
                    # Isaac Lab derives air-time from the unfiltered net force.
                    # Never expose that timer on a ground-authoritative sensor.
                    track_air_time=False,
                    max_contact_data_count_per_prim=int(
                        getattr(
                            self.cfg,
                            "ground_filtered_contact_max_data_count_per_prim",
                            16,
                        )
                    ),
                )
                sensor = ContactSensor(sensor_cfg)
                self._ground_filtered_foot_contact_sensors.append(sensor)
                self.scene.sensors[
                    f"ground_filtered_foot_contact_sensor_{leg_index}"
                ] = sensor
        if bool(getattr(self.cfg, "enable_body_contact_sensor", False)):
            body_contact_cfg = self.cfg.body_contact_sensor.replace(
                prim_path=self.cfg.body_contact_sensor.prim_path.format(
                    ENV_REGEX_NS=self.scene.env_regex_ns
                )
            )
            self._body_contact_sensor = ContactSensor(body_contact_cfg)
            self.scene.sensors["body_contact_sensor"] = self._body_contact_sensor

        self.cfg.terrain.num_envs = self.scene.cfg.num_envs
        self.cfg.terrain.env_spacing = self.scene.cfg.env_spacing
        self._terrain = self.cfg.terrain.class_type(self.cfg.terrain)

        self.scene.clone_environments(copy_from_source=False)

        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=[self.cfg.terrain.prim_path])

        light_cfg = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75))
        light_cfg.func("/World/Light", light_cfg)
        
    def _post_physics_step(self):
        """物理步之後更新狀態"""
        # 必須調用父類的 post physics step
        pass  # DirectRLEnv 會自動處理

    def _debug_print_info(self):
        """打印診斷信息"""
        print("\n" + "=" * 70)
        print("🤖 RedRhex RHex-style Wheg Locomotion Environment")
        print("=" * 70)
        print(f"⚙️  控制頻率: {1 / (self.cfg.sim.dt * self.cfg.decimation):.1f} Hz")
        print(f"⚙️  基礎步態頻率: {self.cfg.base_gait_frequency} Hz")
        print(f"⚙️  基礎角速度: {self.cfg.base_gait_angular_vel:.2f} rad/s")
        
        print(f"\n📐 腿部配置:")
        print(f"   主驅動關節順序: {self.cfg.main_drive_joint_names}")
        print(f"   方向乘數: {self.cfg.leg_direction_multiplier}")
        print(f"   右側腿 idx: {self._right_leg_indices}, 左側腿 idx: {self._left_leg_indices}")
        
        print(f"\n🦿 Tripod 分組:")
        print(f"   Tripod A (idx {self._tripod_a_indices.tolist()})")
        print(f"   Tripod B (idx {self._tripod_b_indices.tolist()})")
        
        print(f"\n🎮 動作空間 ({self.cfg.action_space}):")
        print(f"   [0:{self.num_main_drive_joints}] 主驅動速度調節因子")
        print(
            f"   [{self.num_main_drive_joints}:{self.num_main_drive_joints + self.num_abad_joints}] "
            f"ABAD 位置 (scale: ±{self.cfg.abad_pos_scale} rad)"
        )
        
        print(f"\n💡 RHex 非對稱 Duty Cycle 步態:")
        print(f"   ┌────────────────────────────────────────────────────────┐")
        print(f"   │ 著地相位 (Stance): 佔 {self.cfg.stance_duty_cycle*100:.0f}% 週期             │")
        print(f"   │   - 速度: {self.stance_velocity:.2f} rad/s (慢轉)                  │")
        print(f"   │   - 功能: 提供穩定支撐和推進力                       │")
        print(f"   │                                                        │")
        print(f"   │ 擺動相位 (Swing): 佔 {(1-self.cfg.stance_duty_cycle)*100:.0f}% 週期              │")
        print(f"   │   - 速度: {self.swing_velocity:.2f} rad/s (快轉！)                │")
        print(f"   │   - 功能: 快速回到準備著地的位置                     │")
        print(f"   │                                                        │")
        print(f"   │ 速度比: {self.velocity_ratio:.1f}x (擺動是著地的 {self.velocity_ratio:.1f} 倍速)       │")
        print(f"   │ 重疊期: {(2*self.cfg.stance_duty_cycle-1)*100:.0f}% (兩組同時著地的超穩定期)      │")
        print(f"   └────────────────────────────────────────────────────────┘")
        
        print(f"\n📊 步態時序圖:")
        print(f"   時間 →")
        print(f"   A組: ████████████████░░░░░░░░  (著地65% + 擺動35%)")
        print(f"   B組: ░░░░░░░░████████████████  (先擺動 + 後著地)")
        print(f"   支撐: ████████████████████████  (始終有支撐!)")
        print("=" * 70 + "\n")

    def _is_reward_enabled(self, reward_name: str) -> bool:
        """
        檢查獎勵是否啟用（用於 ablation 測試）
        
        Args:
            reward_name: 獎勵名稱（對應 ablation_flags 中的 key）
            
        Returns:
            bool: True 表示啟用，False 表示禁用
        """
        # 如果使用簡化模式，檢查 ablation_flags
        if self._use_simplified_rewards:
            return self._ablation_flags.get(reward_name, False)
        # 完整模式下所有獎勵都啟用
        return True

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        """
        【物理模擬前的準備工作】
        
        這個函數在每次物理計算之前被呼叫。
        
        做兩件事：
        1. 記住上一次的動作（之後用來計算「動作變化率」）
        2. 接收新的動作，並確保數值在合理範圍內 [-1, 1]
        
        為什麼要 clamp（限制範圍）？
        神經網路有時候會輸出很大或很小的數值，
        限制在 [-1, 1] 可以防止失控。
        """
        self.last_actions = self.actions.clone()           # 記住舊動作
        self._action_nan_count = torch.isnan(actions).float().sum(dim=1)
        safe_actions = torch.nan_to_num(actions.clone(), nan=0.0, posinf=1.0, neginf=-1.0)
        self.actions = safe_actions.clamp(-1.0, 1.0)       # 接收並限制新動作
        # _apply_action() 會被每個 physics substep 呼叫（decimation 次）。
        # 完整的 gating/FSM/時間累積邏輯只能跑一次，否則側移計時器與 CPG 相位會以
        # decimation 倍速前進。這個旗標讓第一個 substep 計算目標，其餘 substep 重用。
        self._action_targets_computed = False

    def _resolve_command_modes(self) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """根據命令分出 FWD/LAT/DIAG/YAW/OTHER 五種模式。"""
        cmd_vx = self.commands[:, 0]
        cmd_vy = self.commands[:, 1]
        cmd_wz = self.commands[:, 2]
        
        lin_zero = getattr(self.cfg, "mode_lin_zero_thresh", 0.08)
        yaw_zero = getattr(self.cfg, "mode_yaw_zero_thresh", 0.10)
        fwd_min = getattr(self.cfg, "mode_forward_min_vx", 0.10)
        lat_min = getattr(self.cfg, "mode_lateral_min_vy", 0.12)
        diag_min = getattr(self.cfg, "mode_diagonal_min", 0.10)
        yaw_min = getattr(self.cfg, "mode_yaw_min_wz", 0.15)
        
        mode_fwd = (
            (cmd_vx > fwd_min)
            & (torch.abs(cmd_vy) < lin_zero)
            & (torch.abs(cmd_wz) < yaw_zero)
        )
        mode_lat = (
            (torch.abs(cmd_vx) < lin_zero)
            & (torch.abs(cmd_vy) > lat_min)
            & (torch.abs(cmd_wz) < yaw_zero)
        )
        mode_diag = (
            (cmd_vx > diag_min)
            & (torch.abs(cmd_vy) > diag_min)
            & (torch.abs(cmd_wz) < yaw_zero)
        )
        mode_yaw = (
            (torch.abs(cmd_vx) < lin_zero)
            & (torch.abs(cmd_vy) < lin_zero)
            & (torch.abs(cmd_wz) > yaw_min)
        )
        
        mode_other = ~(mode_fwd | mode_lat | mode_diag | mode_yaw)
        
        mode_id = torch.full((self.num_envs,), 4, dtype=torch.long, device=self.device)  # OTHER
        mode_id = torch.where(mode_fwd, torch.zeros_like(mode_id), mode_id)
        mode_id = torch.where(mode_lat, torch.ones_like(mode_id), mode_id)
        mode_id = torch.where(mode_diag, torch.full_like(mode_id, 2), mode_id)
        mode_id = torch.where(mode_yaw, torch.full_like(mode_id, 3), mode_id)
        
        return mode_fwd, mode_lat, mode_diag, mode_yaw, mode_id
    
    def _mask_actions_by_mode(
        self, mode_fwd: torch.Tensor, mode_lat: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor]:
        """依模式硬限制 action 通道（FWD 鎖 ABAD；LAT 鎖 main-drive）。"""
        main_actions = self.actions[:, self._main_action_slice].clone()
        abad_actions = self.actions[:, self._abad_action_slice].clone()
        
        # Pure lateral: main-drive policy output disabled
        main_actions = torch.where(mode_lat.unsqueeze(1), torch.zeros_like(main_actions), main_actions)
        
        # Forward: ABAD policy output disabled
        if getattr(self.cfg, "lock_abad_in_forward", True):
            abad_actions = torch.where(mode_fwd.unsqueeze(1), torch.zeros_like(abad_actions), abad_actions)
        
        self._masked_action_norm_main = torch.linalg.vector_norm(main_actions, dim=1)
        self._masked_action_norm_abad = torch.linalg.vector_norm(abad_actions, dim=1)
        
        return main_actions, abad_actions

    def _in_stance_phase(self, phase: torch.Tensor) -> torch.Tensor:
        """判斷相位是否落在 stance 區間（處理跨 0 邊界）。"""
        if self.stance_phase_start < 0:
            normalized_start = self.stance_phase_start + 2 * math.pi
            return (phase >= normalized_start) | (phase < self.stance_phase_end)
        return (phase >= self.stance_phase_start) & (phase < self.stance_phase_end)

    @staticmethod
    def _phase_circular_distance(phase_a: torch.Tensor, phase_b: float | torch.Tensor) -> torch.Tensor:
        """圓周相位距離（範圍 [0, π]）。"""
        return torch.abs(torch.atan2(torch.sin(phase_a - phase_b), torch.cos(phase_a - phase_b)))

    def _get_active_joint_torques(
        self,
        main_drive_vel: torch.Tensor,
        abad_vel: torch.Tensor,
    ) -> tuple[torch.Tensor, torch.Tensor]:
        """Prefer simulator torque; fall back to an actuator-model torque proxy."""
        torque_tensor = None
        for attr_name in ("applied_torque", "computed_torque", "joint_torque"):
            candidate = getattr(self.robot.data, attr_name, None)
            if isinstance(candidate, torch.Tensor) and candidate.ndim == 2:
                torque_tensor = candidate
                break

        if torque_tensor is not None:
            return (
                torque_tensor[:, self._main_drive_indices],
                torque_tensor[:, self._abad_indices],
            )

        main_torques = self._main_drive_torque_estimate_damping * (self._target_drive_vel - main_drive_vel)
        main_torques = torch.clamp(
            main_torques,
            min=-self._main_drive_torque_estimate_limit,
            max=self._main_drive_torque_estimate_limit,
        )

        abad_pos_err = self._target_abad_pos - self.joint_pos[:, self._abad_indices]
        abad_torques = self._abad_torque_estimate_stiffness * abad_pos_err - self._abad_torque_estimate_damping * abad_vel
        abad_torques = torch.clamp(
            abad_torques,
            min=-self._abad_torque_estimate_limit,
            max=self._abad_torque_estimate_limit,
        )
        return main_torques, abad_torques

    def _as_env_id_tensor(self, env_ids: Sequence[int] | torch.Tensor | None) -> torch.Tensor | None:
        if env_ids is None:
            return None
        if isinstance(env_ids, torch.Tensor):
            return env_ids.to(device=self.device, dtype=torch.long)
        return torch.tensor(env_ids, device=self.device, dtype=torch.long)

    def _configure_torsion_spring_backend(self) -> None:
        """Configure PhysX gains without changing the shared physical parameters."""
        self._write_torsion_spring_properties()

    def _write_torsion_spring_properties(
        self, env_ids: Sequence[int] | torch.Tensor | None = None
    ) -> None:
        """Write the current per-environment spring parameters to PhysX."""

        env_ids_tensor = self._as_env_id_tensor(env_ids)
        selected = slice(None) if env_ids_tensor is None else env_ids_tensor
        native_scale, _ = actuator_gains(self._spring_backend, stiffness=1.0, damping=1.0)
        stiffness = self._spring_k[selected] * native_scale
        damping = self._spring_d[selected] * native_scale
        self.robot.write_joint_stiffness_to_sim(
            stiffness,
            joint_ids=self._damper_indices,
            env_ids=env_ids_tensor,
        )
        self.robot.write_joint_damping_to_sim(
            damping,
            joint_ids=self._damper_indices,
            env_ids=env_ids_tensor,
        )
        damper_actuator = self.robot.actuators["damper"]
        actuator_stiffness = reorder_joint_parameters(
            stiffness,
            self.cfg.damper_joint_names,
            damper_actuator.joint_names,
        )
        actuator_damping = reorder_joint_parameters(
            damping,
            self.cfg.damper_joint_names,
            damper_actuator.joint_names,
        )
        if env_ids_tensor is None:
            damper_actuator.stiffness = actuator_stiffness
            damper_actuator.damping = actuator_damping
        else:
            damper_actuator.stiffness[env_ids_tensor] = actuator_stiffness
            damper_actuator.damping[env_ids_tensor] = actuator_damping
        if env_ids_tensor is None:
            self.robot.data.default_joint_stiffness[:, self._damper_indices] = stiffness
            self.robot.data.default_joint_damping[:, self._damper_indices] = damping
        else:
            row_ids = env_ids_tensor[:, None]
            self.robot.data.default_joint_stiffness[
                row_ids, self._damper_indices
            ] = stiffness
            self.robot.data.default_joint_damping[
                row_ids, self._damper_indices
            ] = damping

    def _set_native_torsion_spring_target(
        self, env_ids: Sequence[int] | torch.Tensor | None = None
    ) -> None:
        """Set the native backend's immutable neutral pose target."""
        if self._spring_backend != "native" or self.num_damper_joints == 0:
            return
        env_ids_tensor = self._as_env_id_tensor(env_ids)
        env_count = self.num_envs if env_ids_tensor is None else int(env_ids_tensor.numel())
        rest_target = self._spring_rest_pos.expand(env_count, -1)
        zero_target = torch.zeros_like(rest_target)
        self.robot.set_joint_position_target(
            rest_target, joint_ids=self._damper_indices, env_ids=env_ids_tensor
        )
        self.robot.set_joint_velocity_target(
            zero_target, joint_ids=self._damper_indices, env_ids=env_ids_tensor
        )
        self.robot.set_joint_effort_target(
            zero_target, joint_ids=self._damper_indices, env_ids=env_ids_tensor
        )

    def _reset_torsion_spring_backend(
        self, env_ids: Sequence[int] | torch.Tensor | None = None
    ) -> None:
        """Reset persistent native targets or stale explicit efforts."""
        env_ids_tensor = self._as_env_id_tensor(env_ids)
        spring_position = self.robot.data.joint_pos[:, self._damper_indices]
        spring_velocity = self.robot.data.joint_vel[:, self._damper_indices]
        if env_ids_tensor is None:
            self._spring_wrapped_pos.copy_(spring_position)
            self._spring_unwrapped_pos.copy_(spring_position)
            self._spring_unwrap_velocity.copy_(spring_velocity)
            self._spring_unwrap_ambiguous.zero_()
        else:
            self._spring_wrapped_pos[env_ids_tensor] = spring_position[env_ids_tensor]
            self._spring_unwrapped_pos[env_ids_tensor] = spring_position[env_ids_tensor]
            self._spring_unwrap_velocity[env_ids_tensor] = spring_velocity[env_ids_tensor]
            self._spring_unwrap_ambiguous[env_ids_tensor] = False
        self._reset_torsion_spring_accounting(env_ids_tensor)
        if self._spring_backend == "native":
            self._set_native_torsion_spring_target(env_ids)
            return
        env_count = self.num_envs if env_ids_tensor is None else int(env_ids_tensor.numel())
        self.robot.set_joint_effort_target(
            torch.zeros(env_count, self.num_damper_joints, device=self.device),
            joint_ids=self._damper_indices,
            env_ids=env_ids_tensor,
        )

    def _update_unwrapped_spring_position(self) -> torch.Tensor:
        spring_position = self.robot.data.joint_pos[:, self._damper_indices]
        spring_velocity = self.robot.data.joint_vel[:, self._damper_indices]
        dt_s = float(self.cfg.sim.dt)
        predicted_delta = 0.5 * (
            self._spring_unwrap_velocity + spring_velocity
        ) * dt_s
        candidate = unwrap_continuous_position(
            spring_position,
            self._spring_wrapped_pos,
            self._spring_unwrapped_pos,
            predicted_delta=predicted_delta,
        )
        changed = spring_position != self._spring_wrapped_pos
        unwrapped = torch.where(changed, candidate, self._spring_unwrapped_pos)
        maximum_velocity = torch.maximum(
            torch.abs(self._spring_unwrap_velocity), torch.abs(spring_velocity)
        )
        self._spring_unwrap_ambiguous |= unwrap_ambiguity_mask(
            maximum_velocity, dt_s
        )
        self._spring_wrapped_pos.copy_(spring_position)
        self._spring_unwrapped_pos.copy_(unwrapped)
        self._spring_unwrap_velocity.copy_(spring_velocity)
        return self._spring_unwrapped_pos

    def _initialize_torsion_spring_accounting(self) -> None:
        self._spring_energy_reference = torch.zeros(self.num_envs, device=self.device)
        self._spring_previous_power = torch.zeros(self.num_envs, device=self.device)
        self._spring_previous_dissipation = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_cumulative_work = torch.zeros(self.num_envs, device=self.device)
        self._spring_cumulative_dissipation = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_temporal_passivity_residual = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_accounted_position = self._spring_unwrapped_pos.clone()
        self._spring_accounted_velocity = self.robot.data.joint_vel[
            :, self._damper_indices
        ].clone()
        self._reset_torsion_spring_accounting(None)

    def _reset_torsion_spring_accounting(
        self, env_ids: torch.Tensor | None
    ) -> None:
        if not hasattr(self, "_spring_energy_reference"):
            return
        selected = slice(None) if env_ids is None else env_ids
        position = self._spring_unwrapped_pos[selected]
        velocity = self.robot.data.joint_vel[selected][:, self._damper_indices]
        energy = potential_energy(
            position,
            self._spring_rest_pos,
            self._spring_k[selected],
        ).sum(dim=1)
        torque = restoring_torque(
            position,
            velocity,
            self._spring_rest_pos,
            self._spring_k[selected],
            self._spring_d[selected],
        )
        power = mechanical_power(torque, velocity).sum(dim=1)
        dissipation = (self._spring_d[selected] * torch.square(velocity)).sum(dim=1)
        self._spring_energy_reference[selected] = energy
        self._spring_previous_power[selected] = power
        self._spring_previous_dissipation[selected] = dissipation
        self._spring_cumulative_work[selected] = 0.0
        self._spring_cumulative_dissipation[selected] = 0.0
        self._spring_temporal_passivity_residual[selected] = 0.0
        self._spring_accounted_position[selected] = position
        self._spring_accounted_velocity[selected] = velocity

    def _advance_torsion_spring_accounting(
        self,
        position: torch.Tensor,
        velocity: torch.Tensor,
        torque: torch.Tensor,
    ) -> None:
        changed = torch.any(position != self._spring_accounted_position, dim=1) | torch.any(
            velocity != self._spring_accounted_velocity, dim=1
        )
        if not bool(changed.any()):
            return
        power = mechanical_power(torque, velocity).sum(dim=1)
        dissipation = (self._spring_d * torch.square(velocity)).sum(dim=1)
        dt_s = float(self.cfg.sim.dt)
        work_increment = trapezoidal_energy_increment(
            self._spring_previous_power, power, dt_s
        )
        dissipation_increment = trapezoidal_energy_increment(
            self._spring_previous_dissipation, dissipation, dt_s
        )
        self._spring_cumulative_work[changed] += work_increment[changed]
        self._spring_cumulative_dissipation[changed] += dissipation_increment[changed]
        current_energy = potential_energy(
            position, self._spring_rest_pos, self._spring_k
        ).sum(dim=1)
        residual = energy_work_residual(
            current_energy,
            self._spring_energy_reference,
            self._spring_cumulative_work,
            self._spring_cumulative_dissipation,
        )
        self._spring_temporal_passivity_residual[changed] = torch.abs(residual[changed])
        self._spring_previous_power[changed] = power[changed]
        self._spring_previous_dissipation[changed] = dissipation[changed]
        self._spring_accounted_position[changed] = position[changed]
        self._spring_accounted_velocity[changed] = velocity[changed]

    def _apply_explicit_torsion_spring(self) -> None:
        """Apply passive torque from fresh simulator state on each physics substep."""
        if self.num_damper_joints == 0:
            return
        spring_position = self._update_unwrapped_spring_position()
        spring_velocity = self.robot.data.joint_vel[:, self._damper_indices]
        spring_torque = restoring_torque(
            spring_position,
            spring_velocity,
            self._spring_rest_pos,
            self._spring_k,
            self._spring_d,
        )
        self._advance_torsion_spring_accounting(
            spring_position, spring_velocity, spring_torque
        )
        if self._spring_backend == "explicit":
            self.robot.set_joint_effort_target(
                spring_torque, joint_ids=self._damper_indices
            )

    def _compute_torsion_spring_diagnostics(self) -> dict[str, torch.Tensor]:
        spring_position = self._update_unwrapped_spring_position()
        spring_velocity = self.robot.data.joint_vel[:, self._damper_indices]
        spring_deflection = spring_position - self._spring_rest_pos
        spring_torque = restoring_torque(
            spring_position,
            spring_velocity,
            self._spring_rest_pos,
            self._spring_k,
            self._spring_d,
        )
        spring_energy = potential_energy(
            spring_position, self._spring_rest_pos, self._spring_k
        )
        spring_power = mechanical_power(spring_torque, spring_velocity)
        self._advance_torsion_spring_accounting(
            spring_position, spring_velocity, spring_torque
        )
        return {
            "deflection_mean": torch.abs(spring_deflection).mean(dim=1),
            "torque_rms": torch.sqrt(torch.square(spring_torque).mean(dim=1).clamp(min=0.0)),
            "energy": spring_energy.sum(dim=1),
            "power": spring_power.sum(dim=1),
            "passivity_residual": self._spring_temporal_passivity_residual,
            "unwrap_ambiguous": self._spring_unwrap_ambiguous.any(dim=1).to(
                dtype=spring_position.dtype
            ),
        }

    def _compute_damper_diagnostics(self) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        damper_pos = self.joint_pos[:, self._damper_indices]
        damper_vel = self.joint_vel[:, self._damper_indices]
        damper_rest = self._damper_rest_pos.expand(self.num_envs, -1)
        damper_pos_error = torch.mean(torch.abs(damper_pos - damper_rest), dim=1)
        damper_vel_rms = torch.sqrt(torch.mean(torch.square(damper_vel), dim=1).clamp(min=0.0))
        damper_pos_mean = torch.mean(damper_pos, dim=1)
        return damper_pos_error, damper_vel_rms, damper_pos_mean

    def _compute_abad_limit_diagnostics(
        self, mode_fwd: torch.Tensor | None = None
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        abad_rest = self._abad_rest_pos.expand(self.num_envs, -1)
        abad_pos_offset = self.joint_pos[:, self._abad_indices] - abad_rest
        abad_target_offset = self._target_abad_pos - abad_rest
        pos_abs = torch.abs(abad_pos_offset)
        target_abs = torch.abs(abad_target_offset)
        target_max_abs = target_abs.max(dim=1).values
        pos_max_abs = pos_abs.max(dim=1).values
        tol = float(getattr(self.cfg, "abad_pos_limit_tolerance", 0.02))
        limit_violation = (
            (abad_pos_offset < (self._abad_min_offset_rad - tol))
            | (abad_pos_offset > (self._abad_max_offset_rad + tol))
        ).any(dim=1).float()
        if mode_fwd is None:
            mode_fwd = self._mode_fwd
        forward_lock_error = torch.where(
            mode_fwd,
            pos_abs.mean(dim=1),
            torch.zeros(self.num_envs, device=self.device),
        )
        return target_max_abs, pos_max_abs, limit_violation, forward_lock_error

    def _compute_energy_per_distance_reward(
        self,
        main_drive_vel: torch.Tensor,
        abad_vel: torch.Tensor,
        actual_lin: torch.Tensor,
        cmd_lin: torch.Tensor,
        healthy_gate: torch.Tensor | None,
        scales: dict[str, float],
    ) -> dict[str, torch.Tensor]:
        """Single active energy reward: energy consumed per positive commanded-direction distance."""
        dt = float(self.step_dt)
        zeros = torch.zeros(self.num_envs, device=self.device)
        eps = max(float(getattr(self, "_energy_distance_eps", 1e-4)), 1e-8)
        command_threshold = max(float(getattr(self, "_energy_command_threshold", 0.05)), 0.0)
        energy_max = max(float(getattr(self, "_energy_per_distance_max", 500.0)), eps)
        weight = float(scales.get("energy_per_distance", 0.001))

        main_torques, abad_torques = self._get_active_joint_torques(main_drive_vel, abad_vel)
        mech_power = (
            torch.sum(torch.abs(main_torques * main_drive_vel), dim=1)
            + torch.sum(torch.abs(abad_torques * abad_vel), dim=1)
        )
        energy_cost = mech_power * dt

        cmd_lin_speed = torch.linalg.norm(cmd_lin, dim=1)
        translation_cmd = cmd_lin_speed > command_threshold
        cmd_dir = cmd_lin / torch.clamp(cmd_lin_speed, min=eps).unsqueeze(1)
        progress_speed = torch.sum(actual_lin * cmd_dir, dim=1)
        positive_progress_speed = torch.clamp(progress_speed, min=0.0)
        progress_distance = torch.where(
            translation_cmd,
            positive_progress_speed * dt,
            zeros,
        )

        energy_per_distance = energy_cost / torch.clamp(progress_distance, min=eps)
        # eps is numerical only: under a translational command, no positive progress is maximally bad.
        energy_per_distance = torch.where(
            translation_cmd & (progress_distance <= eps),
            torch.full_like(energy_per_distance, energy_max),
            energy_per_distance,
        )
        energy_per_distance = torch.where(translation_cmd, energy_per_distance, zeros)
        energy_per_distance = torch.clamp(torch.nan_to_num(energy_per_distance, nan=energy_max, posinf=energy_max), max=energy_max)

        enabled = bool(getattr(self.cfg, "ablation_flags", {}).get("energy_per_distance", True))
        reward = -weight * energy_per_distance if enabled else zeros
        if healthy_gate is not None:
            reward = reward * healthy_gate
        reward = torch.nan_to_num(reward, nan=0.0, posinf=0.0, neginf=-energy_max * max(weight, 0.0))

        return {
            "reward": reward,
            "energy_cost": torch.nan_to_num(energy_cost, nan=0.0, posinf=energy_max),
            "progress_distance": torch.nan_to_num(progress_distance, nan=0.0, posinf=energy_max),
            "energy_per_distance": energy_per_distance,
        }

    def _compute_forward_gait_prior_terms(
        self,
        leg_phase: torch.Tensor,
        main_drive_vel: torch.Tensor,
        mode_fwd: torch.Tensor,
    ) -> dict[str, torch.Tensor]:
        """Forward gait prior（僅 FWD mode）的五個子項。"""
        mode_mask = mode_fwd.float()
        leg_in_stance = self._in_stance_phase(leg_phase)

        phase_a = leg_phase[:, self._tripod_a_indices]
        phase_b = leg_phase[:, self._tripod_b_indices]

        # 1) Tripod 組內相位一致性
        sin_a = torch.sin(phase_a).mean(dim=1)
        cos_a = torch.cos(phase_a).mean(dim=1)
        sin_b = torch.sin(phase_b).mean(dim=1)
        cos_b = torch.cos(phase_b).mean(dim=1)
        coherence_a = torch.sqrt(sin_a**2 + cos_a**2)
        coherence_b = torch.sqrt(sin_b**2 + cos_b**2)
        term_coherence = 0.5 * (coherence_a + coherence_b)

        # 2) 兩組反相（相位差接近 π）
        mean_phase_a = torch.atan2(sin_a, cos_a)
        mean_phase_b = torch.atan2(sin_b, cos_b)
        phase_diff = self._phase_circular_distance(mean_phase_a, mean_phase_b)
        anti_sigma = max(float(getattr(self.cfg, "forward_antiphase_sigma", 0.35)), 1e-4)
        term_antiphase = torch.exp(-0.5 * torch.square((phase_diff - math.pi) / anti_sigma))

        # 3) Duty factor（65/35）對齊：用 phase-gating 的時間平均代理
        stance_fraction_inst = leg_in_stance.float().mean(dim=1)
        ema_alpha = float(getattr(self.cfg, "forward_duty_ema_alpha", 0.05))
        ema_alpha = min(max(ema_alpha, 0.0), 1.0)
        updated_ema = (1.0 - ema_alpha) * self._forward_stance_frac_ema + ema_alpha * stance_fraction_inst
        self._forward_stance_frac_ema = torch.where(mode_fwd, updated_ema, self._forward_stance_frac_ema)
        duty_target = float(getattr(self.cfg, "forward_duty_target", self.cfg.stance_duty_cycle))
        duty_sigma = max(float(getattr(self.cfg, "forward_duty_sigma", 0.08)), 1e-4)
        term_duty = torch.exp(-0.5 * torch.square((self._forward_stance_frac_ema - duty_target) / duty_sigma))

        # 4) Stance 慢 / Swing 快 的角速度比例代理
        signed_speed = torch.abs(main_drive_vel * self._direction_multiplier)
        stance_mask = leg_in_stance.float()
        swing_mask = (~leg_in_stance).float()
        stance_speed = (signed_speed * stance_mask).sum(dim=1) / stance_mask.sum(dim=1).clamp(min=1.0)
        swing_speed = (signed_speed * swing_mask).sum(dim=1) / swing_mask.sum(dim=1).clamp(min=1.0)
        ratio_proxy = swing_speed / torch.clamp(stance_speed, min=1e-4)
        ratio_cap = max(float(getattr(self.cfg, "forward_velocity_ratio_cap", 20.0)), 1.0)
        ratio_proxy = torch.clamp(ratio_proxy, min=0.0, max=ratio_cap)

        stance_angle = max(float(getattr(self.cfg, "forward_stance_angle_deg", 60.0)), 1e-3)
        swing_angle = max(float(getattr(self.cfg, "forward_swing_angle_deg", 300.0)), 1e-3)
        duty_clamped = min(max(duty_target, 1e-3), 1.0 - 1e-3)
        ratio_target = (swing_angle / (1.0 - duty_clamped)) / (stance_angle / duty_clamped)
        ratio_sigma = max(float(getattr(self.cfg, "forward_velocity_ratio_sigma", 2.0)), 1e-4)
        term_vel_ratio = torch.exp(-0.5 * torch.square((ratio_proxy - ratio_target) / ratio_sigma))

        # 5) 轉換邊界附近重疊支撐：鼓勵 contact_count >= 4，但只在邊界附近
        # ContactSensor 目前禁用，使用 phase-based stance_count 當 contact proxy。
        contact_count = leg_in_stance.float().sum(dim=1)
        self._contact_count = torch.where(mode_fwd, contact_count, self._contact_count)

        start_phase = self.stance_phase_start + (2 * math.pi if self.stance_phase_start < 0 else 0.0)
        end_phase = self.stance_phase_end
        dist_a = torch.minimum(
            self._phase_circular_distance(mean_phase_a, start_phase),
            self._phase_circular_distance(mean_phase_a, end_phase),
        )
        dist_b = torch.minimum(
            self._phase_circular_distance(mean_phase_b, start_phase),
            self._phase_circular_distance(mean_phase_b, end_phase),
        )
        transition_dist = torch.minimum(dist_a, dist_b)
        transition_window = max(float(getattr(self.cfg, "forward_transition_window", 0.35)), 1e-4)
        transition_weight = torch.exp(-0.5 * torch.square(transition_dist / transition_window))
        overlap_target = min(
            float(getattr(self.cfg, "forward_overlap_contact_target", 4.0)),
            float(self.num_main_drive_joints),
        )
        overlap_scale = max(float(getattr(self.cfg, "forward_overlap_contact_scale", 0.5)), 1e-4)
        overlap_quality = torch.sigmoid((contact_count - overlap_target) / overlap_scale)
        term_overlap = transition_weight * overlap_quality

        self._forward_vel_ratio_proxy = torch.where(mode_fwd, ratio_proxy, self._forward_vel_ratio_proxy)
        self._forward_transition_weight = torch.where(mode_fwd, transition_weight, self._forward_transition_weight)

        return {
            "coherence": term_coherence * mode_mask,
            "antiphase": term_antiphase * mode_mask,
            "duty": term_duty * mode_mask,
            "vel_ratio": term_vel_ratio * mode_mask,
            "overlap": term_overlap * mode_mask,
            "stance_count": contact_count * mode_mask,
            "phase_diff": phase_diff * mode_mask,
            "ratio_proxy": ratio_proxy * mode_mask,
        }

    def _compute_main_drive_targets(self, desired_drive_vel: torch.Tensor, max_vel: float) -> torch.Tensor:
        """Finalize main-drive velocity targets from policy/CPG logic before writing to sim."""
        target_drive_vel = torch.nan_to_num(desired_drive_vel, nan=0.0, posinf=max_vel, neginf=-max_vel)
        target_drive_vel = target_drive_vel * self._main_strength_scale_per_leg
        return torch.clamp(target_drive_vel, min=-max_vel, max=max_vel)

    def _compute_abad_targets(
        self,
        abad_actions: torch.Tensor,
        mode_fwd: torch.Tensor,
        mode_diag: torch.Tensor,
        mode_yaw: torch.Tensor,
        cmd_vy: torch.Tensor,
        action_warmup_scale: torch.Tensor,
        yaw_hard_brake: torch.Tensor,
        yaw_hard_brake_scale: float,
    ) -> torch.Tensor:
        """Compute ABAD rest-relative position targets and enforce the final physical clamp."""
        abad_rest = self._abad_rest_pos.expand(self.num_envs, -1)
        base_abad_offset = scale_asymmetric_actions(
            abad_actions,
            negative_magnitude=abs(self._abad_min_offset_rad),
            positive_magnitude=self._abad_max_offset_rad,
        )
        target_abad_offset = base_abad_offset.clone()

        # Forward locomotion owns main-drive only; ABAD is hard-locked to rest.
        if getattr(self.cfg, "lock_abad_in_forward", True):
            target_abad_offset = torch.where(
                mode_fwd.unsqueeze(1),
                torch.zeros_like(target_abad_offset),
                target_abad_offset,
            )

        if self._is_lateral_preparing.any():
            target_abad_offset = torch.where(
                self._is_lateral_preparing.unsqueeze(1),
                torch.zeros_like(target_abad_offset),
                target_abad_offset,
            )

        if self._is_lateral_mode.any():
            lateral_dir = torch.sign(self.commands[:, 1])
            phase_sin = torch.sin(self._lateral_gait_phase)
            base_amp = float(
                self._get_stage_value(
                    "stage_lateral_abad_base_amplitude",
                    getattr(self.cfg, "lateral_abad_base_amplitude", 0.32),
                )
            )
            max_amp = float(
                self._get_stage_value(
                    "stage_lateral_abad_max_amplitude",
                    getattr(self.cfg, "lateral_abad_max_amplitude", 0.58),
                )
            )
            vy_ref = max(float(getattr(self.cfg, "mode_lateral_min_vy", 0.12)), 1e-3)
            vy_ratio = torch.clamp(torch.abs(cmd_vy) / vy_ref, min=0.0, max=1.5)
            abad_amplitude = base_amp + (max_amp - base_amp) * torch.clamp(vy_ratio, min=0.0, max=1.0)
            lateral_side_pattern = self._side_pattern(-1.0, 1.0, width=self.num_abad_joints)
            lateral_abad_pos = (
                lateral_dir.unsqueeze(1)
                * phase_sin.unsqueeze(1)
                * abad_amplitude.unsqueeze(1)
                * lateral_side_pattern
            )
            policy_blend = float(
                self._get_stage_value(
                    "stage_lateral_abad_policy_blend",
                    getattr(self.cfg, "lateral_abad_policy_blend", 0.10),
                )
            )
            policy_blend = min(max(policy_blend, 0.0), 1.0)
            blended_abad = (1.0 - policy_blend) * lateral_abad_pos + policy_blend * base_abad_offset
            target_abad_offset = torch.where(
                self._is_lateral_mode.unsqueeze(1),
                blended_abad,
                target_abad_offset,
            )

        if mode_diag.any():
            diag_dir = torch.sign(cmd_vy)
            vy_ref = max(float(getattr(self.cfg, "mode_lateral_min_vy", 0.12)), 1e-3)
            vy_ratio = torch.clamp(torch.abs(cmd_vy) / vy_ref, min=0.0, max=1.5)
            diag_amp = float(
                self._get_stage_value("stage_diag_abad_bias_scale", getattr(self.cfg, "diag_abad_bias_scale", 0.18))
            ) * torch.clamp(vy_ratio, min=0.0, max=1.0)
            diag_bias = diag_dir.unsqueeze(1) * diag_amp.unsqueeze(1) * self._side_pattern(
                -1.0, 1.0, width=self.num_abad_joints
            )
            diag_policy_blend = float(
                self._get_stage_value("stage_diag_abad_policy_blend", getattr(self.cfg, "diag_abad_policy_blend", 0.70))
            )
            diag_policy_blend = min(max(diag_policy_blend, 0.0), 1.0)
            diag_target = diag_policy_blend * base_abad_offset + (1.0 - diag_policy_blend) * diag_bias
            target_abad_offset = torch.where(mode_diag.unsqueeze(1), diag_target, target_abad_offset)

        yaw_abad_scale = float(
            self._get_stage_value("stage_yaw_abad_action_scale", getattr(self.cfg, "yaw_abad_action_scale", 1.0))
        )
        yaw_abad_scale = min(max(yaw_abad_scale, 0.0), 1.0)
        target_abad_offset = torch.where(
            mode_yaw.unsqueeze(1),
            target_abad_offset * yaw_abad_scale,
            target_abad_offset,
        )
        yaw_stance_bias = float(self._get_stage_value("stage_yaw_abad_stance_bias", 0.0))
        if mode_yaw.any() and yaw_stance_bias > 1e-6:
            yaw_stance = self._side_pattern(-1.0, 1.0, width=self.num_abad_joints)
            yaw_stance_target = yaw_stance * yaw_stance_bias
            yaw_stance_blend = float(self._get_stage_value("stage_yaw_abad_policy_blend", 0.7))
            yaw_stance_blend = min(max(yaw_stance_blend, 0.0), 1.0)
            blended_yaw_abad = yaw_stance_blend * target_abad_offset + (1.0 - yaw_stance_blend) * yaw_stance_target
            target_abad_offset = torch.where(mode_yaw.unsqueeze(1), blended_yaw_abad, target_abad_offset)
        if yaw_hard_brake.any():
            target_abad_offset = torch.where(
                yaw_hard_brake.unsqueeze(1),
                target_abad_offset * yaw_hard_brake_scale,
                target_abad_offset,
            )

        target_abad_offset = target_abad_offset * action_warmup_scale.unsqueeze(1)
        target_abad_offset = target_abad_offset * self._abad_strength_scale_per_leg
        target_abad_offset = torch.nan_to_num(
            target_abad_offset,
            nan=0.0,
            posinf=self._abad_max_offset_rad,
            neginf=self._abad_min_offset_rad,
        )

        stage_abad_limit = float(
            self._get_stage_value(
                "stage_abad_pos_limit",
                getattr(self.cfg, "abad_pos_limit_rad", getattr(self.cfg, "abad_pos_limit", self._abad_pos_limit_rad)),
            )
        )
        stage_limit = max(stage_abad_limit, 0.0)
        lower_offset = max(self._abad_min_offset_rad, -stage_limit)
        upper_offset = min(self._abad_max_offset_rad, stage_limit)
        target_abad_offset = torch.clamp(
            target_abad_offset, min=lower_offset, max=upper_offset
        )
        target_abad_pos = abad_rest + target_abad_offset
        return torch.maximum(
            torch.minimum(target_abad_pos, abad_rest + self._abad_max_offset_rad),
            abad_rest + self._abad_min_offset_rad,
        )

    def _apply_sim2real_command_delay(
        self,
        requested_drive: torch.Tensor,
        requested_abad: torch.Tensor,
    ) -> None:
        """Apply the explicit profile delay to final actuator targets."""

        self._requested_target_drive_vel = requested_drive.clone()
        self._requested_target_abad_pos = requested_abad.clone()
        if self._sim2real_command_delay_steps:
            applied_drive, applied_abad, self._command_delay_cursor = advance_target_delay(
                self._drive_command_delay_history,
                self._abad_command_delay_history,
                self._command_delay_cursor,
                requested_drive,
                requested_abad,
            )
        else:
            applied_drive = requested_drive
            applied_abad = requested_abad
        mapped_abad = map_abad_targets(
            applied_abad,
            scale=self._sim2real_abad_target_scale,
            offset=self._sim2real_abad_target_offset,
            lower=(self._abad_rest_pos + self._abad_min_offset_rad).expand_as(applied_abad),
            upper=(self._abad_rest_pos + self._abad_max_offset_rad).expand_as(applied_abad),
        )
        self._target_drive_vel = applied_drive.clone()
        self._target_abad_pos = mapped_abad.clone()
        self.robot.set_joint_velocity_target(
            self._target_drive_vel, joint_ids=self._main_drive_indices
        )
        self.robot.set_joint_position_target(
            self._target_abad_pos, joint_ids=self._abad_indices
        )

    def _apply_action(self) -> None:
        """將策略輸出轉為關節控制（含 FWD/LAT/DIAG/YAW 模式 gating）。

        DirectRLEnv 在每個 physics substep 都會呼叫本方法（共 decimation 次）。
        目標計算（含時間累積的 LAT FSM / lateral CPG）只在第一個 substep 執行，
        其餘 substep 直接重寫入快取的目標，避免計時器以 decimation 倍速前進。
        """
        self._apply_explicit_torsion_spring()
        if getattr(self, "_action_targets_computed", False):
            self._apply_sim2real_command_delay(
                self._requested_target_drive_vel,
                self._requested_target_abad_pos,
            )
            return
        raw_drive_actions = self.actions[:, self._main_action_slice].clone()
        main_drive_pos = self.joint_pos[:, self._main_drive_indices]
        effective_pos = main_drive_pos * self._direction_multiplier
        leg_phase = torch.remainder(effective_pos, 2 * math.pi)
        
        # 命令模式解析
        mode_fwd, mode_lat, mode_diag, mode_yaw, mode_id = self._resolve_command_modes()
        self._mode_fwd = mode_fwd
        self._mode_lat = mode_lat
        self._mode_diag = mode_diag
        self._mode_yaw = mode_yaw
        self._mode_id = mode_id
        self._is_pure_lateral = mode_lat

        # 每回合前幾步動作暖機，避免 reset 後瞬間大動作導致翻倒
        warmup_steps = int(self._get_stage_value("stage_action_warmup_steps", 0))
        if warmup_steps > 0:
            action_warmup_scale = torch.clamp(
                (self.episode_length_buf.float() + 1.0) / float(warmup_steps),
                min=0.0,
                max=1.0,
            )
        else:
            action_warmup_scale = torch.ones(self.num_envs, device=self.device)
        self._action_warmup_scale = action_warmup_scale
        
        # 先做 action gating（硬限制）
        masked_drive_actions, masked_abad_actions = self._mask_actions_by_mode(mode_fwd, mode_lat)
        
        in_stance_phase = self._in_stance_phase(leg_phase)
        self._current_leg_in_stance = in_stance_phase
        self._contact_count = in_stance_phase.float().sum(dim=1)
        
        # 基礎速度：著地慢、擺動快
        base_velocity = torch.where(
            in_stance_phase,
            torch.full_like(leg_phase, self.stance_velocity),
            torch.full_like(leg_phase, self.swing_velocity),
        )

        # FWD/DIAG：以 CPG 相位鎖定建立 forward bias（穩定 forward gait）
        desired_phase = torch.remainder(
            self.gait_phase.unsqueeze(1) + self.leg_phase_offsets.unsqueeze(0),
            2 * math.pi,
        )
        # Keep stance/swing scheduling aligned with the original stable stage-1
        # angle-window definition used by full curriculum training.
        desired_in_stance = self._in_stance_phase(desired_phase)
        forward_base_velocity = torch.where(
            desired_in_stance,
            torch.full_like(desired_phase, self.stance_velocity),
            torch.full_like(desired_phase, self.swing_velocity),
        )
        phase_error = torch.atan2(
            torch.sin(leg_phase - desired_phase),
            torch.cos(leg_phase - desired_phase),
        )
        phase_lock_gain = getattr(self.cfg, "forward_phase_lock_gain", 1.2)
        phase_correction = torch.clamp(-phase_lock_gain * phase_error, min=-2.0, max=2.0)
        forward_profile = torch.where(
            (mode_fwd | mode_diag).unsqueeze(1),
            forward_base_velocity + phase_correction,
            torch.zeros_like(base_velocity),
        )

        cmd_vx = self.commands[:, 0]
        cmd_vy = self.commands[:, 1]
        cmd_wz = self.commands[:, 2]
        vx_ref = max(float(getattr(self.cfg, "drive_bias_vx_ref", 0.45)), 1e-3)
        wz_ref = max(float(getattr(self.cfg, "drive_bias_wz_ref", 1.00)), 1e-3)
        vx_norm = torch.clamp(cmd_vx / vx_ref, min=-1.0, max=1.0)
        wz_norm = torch.clamp(cmd_wz / wz_ref, min=-1.0, max=1.0)
        forward_bias_scale = float(
            self._get_stage_value("stage_forward_bias_scale", getattr(self.cfg, "forward_drive_action_scale", 1.0))
        )

        # Main-drive signed mapping: target = command bias + residual(policy)
        forward_bias_joint = forward_profile * self._direction_multiplier * vx_norm.unsqueeze(1) * forward_bias_scale

        # Yaw bias在「body-space」是左右反向，轉到 joint-space 後可允許反轉驅動。
        yaw_body_pattern = self._side_pattern(-1.0, 1.0)
        yaw_body_pattern = yaw_body_pattern * float(getattr(self.cfg, "yaw_body_pattern_sign", 1.0))
        yaw_drive_bias_scale = float(
            self._get_stage_value("stage_yaw_drive_bias_scale", getattr(self.cfg, "yaw_drive_bias_scale", 4.5))
        )
        # 用 phase gain 讓 yaw 也維持「stance 慢 / swing 快」節奏，降低掀翻風險。
        yaw_phase_gain = torch.where(
            desired_in_stance,
            torch.full_like(desired_phase, float(getattr(self.cfg, "stance_velocity_ratio", 0.15))),
            torch.full_like(desired_phase, float(getattr(self.cfg, "swing_velocity_ratio", 1.5))),
        )
        yaw_bias_body = yaw_body_pattern * (wz_norm.unsqueeze(1) * yaw_drive_bias_scale) * yaw_phase_gain
        yaw_bias_body = torch.where(mode_yaw.unsqueeze(1), yaw_bias_body, torch.zeros_like(yaw_bias_body))
        yaw_bias_joint = yaw_bias_body * self._direction_multiplier

        # Yaw safety gate: 在姿態過度傾斜時自動收斂旋轉驅動，避免「一起步就翻」
        gravity_alignment = torch.sum(self.projected_gravity * self.reference_projected_gravity, dim=1).clamp(-1.0, 1.0)
        roll_pitch_rms = torch.acos(gravity_alignment)
        tilt_limit = max(float(getattr(self.cfg, "yaw_stability_tilt_limit", 0.45)), 1e-3)
        yaw_safe_min = float(
            self._get_stage_value("stage_yaw_safe_min_scale", getattr(self.cfg, "yaw_safe_min_scale", 0.35))
        )
        yaw_safe_scale = torch.clamp(1.0 - roll_pitch_rms / tilt_limit, min=yaw_safe_min, max=1.0)
        yaw_safe_scale = torch.where(mode_yaw, yaw_safe_scale, torch.ones_like(yaw_safe_scale))
        yaw_bias_joint = yaw_bias_joint * yaw_safe_scale.unsqueeze(1)

        drive_vel_scale = float(self._get_stage_value("stage_drive_vel_scale", getattr(self.cfg, "main_drive_vel_scale", 8.0)))
        base_residual_scale = float(
            self._get_stage_value("stage_main_drive_residual_scale", getattr(self.cfg, "main_drive_residual_scale", 0.40))
        )
        forward_residual_scale = float(
            self._get_stage_value("stage_forward_policy_drive_residual_scale", base_residual_scale)
        )
        diag_residual_scale = float(
            self._get_stage_value("stage_diag_policy_drive_residual_scale", base_residual_scale)
        )
        yaw_residual_scale = float(
            self._get_stage_value("stage_yaw_policy_drive_residual_scale", base_residual_scale)
        )
        residual_scale_map = torch.full((self.num_envs, 1), base_residual_scale, device=self.device)
        residual_scale_map = torch.where(mode_fwd.unsqueeze(1), torch.full_like(residual_scale_map, forward_residual_scale), residual_scale_map)
        residual_scale_map = torch.where(mode_diag.unsqueeze(1), torch.full_like(residual_scale_map, diag_residual_scale), residual_scale_map)
        residual_scale_map = torch.where(mode_yaw.unsqueeze(1), torch.full_like(residual_scale_map, yaw_residual_scale), residual_scale_map)
        drive_residual = masked_drive_actions * drive_vel_scale * residual_scale_map
        drive_residual = torch.where(mode_yaw.unsqueeze(1), drive_residual * yaw_safe_scale.unsqueeze(1), drive_residual)
        # 保留前進穩定：限制 FWD 模式殘差不超過 forward bias 的固定比例，降低遺忘。
        forward_residual_cap_ratio = float(
            self._get_stage_value(
                "stage_forward_residual_cap_ratio",
                getattr(self.cfg, "forward_residual_cap_ratio", 0.22),
            )
        )
        if mode_fwd.any():
            forward_residual_cap = torch.clamp(
                torch.abs(forward_bias_joint) * forward_residual_cap_ratio,
                min=0.08,
            )
            drive_residual = torch.where(
                mode_fwd.unsqueeze(1),
                torch.clamp(drive_residual, min=-forward_residual_cap, max=forward_residual_cap),
                drive_residual,
            )

        target_drive_vel = (forward_bias_joint + yaw_bias_joint + drive_residual) * action_warmup_scale.unsqueeze(1)

        # Play/Eval 相容保護：舊版 checkpoint 在新版控制器下，純 forward 模式可能起步失穩。
        # 僅在 external_control 模式（play/eval 指令覆寫）時套用，訓練流程不受影響。
        play_forward_compat_enable = bool(getattr(self.cfg, "play_forward_compat_enable", False))
        play_forward_compat_only_external = bool(getattr(self.cfg, "play_forward_compat_only_external", True))
        allow_play_forward_compat = play_forward_compat_enable and (
            (not play_forward_compat_only_external) or bool(self.external_control)
        )
        if allow_play_forward_compat:
            pure_forward_mask = mode_fwd & (~mode_lat) & (~mode_diag) & (~mode_yaw)
            if pure_forward_mask.any():
                compat_bias_scale = float(getattr(self.cfg, "play_forward_compat_bias_scale", 1.00))
                compat_residual_scale = float(getattr(self.cfg, "play_forward_compat_residual_scale", 0.04))
                compat_residual_clip = float(getattr(self.cfg, "play_forward_compat_residual_clip", 0.30))

                compat_drive_bias = forward_profile * self._direction_multiplier * vx_norm.unsqueeze(1) * compat_bias_scale
                compat_drive_residual = torch.clamp(
                    masked_drive_actions, min=-compat_residual_clip, max=compat_residual_clip
                ) * drive_vel_scale * compat_residual_scale
                compat_target_drive_vel = (compat_drive_bias + compat_drive_residual) * action_warmup_scale.unsqueeze(1)
                target_drive_vel = torch.where(
                    pure_forward_mask.unsqueeze(1), compat_target_drive_vel, target_drive_vel
                )

        max_vel = max(self.swing_velocity * 1.5, drive_vel_scale * 1.5)
        target_drive_vel = torch.clamp(target_drive_vel, min=-max_vel, max=max_vel)

        # Yaw 專項硬保護：傾角超限時暫停旋轉驅動，優先保命
        yaw_hard_brake_tilt = float(
            self._get_stage_value("stage_yaw_hard_brake_tilt", max(tilt_limit * 1.10, 0.45))
        )
        yaw_hard_brake_scale = float(
            self._get_stage_value("stage_yaw_hard_brake_scale", 0.20)
        )
        yaw_hard_brake = mode_yaw & (roll_pitch_rms > yaw_hard_brake_tilt)
        if yaw_hard_brake.any():
            target_drive_vel = torch.where(
                yaw_hard_brake.unsqueeze(1),
                target_drive_vel * yaw_hard_brake_scale,
                target_drive_vel,
            )

        # 保存診斷
        self._base_velocity = (forward_bias_joint + yaw_bias_joint).clone()

        # LAT FSM: NORMAL(0) -> GO_TO_STAND(1) -> LATERAL_STEP(2)
        final_drive_vel = target_drive_vel.clone()
        dt_sim = self.cfg.sim.dt * self.cfg.decimation
        require_stand = getattr(self.cfg, "require_stand_before_lateral", True)
        lock_main_lateral = getattr(self.cfg, "lock_main_drive_in_lateral", True)
        soft_lock_enable = getattr(self.cfg, "lateral_soft_lock_enable", True)
        soft_lock_vel = float(
            self._get_stage_value("stage_lateral_soft_lock_velocity", getattr(self.cfg, "lateral_soft_lock_velocity", 0.8))
        )
        stand_timeout_s = float(getattr(self.cfg, "lateral_go_to_stand_timeout_s", 1.5))
        timeout_cooldown_steps = int(getattr(self.cfg, "lateral_timeout_cooldown_steps", 80))

        # 先衰減 timeout cooldown，離開側移模式時清零
        self._lateral_timeout_cooldown = torch.where(
            mode_lat,
            torch.clamp(self._lateral_timeout_cooldown - 1, min=0),
            torch.zeros_like(self._lateral_timeout_cooldown),
        )
        self._lateral_state_time = torch.where(
            mode_lat,
            self._lateral_state_time + dt_sim,
            torch.zeros_like(self._lateral_state_time),
        )

        if mode_lat.any():
            current_main_drive_pos = self.joint_pos[:, self._main_drive_indices]
            pos_error = current_main_drive_pos - self._main_drive_initial_pos
            pos_error = torch.atan2(torch.sin(pos_error), torch.cos(pos_error))
            pose_error = torch.abs(pos_error).max(dim=1).values
            self._stand_pose_error = torch.where(mode_lat, pose_error, torch.zeros_like(self._stand_pose_error))

            # ContactSensor 暫未可用：以「腿接近站姿」作為 grounded proxy
            contact_pose_tol = getattr(self.cfg, "lateral_contact_pose_tol", 0.18)
            contact_count = (torch.abs(pos_error) < contact_pose_tol).float().sum(dim=1)
            self._contact_count = torch.where(mode_lat, contact_count, self._contact_count)

            pos_threshold = getattr(self.cfg, "lateral_stand_pos_tol", 0.12)
            min_contact_count = min(
                float(getattr(self.cfg, "lateral_min_contact_count", float(self.num_main_drive_joints))),
                float(self.num_main_drive_joints),
            )
            all_legs_ready = (pose_error < pos_threshold) & (contact_count >= min_contact_count)

            # state 進出邏輯
            state = torch.where(mode_lat, self._lateral_fsm_state, torch.zeros_like(self._lateral_fsm_state))
            enter_go = mode_lat & (state == 0) & require_stand & (self._lateral_timeout_cooldown == 0)
            state = torch.where(enter_go, torch.ones_like(state), state)
            self._lateral_state_time = torch.where(enter_go, torch.zeros_like(self._lateral_state_time), self._lateral_state_time)

            if not require_stand:
                state = torch.where(mode_lat, torch.full_like(state, 2), state)

            go_mask = mode_lat & (state == 1)
            go_success = go_mask & all_legs_ready
            go_timeout = go_mask & (self._lateral_state_time > stand_timeout_s)
            state = torch.where(go_success, torch.full_like(state, 2), state)
            state = torch.where(go_timeout, torch.zeros_like(state), state)
            self._lateral_state_time = torch.where(
                go_success | go_timeout,
                torch.zeros_like(self._lateral_state_time),
                self._lateral_state_time,
            )
            self._lateral_timeout_cooldown = torch.where(
                go_timeout,
                torch.full_like(self._lateral_timeout_cooldown, timeout_cooldown_steps),
                self._lateral_timeout_cooldown,
            )

            self._lateral_fsm_state = state
            preparing_mask = mode_lat & (state == 1)
            ready_mask = mode_lat & (state == 2)
            self._is_lateral_preparing = preparing_mask
            self._is_lateral_mode = ready_mask
            self._lateral_ready = ready_mask

            # GO_TO_STAND：先把主驅動拉回站姿
            if preparing_mask.any():
                return_vel = torch.clamp(-3.0 * pos_error, min=-2.0, max=2.0)
                final_drive_vel = torch.where(preparing_mask.unsqueeze(1), return_vel, final_drive_vel)

            # LATERAL_STEP：主驅動 hard-lock 或 soft-lock（避免完全凍結）
            phase_inc = 2 * math.pi * self._lateral_gait_freq * dt_sim
            next_lateral_phase = (self._lateral_gait_phase + phase_inc) % (2 * math.pi)
            self._lateral_gait_phase = torch.where(ready_mask, next_lateral_phase, torch.zeros_like(self._lateral_gait_phase))
            if lock_main_lateral and ready_mask.any():
                if soft_lock_enable:
                    phase_with_offsets = self._lateral_gait_phase.unsqueeze(1) + self.leg_phase_offsets.unsqueeze(0)
                    clearance_wave = torch.sin(phase_with_offsets)
                    policy_residual_scale = float(
                        self._get_stage_value("stage_lateral_policy_drive_residual_scale", 0.0)
                    )
                    policy_residual_scale = min(max(policy_residual_scale, 0.0), 1.0)
                    soft_drive = soft_lock_vel * clearance_wave * self._direction_multiplier
                    soft_drive += policy_residual_scale * soft_lock_vel * raw_drive_actions * self._direction_multiplier
                    soft_drive = torch.clamp(soft_drive, min=-1.8 * soft_lock_vel, max=1.8 * soft_lock_vel)
                    final_drive_vel = torch.where(ready_mask.unsqueeze(1), soft_drive, final_drive_vel)
                else:
                    final_drive_vel = torch.where(ready_mask.unsqueeze(1), torch.zeros_like(final_drive_vel), final_drive_vel)

            if not hasattr(self, "_lateral_debug_counter"):
                self._lateral_debug_counter = 0
            self._lateral_debug_counter += 1
            if self._lateral_debug_counter % 500 == 1 and mode_lat[0]:
                state_name = ["NORMAL", "GO_TO_STAND", "LATERAL_STEP"][int(self._lateral_fsm_state[0].item())]
                print(
                    f"[側移模式] state={state_name}, t={self._lateral_state_time[0].item():.2f}s, "
                    f"pose_err={pose_error[0].item():.3f}, contact_count={contact_count[0].item():.0f}"
                )
        else:
            self._is_lateral_mode[:] = False
            self._is_lateral_preparing[:] = False
            self._lateral_ready[:] = False
            self._lateral_gait_phase[:] = 0.0
            self._lateral_fsm_state[:] = 0
            self._lateral_state_time[:] = 0.0
            self._lateral_timeout_cooldown[:] = 0
            self._stand_pose_error[:] = 0.0

        # Main-drive: policy/CPG/LAT-FSM target velocities, then final DR/safety clamp.
        final_drive_vel = self._compute_main_drive_targets(final_drive_vel, max_vel)
        # ABAD: policy controls rest-relative offsets; forward mode locks to rest.
        target_abad_pos = self._compute_abad_targets(
            abad_actions=masked_abad_actions,
            mode_fwd=mode_fwd,
            mode_diag=mode_diag,
            mode_yaw=mode_yaw,
            cmd_vy=cmd_vy,
            action_warmup_scale=action_warmup_scale,
            yaw_hard_brake=yaw_hard_brake,
            yaw_hard_brake_scale=yaw_hard_brake_scale,
        )
        self._apply_sim2real_command_delay(final_drive_vel, target_abad_pos)

        self._action_targets_computed = True

    def _get_observations(self) -> dict:
        """
        【計算觀測值】
        
        觀測值 = 機器人能「感知」到的所有資訊
        
        這就像機器人的「眼睛」和「感覺」：
        - 它知道自己在動還是靜止（速度）
        - 它知道自己有沒有傾斜（重力方向）
        - 它知道腿現在轉到哪裡（關節位置）
        - 它知道上一次做了什麼動作（用於預測）
        
        AI 神經網路會根據這些觀測值，決定下一步要怎麼做。
        
        返回：
            dict: 包含 "policy" 鍵的字典，值是觀測向量
        """
        # 先更新內部狀態（從模擬器讀取最新數據）
        self._update_state()

        # 讀取主驅動關節的位置和速度
        main_drive_pos = self.joint_pos[:, self._main_drive_indices]
        main_drive_vel = self.joint_vel[:, self._main_drive_indices]
        
        # 【為什麼用 sin/cos 表示旋轉位置？】
        # 
        # 問題：旋轉角度是「循環」的（0° = 360°）
        # 如果直接用角度值，神經網路會以為 0° 和 359° 差很遠，
        # 但其實它們只差 1°！
        # 
        # 解決方案：用 sin 和 cos 來表示
        # • sin(0°) = 0, cos(0°) = 1
        # • sin(359°) ≈ 0, cos(359°) ≈ 1  ← 很接近！
        # 
        # 這樣神經網路就能理解角度的「循環」性質了。
        main_drive_pos_sin = torch.sin(main_drive_pos)
        main_drive_pos_cos = torch.cos(main_drive_pos)
        
        # ABAD 關節狀態
        abad_pos = self.joint_pos[:, self._abad_indices]
        abad_vel = self.joint_vel[:, self._abad_indices]
        abad_pos_offset = abad_pos - self._abad_rest_pos.expand(self.num_envs, -1)

        # 構建觀測向量
        obs = torch.cat([
            self.base_lin_vel,                              # (3)
            self.base_ang_vel,                              # (3)
            self.projected_gravity,                         # (3)
            main_drive_pos_sin,                             # (6)
            main_drive_pos_cos,                             # (6)
            main_drive_vel / self.cfg.base_gait_angular_vel,  # (6) 正規化
            abad_pos_offset / self.cfg.abad_pos_scale,      # (6) rest-relative 正規化
            abad_vel,                                       # (6)
            self.commands,                                  # (3)
            torch.sin(self.gait_phase).unsqueeze(-1),       # (1)
            torch.cos(self.gait_phase).unsqueeze(-1),       # (1)
            self.last_actions,                              # (12)
        ], dim=-1)

        # Domain randomization：觀測噪音 + latency
        obs = self._apply_observation_domain_randomization(obs)

        obs = torch.nan_to_num(obs, nan=0.0, posinf=10.0, neginf=-10.0)
        obs = torch.clamp(obs, min=-100.0, max=100.0)

        self._append_policy_history(obs)
        history_obs = torch.clamp(self._get_history_observations(), min=-100.0, max=100.0)
        critic_obs = torch.clamp(self._get_privileged_observations(), min=-100.0, max=100.0)
        teacher_obs = torch.cat([obs, history_obs, critic_obs], dim=-1)
        teacher_obs = torch.clamp(torch.nan_to_num(teacher_obs, nan=0.0, posinf=10.0, neginf=-10.0), min=-100.0, max=100.0)

        return {
            "policy": obs,
            "history": history_obs,
            "critic": critic_obs,
            "teacher": teacher_obs,
        }

    def _update_state(self):
        """更新內部狀態"""
        # 關節狀態
        self.joint_pos = torch.nan_to_num(self.robot.data.joint_pos.clone(), nan=0.0)
        self.joint_vel = torch.nan_to_num(self.robot.data.joint_vel.clone(), nan=0.0)

        # 基座狀態
        root_quat = self.robot.data.root_quat_w
        root_lin_vel_w = self.robot.data.root_lin_vel_w
        root_ang_vel_w = self.robot.data.root_ang_vel_w

        self.base_lin_vel = torch.clamp(
            quat_apply_inverse(root_quat, root_lin_vel_w), min=-10.0, max=10.0
        )
        self.base_ang_vel = torch.clamp(
            quat_apply_inverse(root_quat, root_ang_vel_w), min=-10.0, max=10.0
        )
        
        self.base_lin_vel = torch.nan_to_num(self.base_lin_vel, nan=0.0)
        self.base_ang_vel = torch.nan_to_num(self.base_ang_vel, nan=0.0)

        # 投影重力
        self.projected_gravity = quat_apply_inverse(root_quat, self._gravity_vec_w)
        self.projected_gravity = torch.nan_to_num(self.projected_gravity, nan=0.0)

        # 更新步態相位
        dt = self.cfg.sim.dt * self.cfg.decimation
        self.gait_phase = (self.gait_phase + 2 * math.pi * self.cfg.base_gait_frequency * dt) % (2 * math.pi)
        
        # 更新速度命令 / curriculum stage
        self._update_commands()

        # Episode 內隨機推擠
        self._maybe_apply_random_pushes()

    def _compute_simplified_rewards(self) -> torch.Tensor:
        """簡化獎勵：命令追蹤 + 模式專屬 + forward tripod 結構。"""
        total_reward = torch.zeros(self.num_envs, device=self.device)
        
        scales = getattr(self.cfg, "v2_reward_scales", {
            "forward_progress": 5.0,
            "velocity_tracking": 4.0,
            "mode_specialization": 2.5,
            "axis_suppression": 1.5,
            "forward_prior_coherence": 1.0,
            "forward_prior_antiphase": 1.0,
            "forward_prior_duty": 0.9,
            "forward_prior_vel_ratio": 0.9,
            "forward_prior_overlap": 0.7,
            "height_maintain": 0.8,
            "leg_moving": 0.5,
            "stall_penalty": -2.0,
            "energy_per_distance": 0.001,
            "fall": -8.0,
            "lin_tracking_sigma": 0.30,
            "yaw_tracking_sigma": 0.35,
        })
        
        mode_fwd, mode_lat, mode_diag, mode_yaw, _ = self._resolve_command_modes()
        forward_mult = float(self._get_stage_value("stage_forward_reward_multiplier", 1.0))
        forward_gait_mult = float(self._get_stage_value("stage_forward_gait_reward_multiplier", 1.0))
        lateral_mult = float(self._get_stage_value("stage_lateral_reward_multiplier", 1.0))
        diag_mult = float(self._get_stage_value("stage_diag_reward_multiplier", 1.0))
        yaw_mult = float(self._get_stage_value("stage_yaw_reward_multiplier", 1.0))
        
        main_drive_pos = self.joint_pos[:, self._main_drive_indices]
        main_drive_vel = self.joint_vel[:, self._main_drive_indices]
        
        cmd_vx = self.commands[:, 0]
        cmd_vy = self.commands[:, 1]
        cmd_wz = self.commands[:, 2]
        
        actual_vx = self.base_lin_vel[:, 0]
        actual_vy = self.base_lin_vel[:, 1]
        actual_wz = self.base_ang_vel[:, 2]
        
        cmd_lin = self.commands[:, :2]
        actual_lin = self.base_lin_vel[:, :2]
        cmd_lin_speed = torch.linalg.norm(cmd_lin, dim=1)
        actual_lin_speed = torch.linalg.norm(actual_lin, dim=1)
        base_height = self.robot.data.root_pos_w[:, 2]
        # 用「相對 reference 的傾角」取代直接 roll/pitch，避免座標系偏置導致誤判。
        gravity_alignment = torch.sum(self.projected_gravity * self.reference_projected_gravity, dim=1).clamp(-1.0, 1.0)
        tilt_angle = torch.acos(gravity_alignment)
        roll_rms = tilt_angle
        pitch_rms = tilt_angle
        roll_pitch_rms = tilt_angle
        yaw_ref_for_slip = torch.clamp(torch.abs(cmd_wz), min=0.2)
        yaw_slip_cap = max(float(scales.get("yaw_slip_cap", 2.0)), 0.1)
        yaw_slip_proxy = torch.clamp(actual_lin_speed / yaw_ref_for_slip, min=0.0, max=yaw_slip_cap)
        body_tilt = 1.0 - gravity_alignment

        use_health_gate = bool(getattr(self.cfg, "gate_positive_rewards_when_unhealthy", False))
        if use_health_gate:
            gate_height_default = float(
                self._get_stage_value(
                    "stage_body_contact_height_threshold",
                    getattr(self.cfg, "body_contact_height_threshold", 0.08),
                )
            ) + 0.01
            gate_tilt_default = float(
                self._get_stage_value(
                    "stage_body_contact_tilt_threshold",
                    getattr(self.cfg, "body_contact_tilt_threshold", getattr(self.cfg, "max_tilt_magnitude", 1.55)),
                )
            ) * 0.90
            gate_height = float(getattr(self.cfg, "reward_gate_min_base_height", gate_height_default))
            gate_tilt = float(getattr(self.cfg, "reward_gate_max_body_tilt", gate_tilt_default))
            healthy_gate = ((base_height > gate_height) & (body_tilt < gate_tilt)).float()
        else:
            healthy_gate = torch.ones(self.num_envs, device=self.device)

        self._roll_rms = roll_rms
        self._pitch_rms = pitch_rms
        self._yaw_slip_proxy = yaw_slip_proxy
        
        lin_eps = getattr(self.cfg, "mode_lin_zero_thresh", 0.08)
        yaw_eps = getattr(self.cfg, "mode_yaw_zero_thresh", 0.10)
        
        cmd_vx_sign = torch.where(torch.abs(cmd_vx) > lin_eps, torch.sign(cmd_vx), torch.zeros_like(cmd_vx))
        cmd_vy_sign = torch.where(torch.abs(cmd_vy) > lin_eps, torch.sign(cmd_vy), torch.zeros_like(cmd_vy))
        cmd_wz_sign = torch.where(torch.abs(cmd_wz) > yaw_eps, torch.sign(cmd_wz), torch.zeros_like(cmd_wz))
        
        safe_cmd_lin_speed = torch.clamp(cmd_lin_speed, min=1e-5)
        cmd_dir = cmd_lin / safe_cmd_lin_speed.unsqueeze(1)
        
        # R1: 沿命令方向的移動進度
        lin_progress = torch.sum(actual_lin * cmd_dir, dim=1)
        lin_progress = torch.where(cmd_lin_speed > lin_eps, lin_progress, torch.zeros_like(lin_progress))
        cross_track_error = torch.abs(actual_lin[:, 0] * cmd_dir[:, 1] - actual_lin[:, 1] * cmd_dir[:, 0])
        cross_track_error = torch.where(cmd_lin_speed > lin_eps, cross_track_error, torch.zeros_like(cross_track_error))
        backward_slip = torch.clamp(-lin_progress, min=0.0)
        rew_forward = (
            lin_progress
            - 0.5 * cross_track_error
            - 1.0 * backward_slip
        ) * scales.get("forward_progress", 5.0)
        rew_forward = torch.where(mode_fwd, rew_forward * forward_mult, rew_forward)
        rew_forward = rew_forward * healthy_gate
        total_reward += rew_forward
        
        # R2: 速度追蹤
        lin_sigma = max(scales.get("lin_tracking_sigma", 0.30), 1e-3)
        yaw_sigma = max(scales.get("yaw_tracking_sigma", 0.35), 1e-3)
        
        vel_error_x = torch.abs(cmd_vx - actual_vx)
        vel_error_y = torch.abs(cmd_vy - actual_vy)
        wz_error = torch.abs(cmd_wz - actual_wz)
        
        tracking_x = torch.exp(-torch.square(vel_error_x / lin_sigma))
        tracking_y = torch.exp(-torch.square(vel_error_y / lin_sigma))
        tracking_wz = torch.exp(-torch.square(wz_error / yaw_sigma))
        
        lin_weight_x = torch.abs(cmd_vx) / (safe_cmd_lin_speed + 1e-5)
        lin_weight_y = torch.abs(cmd_vy) / (safe_cmd_lin_speed + 1e-5)
        lin_tracking_reward = tracking_x * lin_weight_x + tracking_y * lin_weight_y
        lin_stop_reward = torch.exp(-torch.square(actual_lin_speed / lin_sigma))
        lin_tracking_reward = torch.where(cmd_lin_speed > lin_eps, lin_tracking_reward, lin_stop_reward)
        
        yaw_stop_reward = torch.exp(-torch.square(actual_wz / yaw_sigma))
        yaw_tracking_reward = torch.where(torch.abs(cmd_wz) > yaw_eps, tracking_wz, yaw_stop_reward)
        
        rew_tracking = (lin_tracking_reward + yaw_tracking_reward) * scales.get("velocity_tracking", 4.0)
        rew_tracking = torch.where(mode_fwd, rew_tracking * forward_mult, rew_tracking)
        rew_tracking = rew_tracking * healthy_gate
        total_reward += rew_tracking
        
        # R3: 模式專屬 shaping（LAT / YAW / DIAG）
        signed_vx = cmd_vx_sign * actual_vx
        signed_vy = cmd_vy_sign * actual_vy
        signed_wz = cmd_wz_sign * actual_wz
        
        rew_mode = torch.zeros(self.num_envs, device=self.device)
        lateral_mode_reward = signed_vy - 0.8 * torch.abs(actual_vx) - 0.3 * torch.abs(actual_wz)
        rew_mode += torch.where(mode_lat, lateral_mode_reward * lateral_mult, torch.zeros_like(lateral_mode_reward))
        
        rotation_mode_reward = signed_wz - 0.7 * actual_lin_speed
        rew_mode += torch.where(mode_yaw, rotation_mode_reward * yaw_mult, torch.zeros_like(rotation_mode_reward))
        
        cmd_ratio = torch.abs(cmd_vy) / (torch.abs(cmd_vx) + 1e-5)
        actual_ratio = torch.abs(actual_vy) / (torch.abs(actual_vx) + 1e-5)
        ratio_match = torch.exp(-2.0 * torch.abs(actual_ratio - cmd_ratio))
        diag_vx_ok = (cmd_vx_sign * actual_vx) > 0.0
        diag_vy_ok = (cmd_vy_sign * actual_vy) > 0.0
        diag_sign_score = 0.5 * (diag_vx_ok.float() + diag_vy_ok.float())
        diag_sign_bonus = diag_sign_score * scales.get("diag_sign_bonus", 1.2)
        diag_wrong_sign_penalty = (1.0 - diag_sign_score) * scales.get("diag_wrong_sign_penalty", 2.0)
        diagonal_reward = (
            torch.clamp(lin_progress, min=0.0) * ratio_match
            + diag_sign_bonus
            - diag_wrong_sign_penalty
            - 0.5 * torch.clamp(-signed_vy, min=0.0)
        )
        rew_mode += torch.where(mode_diag, diagonal_reward * diag_mult, torch.zeros_like(diagonal_reward))
        
        rew_mode = rew_mode * scales.get("mode_specialization", 2.5)
        rew_mode = rew_mode * healthy_gate
        total_reward += rew_mode

        rew_diag_sign = torch.where(
            mode_diag,
            (diag_sign_bonus - diag_wrong_sign_penalty) * diag_mult,
            torch.zeros_like(diag_sign_bonus),
        )
        rew_diag_sign = rew_diag_sign * healthy_gate
        total_reward += rew_diag_sign

        # 斜向速度協同：同時推進 vx 和 vy，避免只學「半邊斜走」
        diag_pos_vx = torch.clamp(cmd_vx_sign * actual_vx, min=0.0)
        diag_pos_vy = torch.clamp(cmd_vy_sign * actual_vy, min=0.0)
        diag_norm_vx = diag_pos_vx / torch.clamp(torch.abs(cmd_vx), min=0.05)
        diag_norm_vy = diag_pos_vy / torch.clamp(torch.abs(cmd_vy), min=0.05)
        diag_balanced_speed = torch.minimum(diag_norm_vx, diag_norm_vy)
        rew_diag_speed = torch.where(
            mode_diag,
            torch.clamp(diag_balanced_speed, min=0.0, max=1.5) * scales.get("diag_speed_bonus", 2.6) * diag_mult,
            torch.zeros_like(diag_balanced_speed),
        )
        rew_diag_speed = rew_diag_speed * healthy_gate
        total_reward += rew_diag_speed

        # R3.1: 側移 soft-lock（主驅動越大懲罰越重，避免 lateral 靠主驅動亂轉）
        lateral_drive_mag = torch.abs(main_drive_vel).mean(dim=1)
        rew_lateral_soft_lock = torch.where(
            mode_lat,
            -lateral_drive_mag * scales.get("lateral_drive_soft_penalty", 1.5),
            torch.zeros_like(lateral_drive_mag),
        )
        total_reward += rew_lateral_soft_lock

        # R3.1b: 側移速度不足懲罰（避免「有側移命令但幾乎原地不動」）
        lateral_target_ratio = max(
            float(self._get_stage_value("stage_lateral_speed_target_ratio", scales.get("lateral_speed_target_ratio", 0.70))),
            0.0,
        )
        lateral_target_speed = lateral_target_ratio * torch.abs(cmd_vy)
        lateral_achieved = torch.clamp(signed_vy, min=0.0)
        lateral_deficit = torch.relu(lateral_target_speed - lateral_achieved)
        rew_lateral_speed_deficit = torch.where(
            mode_lat,
            -lateral_deficit * scales.get("lateral_speed_deficit_penalty", 3.0) * lateral_mult,
            torch.zeros_like(lateral_deficit),
        )
        total_reward += rew_lateral_speed_deficit

        lateral_ratio = lateral_achieved / torch.clamp(torch.abs(cmd_vy), min=0.05)
        lateral_speed_bonus = torch.clamp(lateral_ratio, min=0.0, max=1.5)
        rew_lateral_speed_bonus = torch.where(
            mode_lat,
            lateral_speed_bonus * scales.get("lateral_speed_bonus", 2.5) * lateral_mult,
            torch.zeros_like(lateral_speed_bonus),
        )
        rew_lateral_speed_bonus = rew_lateral_speed_bonus * healthy_gate
        total_reward += rew_lateral_speed_bonus

        # R3.2: Yaw 專項（追蹤 + 穩定 + 防作弊抬升）
        yaw_track_bonus = torch.where(
            mode_yaw,
            tracking_wz * scales.get("yaw_mode_track_bonus", 2.0),
            torch.zeros_like(tracking_wz),
        )
        yaw_target_height = float(scales.get("yaw_target_base_height", scales.get("target_base_height", self._reward_target_base_height)))
        yaw_stability_penalty = torch.where(
            mode_yaw,
            (
                roll_pitch_rms * scales.get("yaw_roll_pitch_penalty", 3.0)
                + torch.abs(base_height - yaw_target_height) * scales.get("yaw_height_penalty", 1.5)
                + yaw_slip_proxy * scales.get("yaw_slip_penalty", 1.0)
            ),
            torch.zeros_like(roll_pitch_rms),
        )
        yaw_tilt_thresh = scales.get("yaw_cheat_tilt_thresh", 0.30)
        yaw_min_wz = scales.get("yaw_cheat_min_wz", 0.40)
        yaw_cheat_penalty = torch.where(
            mode_yaw,
            torch.relu(roll_pitch_rms - yaw_tilt_thresh)
            * torch.relu(yaw_min_wz - torch.abs(actual_wz))
            * scales.get("yaw_cheat_penalty", 4.0),
            torch.zeros_like(roll_pitch_rms),
        )
        rew_yaw_track = yaw_track_bonus
        rew_yaw_stability = -yaw_stability_penalty
        rew_yaw_cheat = -yaw_cheat_penalty
        yaw_ratio = torch.abs(actual_wz) / torch.clamp(torch.abs(cmd_wz), min=0.10)
        rew_yaw_spin = torch.where(
            mode_yaw,
            torch.clamp(yaw_ratio, min=0.0, max=1.8) * scales.get("yaw_spin_bonus", 3.0) * yaw_mult,
            torch.zeros_like(yaw_ratio),
        )
        rew_yaw_track = rew_yaw_track * yaw_mult
        rew_yaw_stability = rew_yaw_stability * yaw_mult
        rew_yaw_cheat = rew_yaw_cheat * yaw_mult
        rew_yaw_track = rew_yaw_track * healthy_gate
        rew_yaw_spin = rew_yaw_spin * healthy_gate
        total_reward += rew_yaw_track + rew_yaw_stability + rew_yaw_cheat + rew_yaw_spin
        
        # R3.5: Forward gait prior（僅 FWD mode）
        effective_pos = main_drive_pos * self._direction_multiplier
        leg_phase = torch.remainder(effective_pos, 2 * math.pi)
        forward_terms = self._compute_forward_gait_prior_terms(leg_phase, main_drive_vel, mode_fwd)
        rew_forward_prior_coherence = forward_terms["coherence"] * scales.get("forward_prior_coherence", 1.0)
        rew_forward_prior_antiphase = forward_terms["antiphase"] * scales.get("forward_prior_antiphase", 1.0)
        rew_forward_prior_duty = forward_terms["duty"] * scales.get("forward_prior_duty", 0.9)
        rew_forward_prior_vel_ratio = forward_terms["vel_ratio"] * scales.get("forward_prior_vel_ratio", 0.9)
        rew_forward_prior_overlap = forward_terms["overlap"] * scales.get("forward_prior_overlap", 0.7)
        rew_forward_gait = (
            rew_forward_prior_coherence
            + rew_forward_prior_antiphase
            + rew_forward_prior_duty
            + rew_forward_prior_vel_ratio
            + rew_forward_prior_overlap
        )
        rew_forward_gait = rew_forward_gait * forward_gait_mult
        rew_forward_gait = rew_forward_gait * healthy_gate
        total_reward += rew_forward_gait
        stance_count = forward_terms["stance_count"]
        phase_diff = forward_terms["phase_diff"]
        
        # R4: 未命令軸抑制
        no_cmd_axis_penalty = (
            torch.where(torch.abs(cmd_vx) <= lin_eps, torch.abs(actual_vx), torch.zeros_like(actual_vx))
            + torch.where(torch.abs(cmd_vy) <= lin_eps, torch.abs(actual_vy), torch.zeros_like(actual_vy))
            + 0.5 * torch.where(torch.abs(cmd_wz) <= yaw_eps, torch.abs(actual_wz), torch.zeros_like(actual_wz))
        )
        rew_axis_suppression = -no_cmd_axis_penalty * scales.get("axis_suppression", 1.5)
        total_reward += rew_axis_suppression
        
        # R5: 高度
        target_height = float(scales.get("target_base_height", self._reward_target_base_height))
        height_sigma = max(float(scales.get("height_sigma", 0.06)), 1e-3)
        height_track = torch.exp(-torch.square((base_height - target_height) / height_sigma))
        low_height_penalty = torch.relu(target_height - base_height) * scales.get("height_low_penalty", 2.0)
        rew_height = height_track * scales.get("height_maintain", 0.8) - low_height_penalty
        total_reward += rew_height
        
        # R6: 腿轉動（防消極）
        leg_speed = torch.abs(main_drive_vel * self._direction_multiplier).mean(dim=1)
        cmd_activity = torch.sqrt(cmd_vx ** 2 + cmd_vy ** 2 + 0.25 * cmd_wz ** 2)
        cmd_gate = torch.clamp(cmd_activity / 0.15, min=0.0, max=1.0)
        motion_alignment = torch.where(
            cmd_lin_speed > lin_eps,
            torch.clamp(lin_progress, min=0.0, max=1.0),
            torch.clamp(signed_wz, min=0.0, max=1.0),
        )
        rew_leg_moving = (
            torch.clamp(leg_speed, max=5.0)
            * cmd_gate
            * (0.3 + 0.7 * motion_alignment)
            * scales.get("leg_moving", 0.5)
        )
        rew_leg_moving = rew_leg_moving * healthy_gate
        total_reward += rew_leg_moving
        
        # R7: 有命令卻不動
        target_activity = cmd_lin_speed + 0.5 * torch.abs(cmd_wz)
        achieved_activity = torch.where(
            cmd_lin_speed > lin_eps,
            torch.clamp(lin_progress, min=0.0),
            torch.abs(actual_wz) * 0.5,
        )
        is_stalled = (target_activity > 0.1) & (achieved_activity < 0.03)
        rew_stall = is_stalled.float() * scales.get("stall_penalty", -2.0)
        total_reward += rew_stall
        
        # Deprecated action smoothness reward, not used in total reward.
        rew_smooth = torch.zeros(self.num_envs, device=self.device)

        # Single active energy reward: energy consumed per positive commanded-direction distance.
        abad_vel = self.joint_vel[:, self._abad_indices]
        energy_terms = self._compute_energy_per_distance_reward(
            main_drive_vel=main_drive_vel,
            abad_vel=abad_vel,
            actual_lin=actual_lin,
            cmd_lin=cmd_lin,
            healthy_gate=healthy_gate,
            scales=scales,
        )
        rew_energy_per_distance = energy_terms["reward"]
        energy_cost = energy_terms["energy_cost"]
        progress_distance = energy_terms["progress_distance"]
        energy_per_distance = energy_terms["energy_per_distance"]
        total_reward += rew_energy_per_distance
        damper_pos_error, damper_vel_rms, damper_pos_mean = self._compute_damper_diagnostics()
        spring_diag = self._compute_torsion_spring_diagnostics()
        (
            abad_target_max_abs,
            abad_pos_max_abs,
            abad_pos_limit_violation,
            abad_forward_lock_error,
        ) = self._compute_abad_limit_diagnostics(mode_fwd)

        # R9: 倒地懲罰（與終止判斷解耦）
        # 注意：roll/pitch 在不同初始姿態下可能帶固定偏置，不適合直接當 terminate 依據。
        # 這裡改用 body_tilt + base_height 當「是否倒地」主條件，避免一出生就被誤判。
        fall_height_threshold = float(
            self._get_stage_value("stage_fall_height_threshold", float(scales.get("fall_height_threshold", 0.10)))
        )
        fall_tilt_threshold = float(
            self._get_stage_value(
                "stage_fall_tilt_threshold",
                float(scales.get("fall_tilt_threshold", getattr(self.cfg, "max_tilt_magnitude", 1.55))),
            )
        )
        is_fallen = (base_height < fall_height_threshold) | (body_tilt > fall_tilt_threshold)
        rew_fall = is_fallen.float() * scales.get("fall", -8.0)
        total_reward += rew_fall

        # body_contact 提供 _get_dones() 使用，門檻獨立於 fall reward
        body_contact_height_threshold = float(
            self._get_stage_value("stage_body_contact_height_threshold", getattr(self.cfg, "body_contact_height_threshold", 0.08))
        )
        if self._curriculum_stage == 1:
            body_contact_height_threshold = float(
                getattr(self.cfg, "stage1_body_contact_height_threshold", body_contact_height_threshold)
            )
        body_contact_tilt_threshold = float(
            self._get_stage_value(
                "stage_body_contact_tilt_threshold",
                getattr(self.cfg, "body_contact_tilt_threshold", getattr(self.cfg, "max_tilt_magnitude", 1.55)),
            )
        )
        self._body_contact = (base_height < body_contact_height_threshold) | (body_tilt > body_contact_tilt_threshold)
        self._body_tilt = body_tilt
        
        total_reward = torch.nan_to_num(total_reward, nan=0.0, posinf=20.0, neginf=-20.0)

        main_drive_target_vel_mean = torch.abs(self._target_drive_vel).mean(dim=1)
        main_drive_vel_mean = torch.abs(main_drive_vel).mean(dim=1)
        main_drive_vel_error = torch.abs(main_drive_vel - self._target_drive_vel).mean(dim=1)
        action_nan_count = getattr(
            self,
            "_action_nan_count",
            torch.zeros(self.num_envs, device=self.device),
        )
        
        self.episode_sums["rew_forward"] += rew_forward
        self.episode_sums["rew_tracking"] += rew_tracking
        self.episode_sums["rew_mode"] += rew_mode
        self.episode_sums["rew_forward_gait"] += rew_forward_gait
        self.episode_sums["rew_forward_prior_coherence"] += rew_forward_prior_coherence
        self.episode_sums["rew_forward_prior_antiphase"] += rew_forward_prior_antiphase
        self.episode_sums["rew_forward_prior_duty"] += rew_forward_prior_duty
        self.episode_sums["rew_forward_prior_vel_ratio"] += rew_forward_prior_vel_ratio
        self.episode_sums["rew_forward_prior_overlap"] += rew_forward_prior_overlap
        self.episode_sums["rew_axis_suppression"] += rew_axis_suppression
        self.episode_sums["rew_lateral_soft_lock"] += rew_lateral_soft_lock
        self.episode_sums["rew_lateral_speed_deficit"] += rew_lateral_speed_deficit
        self.episode_sums["rew_lateral_speed_bonus"] += rew_lateral_speed_bonus
        self.episode_sums["rew_diag_sign"] += rew_diag_sign
        self.episode_sums["rew_diag_speed"] += rew_diag_speed
        self.episode_sums["rew_yaw_track"] += rew_yaw_track
        self.episode_sums["rew_yaw_stability"] += rew_yaw_stability
        self.episode_sums["rew_yaw_cheat"] += rew_yaw_cheat
        self.episode_sums["rew_yaw_spin"] += rew_yaw_spin
        self.episode_sums["rew_height"] += rew_height
        self.episode_sums["rew_leg_moving"] += rew_leg_moving
        self.episode_sums["rew_stall"] += rew_stall
        self.episode_sums["rew_smooth"] += rew_smooth
        self.episode_sums["rew_fall"] += rew_fall
        # Single active energy reward episode sums
        self.episode_sums["rew_energy_per_distance"] += rew_energy_per_distance

        self.episode_sums["diag_forward_vel"] += actual_vx
        self.episode_sums["diag_lateral_vel"] += actual_vy
        self.episode_sums["diag_cmd_vx"] += cmd_vx
        self.episode_sums["diag_cmd_vy"] += cmd_vy
        self.episode_sums["diag_cmd_wz"] += cmd_wz
        self.episode_sums["diag_actual_wz"] += actual_wz
        self.episode_sums["diag_wz_error"] += wz_error
        self.episode_sums["diag_main_drive_target_vel_mean"] += main_drive_target_vel_mean
        self.episode_sums["diag_main_drive_vel_mean"] += main_drive_vel_mean
        self.episode_sums["diag_main_drive_vel_error"] += main_drive_vel_error
        self.episode_sums["diag_energy_cost"] += energy_cost
        self.episode_sums["diag_progress_distance"] += progress_distance
        self.episode_sums["diag_energy_per_distance"] += energy_per_distance
        self.episode_sums["diag_damper_pos_error"] += damper_pos_error
        self.episode_sums["diag_damper_vel_rms"] += damper_vel_rms
        self.episode_sums["diag_damper_pos_mean"] += damper_pos_mean
        self.episode_sums["diag_spring_deflection_mean"] += spring_diag["deflection_mean"]
        self.episode_sums["diag_spring_torque_rms"] += spring_diag["torque_rms"]
        self.episode_sums["diag_spring_energy"] += spring_diag["energy"]
        self.episode_sums["diag_spring_power"] += spring_diag["power"]
        self.episode_sums["diag_spring_passivity_residual"] += spring_diag[
            "passivity_residual"
        ]
        self.episode_sums["diag_spring_unwrap_ambiguous"] += spring_diag[
            "unwrap_ambiguous"
        ]
        self.episode_sums["diag_abad_target_max_abs"] += abad_target_max_abs
        self.episode_sums["diag_abad_pos_max_abs"] += abad_pos_max_abs
        self.episode_sums["diag_abad_pos_limit_violation"] += abad_pos_limit_violation
        self.episode_sums["diag_abad_forward_lock_error"] += abad_forward_lock_error
        lin_vel_error = torch.linalg.norm(cmd_lin - actual_lin, dim=1)
        self.episode_sums["diag_vel_error"] += lin_vel_error
        self.episode_sums["diag_base_height"] += base_height
        self.episode_sums["diag_tilt"] += body_tilt
        self.episode_sums["diag_leg_speed"] += leg_speed
        self.episode_sums["diag_stance_count"] += stance_count
        self.episode_sums["diag_phase_diff"] += phase_diff
        self.episode_sums["diag_forward_duty_ema"] += self._forward_stance_frac_ema
        self.episode_sums["diag_forward_vel_ratio_proxy"] += self._forward_vel_ratio_proxy
        self.episode_sums["diag_forward_transition_weight"] += self._forward_transition_weight
        self.episode_sums["diag_mode_id"] += self._mode_id.float()
        self.episode_sums["diag_contact_count"] += self._contact_count
        self.episode_sums["diag_pose_error"] += self._stand_pose_error
        self.episode_sums["diag_lateral_fsm_state"] += self._lateral_fsm_state.float()
        self.episode_sums["diag_lateral_time_in_state"] += self._lateral_state_time
        self.episode_sums["diag_masked_action_norm_main"] += self._masked_action_norm_main
        self.episode_sums["diag_masked_action_norm_abad"] += self._masked_action_norm_abad
        self.episode_sums["diag_roll_rms"] += self._roll_rms
        self.episode_sums["diag_pitch_rms"] += self._pitch_rms
        self.episode_sums["diag_yaw_slip_proxy"] += self._yaw_slip_proxy
        self.episode_sums["diag_curriculum_stage"] += self._dr_stage_id
        self.episode_sums["diag_dr_mass_scale"] += self._mass_scale
        self.episode_sums["diag_dr_friction_scale"] += self._friction_scale
        self.episode_sums["diag_dr_main_strength"] += self._main_strength_scale
        self.episode_sums["diag_dr_abad_strength"] += self._abad_strength_scale
        self.episode_sums["diag_fault_active"] += self._fault_mask.any(dim=1).float()
        self.episode_sums["diag_fault_strength"] += self._fault_strength_scale.min(dim=1).values
        self.episode_sums["diag_obs_latency_steps"] += self._obs_latency_steps.float()
        self.episode_sums["diag_push_events"] += self._push_events_step
        self.episode_sums["diag_terrain_level"] += self._terrain_level
        self.episode_sums["diag_action_warmup"] += self._action_warmup_scale
        self.episode_sums["diag_action_nan_count"] += action_nan_count

        self.last_main_drive_vel = main_drive_vel.clone()
        return total_reward


    def _get_rewards(self) -> torch.Tensor:
        """
        =================================================================
        【獎勵函數】強化學習的核心！！
        =================================================================
        
        根據 use_simplified_rewards 配置選擇：
        - True: 使用簡化的 8 項核心獎勵
        - False: 使用完整的 50+ 項獎勵（向後相容）
        """
        # ★★★ 簡化模式 ★★★
        if self._use_simplified_rewards:
            return self._compute_simplified_rewards()
        
        # ★★★ 完整模式（向後相容）★★★
        # 初始化總獎勵（所有環境都從 0 開始累加）
        total_reward = torch.zeros(self.num_envs, device=self.device)
        dt = self.step_dt  # 時間步長（用於把獎勵縮放到正確的量級）


        # =================================================================
        # 【獲取當前狀態】
        # =================================================================
        # 讀取各種關節和機身的狀態，用於計算獎勵
        
        # 主驅動關節的速度和位置
        main_drive_vel = self.joint_vel[:, self._main_drive_indices]  # 形狀 [環境數, 6]
        main_drive_pos = self.joint_pos[:, self._main_drive_indices]  # 形狀 [環境數, 6]
        
        # ABAD 關節的位置和速度
        abad_pos = self.joint_pos[:, self._abad_indices]  # 形狀 [環境數, 6]
        abad_vel = self.joint_vel[:, self._abad_indices]  # 形狀 [環境數, 6]
        
        # 獲取左右兩側的 ABAD 位置（用於旋轉和側移獎勵）。
        abad_right_mean = self._mean_for_leg_indices(abad_pos, self._right_leg_indices)
        abad_left_mean = self._mean_for_leg_indices(abad_pos, self._left_leg_indices)
        
        # 【目標速度命令】（這是 AI 要追蹤的目標）
        cmd_vx = self.commands[:, 0]  # 目標前進速度（正 = 前，負 = 後）
        cmd_vy = self.commands[:, 1]  # 目標側向速度（正 = 左，負 = 右）
        cmd_wz = self.commands[:, 2]  # 目標旋轉速度（正 = 逆時針，負 = 順時針）
        
        # 【實際速度】（機器人現在的速度）
        # 注意：這是「本體座標系」，意思是從機器人自己的角度看
        actual_vx = self.base_lin_vel[:, 0]  # 實際前後速度
        actual_vy = self.base_lin_vel[:, 1]  # 實際左右速度
        actual_vz = self.base_lin_vel[:, 2]  # 實際上下速度（理想情況應該 ≈ 0）
        actual_wz = self.base_ang_vel[:, 2]  # 實際旋轉速度
        
        # 【任務需求強度 S】
        # 這個數值表示「當前命令有多複雜」
        # • 純直走：S ≈ 0（不需要側移或旋轉）
        # • 側移 + 旋轉：S 很大（需要 ABAD 關節幫忙）
        S = torch.abs(cmd_vy) + 0.5 * torch.abs(cmd_wz)
        S0 = 0.3  # 歸一化閾值（超過這個值就算「複雜任務」）

        # =================================================================
        # G1: 速度追蹤獎勵（核心獎勵！）
        # =================================================================
        # 目標：讓機器人學會「聽命令」
        # 方法：命令速度和實際速度越接近，獎勵越高
        # 
        # 使用 exp（指數函數）映射的好處：
        # • 誤差 = 0 時，獎勵 = 1（完美！）
        # • 誤差越大，獎勵快速下降趨近 0
        # 這樣可以讓 AI 很清楚地知道「越準確越好」

        # 獲取 tracking_sigma 參數（預設 0.25，來自 legged_gym）
        tracking_sigma = getattr(self.cfg, 'tracking_sigma', 0.25)

        # G1.1 線速度追蹤（前後 + 左右）
        # 計算 XY 方向的速度誤差平方和
        lin_vel_error = torch.sum(
            torch.square(self.commands[:, :2] - self.base_lin_vel[:, :2]), dim=1
        )
        # 公式：獎勵 = exp(-誤差² / sigma)
        # 當誤差 = 0 時，獎勵 = 1
        # sigma 控制衰減速度
        lin_vel_error_mapped = torch.exp(-lin_vel_error / tracking_sigma)
        rew_track_lin_vel = lin_vel_error_mapped * self.cfg.rew_scale_track_lin_vel * dt
        if self._is_reward_enabled("track_lin_vel"):
            total_reward += rew_track_lin_vel

        # G1.2 角速度追蹤（旋轉）
        # 計算旋轉速度的誤差
        yaw_rate_error = torch.square(cmd_wz - actual_wz)
        yaw_rate_error_mapped = torch.exp(-yaw_rate_error / tracking_sigma)
        rew_track_ang_vel = yaw_rate_error_mapped * self.cfg.rew_scale_track_ang_vel * dt
        if self._is_reward_enabled("track_ang_vel"):
            total_reward += rew_track_ang_vel
        
        # ★★★ G1.3 新增：旋轉專用獎勵（用戶說旋轉太慢）★★★
        # 判斷是否為純旋轉模式：只有旋轉命令，沒有線速度
        is_pure_rotation = (
            (torch.abs(cmd_vx) < 0.05) &
            (torch.abs(cmd_vy) < 0.05) &
            (torch.abs(cmd_wz) > 0.2)
        )
        
        # G1.3.1 旋轉速度不足懲罰
        # 如果命令要求旋轉但實際旋轉太慢，大懲罰
        rotation_speed_ratio = torch.abs(actual_wz) / (torch.abs(cmd_wz) + 0.01)
        rotation_too_slow = (rotation_speed_ratio < 0.5) & is_pure_rotation
        rew_rotation_slow_penalty = rotation_too_slow.float() * getattr(self.cfg, 'rew_scale_rotation_slow_penalty', -2.0) * dt
        if self._is_reward_enabled("rotation_slow_penalty"):  # 簡化模式下禁用
            total_reward += rew_rotation_slow_penalty
        
        # G1.3.2 旋轉時 ABAD 輔助獎勵
        # 原地旋轉時，用 ABAD 可以幫助產生旋轉力矩
        # 旋轉方向與 ABAD 配置應該一致
        # cmd_wz > 0 (逆時針)：右側 ABAD 外展，左側 ABAD 內收
        # cmd_wz < 0 (順時針)：右側 ABAD 內收，左側 ABAD 外展
        abad_for_rotation = (abad_right_mean - abad_left_mean) * torch.sign(cmd_wz)
        rew_rotation_abad_assist = torch.where(
            is_pure_rotation & (abad_for_rotation > 0.05),
            abad_for_rotation * getattr(self.cfg, 'rew_scale_rotation_abad_assist', 2.0),
            torch.zeros_like(abad_for_rotation)
        ) * dt
        if self._is_reward_enabled("rotation_abad_assist"):  # 簡化模式下禁用
            total_reward += rew_rotation_abad_assist
        
        # G1.3.3 旋轉方向正確大獎勵
        # 確保旋轉方向與命令一致
        rotation_direction_correct = torch.sign(cmd_wz) * actual_wz  # 方向正確時為正
        rew_rotation_correct = torch.where(
            torch.abs(cmd_wz) > 0.1,
            torch.clamp(rotation_direction_correct * 3.0, min=-2.0, max=4.0),
            torch.zeros_like(rotation_direction_correct)
        ) * dt
        total_reward += rew_rotation_correct

        # =================================================================
        # G2: 姿態與穩定性懲罰
        # =================================================================
        # 目標：讓機器人保持平穩，不要亂翻、亂跳、亂晃
        # 
        # 這些都是「懲罰」（負值），所以越少越好！
        
        # G2.1 直立性懲罰（不要傾斜）
        # 原理：如果機器人完全直立，重力方向 = [0, 0, -1]
        #       projected_gravity 的 xy 分量 = [0, 0]（都是 0）
        #       如果傾斜了，xy 分量就會變大
        # 所以：xy 分量越大 = 傾斜越多 = 懲罰越重
        flat_orientation = torch.sum(torch.square(self.projected_gravity[:, :2]), dim=1)
        rew_upright = flat_orientation * self.cfg.rew_scale_upright * dt
        if self._is_reward_enabled("upright"):  # 簡化模式下禁用
            total_reward += rew_upright
        
        # G2.2 垂直彈跳懲罰（不要亂跳）
        # 機器人應該平穩移動，上下速度（vz）應該接近 0
        z_vel_error = torch.square(actual_vz)
        rew_z_vel = z_vel_error * self.cfg.rew_scale_z_vel * dt
        if self._is_reward_enabled("z_vel"):  # 簡化模式下禁用
            total_reward += rew_z_vel
        
        # G2.3 XY 軸角速度懲罰（不要翻滾）
        # 機器人不應該繞 X 軸或 Y 軸旋轉（那是翻滾），只允許繞 Z 軸旋轉（正常轉彎）
        ang_vel_xy_error = torch.sum(torch.square(self.base_ang_vel[:, :2]), dim=1)
        rew_ang_vel_xy = ang_vel_xy_error * self.cfg.rew_scale_ang_vel_xy * dt
        if self._is_reward_enabled("ang_vel_xy"):  # 簡化模式下禁用
            total_reward += rew_ang_vel_xy
        
        # G2.4 高度維持懲罰（保持正常站立高度）
        # 正常站立高度約 0.12 公尺，偏離太多就扣分
        base_height = self.robot.data.root_pos_w[:, 2]  # 機身離地面的高度
        target_height = getattr(self.cfg, 'target_base_height', 0.12)  # 目標高度
        height_error = torch.square(base_height - target_height)
        rew_base_height = height_error * self.cfg.rew_scale_base_height * dt
        if self._is_reward_enabled("base_height"):  # 簡化模式下禁用
            total_reward += rew_base_height
        
        # ★★★ G2.5 新增：直走時高站姿獎勵 ★★★
        # 當命令是直走（|vx| 大，|vy| 和 |wz| 小）時，獎勵身體抬高
        # 這是用戶特別要求的：「直走時保持身體高度盡量抬高」
        is_forward_walk = (
            (torch.abs(cmd_vx) > 0.1) &      # 有前進命令
            (torch.abs(cmd_vy) < 0.1) &       # 側移很小
            (torch.abs(cmd_wz) < 0.2)         # 旋轉很小
        )
        
        # 直走時的目標高度更高
        target_height_forward = getattr(self.cfg, 'target_base_height_forward', 0.13)
        
        # 計算高站姿獎勵（越高越好，但有上限）
        height_above_target = torch.clamp(base_height - target_height, min=0.0, max=0.05)
        rew_high_stance = torch.where(
            is_forward_walk,
            height_above_target * getattr(self.cfg, 'rew_scale_high_stance', 2.0) * 20.0,  # 放大係數
            torch.zeros_like(base_height)
        ) * dt
        total_reward += rew_high_stance
        
        # G2.5 偏航角速度過大懲罰（當不需要旋轉時）
        # 若 |wz*| 很小，則懲罰 |wz| 過大
        wz_tol = 0.3
        unwanted_yaw = torch.where(
            torch.abs(cmd_wz) < wz_tol,
            torch.square(torch.clamp(torch.abs(actual_wz) - wz_tol, min=0.0)),
            torch.zeros_like(actual_wz)
        )
        rew_unwanted_yaw = -unwanted_yaw * 2.0 * dt
        total_reward += rew_unwanted_yaw

        # =================================================================
        # G3: 身體觸地懲罰（超級重要！！）
        # =================================================================
        # 目標：防止機器人「摔倒」或「翻車」
        # 
        # 什麼是「身體觸地」？
        # • 機身（不是腿）碰到地面 = 摔倒了！
        # • 這是非常糟糕的情況，要大力懲罰
        # 
        # 檢測方法（因為沒有接觸感測器，用間接方式判斷）：
        # 1. 高度太低 → 可能趴在地上
        # 2. 傾斜太大 → 可能翻倒了
        body_height = base_height
        
        # 【計算傾斜程度】
        # 方法：比較「現在的重力方向」和「正常站立時的重力方向」
        # 使用「點積」（Dot Product）來計算相似度：
        # • 點積 = 1  → 完全對齊（0° 傾斜，完美！）
        # • 點積 = 0  → 垂直（90° 傾斜，快翻了！）
        # • 點積 = -1 → 完全相反（180° 傾斜，完全翻過來了！）
        gravity_alignment = torch.sum(
            self.projected_gravity * self.reference_projected_gravity, dim=1
        )  # 範圍 [-1, 1]
        
        # 轉換成「傾斜程度」：
        # • body_tilt = 0 → 完全對齊（沒傾斜）
        # • body_tilt = 1 → 傾斜 90 度
        # • body_tilt = 2 → 翻轉 180 度
        body_tilt = 1.0 - gravity_alignment  # 範圍 [0, 2]
        
        # 【判斷「身體觸地」的條件】
        # 滿足任一條件就視為摔倒：
        # 
        # 條件 1：高度太低（< 0.01 公尺 = 1 公分）
        #         正常站立高度約 12 公分，低於 1 公分肯定是趴著了
        height_threshold = getattr(self.cfg, 'body_contact_height_threshold', 0.01)
        height_contact = body_height < height_threshold
        
        # 條件 2：傾斜太大
        # ★★★ 放寬到 1.2（約 100 度），讓機器人有更多學習機會 ★★★
        #         body_tilt > 1.2 對應傾斜超過約 100 度（幾乎翻轉）
        severe_tilt = body_tilt > 1.2
        
        # 任一條件成立 = 身體觸地！
        body_contact = height_contact | severe_tilt
        
        # 【身體觸地懲罰】摔倒是嚴重的錯誤，但不終止讓 AI 學習恢復
        rew_body_contact = body_contact.float() * self.cfg.rew_scale_body_contact * dt
        if self._is_reward_enabled("body_contact"):  # 簡化模式下保留
            total_reward += rew_body_contact
        
        # 【連續傾斜懲罰】傾斜越多扣分越多（鼓勵保持平衡）
        # ★ 降低懲罰強度，讓機器人更敢動
        # 傾斜小於 30 度：沒事
        # 傾斜超過 30 度：開始扣分
        tilt_penalty = torch.clamp(body_tilt - 0.3, min=0.0) * 2.0  # ★ 從 5.0 降到 2.0，門檻從 0.2 放寬到 0.3
        total_reward -= tilt_penalty * dt
        
        # 記錄用於終止條件
        self._body_contact = body_contact
        self._body_tilt = body_tilt  # 保存用於 _get_dones

        # =================================================================
        # G4: Single active energy reward
        # =================================================================
        # Deprecated torque/action-rate/joint-speed energy penalties are not used.
        rew_action_rate = torch.zeros(self.num_envs, device=self.device)
        full_reward_scales = getattr(self.cfg, "v2_reward_scales", {"energy_per_distance": 0.001})
        energy_terms = self._compute_energy_per_distance_reward(
            main_drive_vel=main_drive_vel,
            abad_vel=abad_vel,
            actual_lin=self.base_lin_vel[:, :2],
            cmd_lin=self.commands[:, :2],
            healthy_gate=(~body_contact).float(),
            scales=full_reward_scales,
        )
        rew_energy_per_distance = energy_terms["reward"]
        energy_cost = energy_terms["energy_cost"]
        progress_distance = energy_terms["progress_distance"]
        energy_per_distance = energy_terms["energy_per_distance"]
        total_reward += rew_energy_per_distance
        damper_pos_error, damper_vel_rms, damper_pos_mean = self._compute_damper_diagnostics()
        spring_diag = self._compute_torsion_spring_diagnostics()
        (
            abad_target_max_abs,
            abad_pos_max_abs,
            abad_pos_limit_violation,
            abad_forward_lock_error,
        ) = self._compute_abad_limit_diagnostics()
        
        # ★★★ G4.5 高頻動作懲罰 - 完全移除！★★★
        # 這個懲罰是造成消極的主要原因之一
        # if hasattr(self, 'last_actions'):
        #     action_change = self.actions - self.last_actions
        #     action_change_magnitude = torch.sum(torch.square(action_change), dim=1)
        #     action_magnitude = torch.sum(torch.square(self.actions), dim=1)
        #     is_high_freq_jitter = (action_change_magnitude > 0.1) & (action_magnitude < 0.5)
        #     rew_high_freq_penalty = -is_high_freq_jitter.float() * 3.0 * dt
        #     total_reward += rew_high_freq_penalty

        # =================================================================
        # G5: 步態結構獎勵 ★★★ RHex 非對稱 Duty Cycle 核心獎勵 ★★★
        # =================================================================
        # 
        # 【目標】確保 RHex 風格的「著地慢轉、擺動快轉」步態正確執行
        # 
        # ┌───────────────────────────────────────────────────────────────┐
        # │ G5.1 組內同步：同組三腳相位一致                              │
        # │ G5.2 連續支撐：任何時刻至少一組著地 ★最重要★               │
        # │ G5.3 正確速度：著地慢轉、擺動快轉                            │
        # │ G5.4 交替步態：兩組交替著地                                  │
        # │ G5.5 頻率一致：整體步態頻率正確                              │
        # └───────────────────────────────────────────────────────────────┘
        
        # ---------------------------------------------------------------------
        # 計算每隻腿的「相位」（考慮方向乘數）
        # ---------------------------------------------------------------------
        effective_pos = main_drive_pos * self._direction_multiplier
        leg_phase = torch.remainder(effective_pos, 2 * math.pi)  # [N, 6]
        
        # 分開兩組的相位
        phase_a = leg_phase[:, self._tripod_a_indices]  # Tripod A: 腿 0, 3, 5
        phase_b = leg_phase[:, self._tripod_b_indices]  # Tripod B: 腿 1, 2, 4
        
        # ---------------------------------------------------------------------
        # G5.1 組內同步獎勵（同組的三隻腳應該相位一致）
        # ---------------------------------------------------------------------
        # 使用「相位一致性」(Phase Coherence) 來衡量同步程度
        # coherence = |mean(e^(i*phase))| 
        # = 1 時表示所有相位完全相同，= 0 表示完全分散
        
        def phase_coherence(phases):
            """計算相位一致性（0~1）"""
            sin_mean = torch.sin(phases).mean(dim=1)
            cos_mean = torch.cos(phases).mean(dim=1)
            return torch.sqrt(sin_mean**2 + cos_mean**2)
        
        coherence_a = phase_coherence(phase_a)  # A 組同步程度
        coherence_b = phase_coherence(phase_b)  # B 組同步程度
        
        # 獎勵：兩組都同步 → 給獎勵
        rew_tripod_sync = (coherence_a + coherence_b) * self.cfg.rew_scale_tripod_sync * dt
        total_reward += rew_tripod_sync
        
        # ---------------------------------------------------------------------
        # G5.2 連續支撐獎勵 ★★★ 最重要的步態獎勵！★★★
        # ---------------------------------------------------------------------
        # 確保任何時刻都有至少一組在「著地相位」
        # 
        # 判斷每隻腿是否在著地相位
        if hasattr(self, '_current_leg_in_stance'):
            leg_in_stance = self._current_leg_in_stance  # [N, 6]
        else:
            # 回退方案
            leg_in_stance = (leg_phase >= self.stance_phase_start) & (leg_phase < self.stance_phase_end)
        
        # 計算每組有幾隻腳在著地
        stance_count_a = leg_in_stance[:, self._tripod_a_indices].float().sum(dim=1)  # [N]
        stance_count_b = leg_in_stance[:, self._tripod_b_indices].float().sum(dim=1)  # [N]
        
        # 判斷每組是否「有效著地」（至少 2 隻腳在著地相位）
        a_in_stance = stance_count_a >= 2
        b_in_stance = stance_count_b >= 2
        
        # ★ 連續支撐獎勵：至少一組有效著地
        at_least_one_stance = (a_in_stance | b_in_stance).float()
        rew_tripod_support = at_least_one_stance * self.cfg.rew_scale_tripod_support * dt
        if self._is_reward_enabled("tripod_support"):  # 簡化模式下保留
            total_reward += rew_tripod_support
        
        # ★★ 騰空懲罰：如果兩組都不在著地相位 → 大懲罰！
        both_airborne = (~a_in_stance & ~b_in_stance).float()
        rew_airborne_penalty = both_airborne * getattr(self.cfg, 'rew_scale_airborne_penalty', -10.0) * dt
        if self._is_reward_enabled("airborne_penalty"):  # 簡化模式下禁用
            total_reward += rew_airborne_penalty
        
        # ★★★ 雙支撐獎勵：兩組都著地時是超級穩定狀態
        both_in_stance = (a_in_stance & b_in_stance).float()
        rew_double_support = both_in_stance * 1.0 * dt  # 額外獎勵重疊期
        total_reward += rew_double_support
        
        # ---------------------------------------------------------------------
        # G5.3 正確速度比例獎勵（著地慢轉、擺動快轉）
        # ---------------------------------------------------------------------
        # 獎勵腿在正確的相位使用正確的速度
        # 
        # 期望：
        # - 著地相位的腿：速度 ≈ stance_velocity
        # - 擺動相位的腿：速度 ≈ swing_velocity
        
        if hasattr(self, '_base_velocity'):
            # 使用 _apply_action 中計算的基礎速度
            expected_velocity = self._base_velocity  # [N, 6]
        else:
            # 回退方案
            expected_velocity = torch.where(
                leg_in_stance,
                torch.full_like(leg_phase, self.stance_velocity),
                torch.full_like(leg_phase, self.swing_velocity)
            )
        
        # 計算實際速度與期望速度的誤差（考慮方向）
        actual_signed_vel = main_drive_vel * self._direction_multiplier  # 修正方向
        velocity_error = torch.abs(torch.abs(actual_signed_vel) - expected_velocity)
        
        # 正規化誤差並計算獎勵
        normalized_vel_error = velocity_error / self.swing_velocity  # 正規化
        velocity_match = torch.exp(-2.0 * normalized_vel_error.mean(dim=1))  # 指數映射
        rew_velocity = velocity_match * self.cfg.rew_scale_duty_cycle_velocity * dt
        total_reward += rew_velocity
        
        # ---------------------------------------------------------------------
        # G5.4 交替步態獎勵（兩組應該交替著地，不是同時）
        # ---------------------------------------------------------------------
        # 理想情況：
        # - 一組在著地相位末端（即將進入擺動）
        # - 另一組在著地相位中段（準備接手支撐）
        # 
        # 這不是強制 180° 反相，而是獎勵「平滑交接」
        
        # 計算兩組的平均相位
        mean_phase_a = torch.atan2(torch.sin(phase_a).mean(dim=1), torch.cos(phase_a).mean(dim=1))
        mean_phase_b = torch.atan2(torch.sin(phase_b).mean(dim=1), torch.cos(phase_b).mean(dim=1))
        
        # 計算相位差（應該接近某個值，但不強制是 π）
        phase_diff = torch.abs(mean_phase_a - mean_phase_b)
        phase_diff = torch.min(phase_diff, 2 * math.pi - phase_diff)  # 處理循環
        
        # 獎勵相位差在合理範圍內（π ± 0.5）
        # 這比強制 180° 更寬鬆，允許步態有一定的靈活性
        target_phase_diff = math.pi
        phase_diff_tolerance = 0.8  # 允許 ±0.8 弧度（約 ±46°）的誤差
        phase_diff_error = torch.abs(phase_diff - target_phase_diff)
        phase_diff_in_range = (phase_diff_error < phase_diff_tolerance).float()
        rew_alternation = phase_diff_in_range * getattr(self.cfg, 'rew_scale_tripod_alternation', 1.5) * dt
        total_reward += rew_alternation
        
        # 舊版 antiphase 獎勵（權重通常為 0，保留向後相容）
        if self.cfg.rew_scale_tripod_antiphase != 0:
            phase_diff_error_old = torch.abs(phase_diff - math.pi)
            rew_antiphase = torch.exp(-phase_diff_error_old) * self.cfg.rew_scale_tripod_antiphase * dt
            total_reward += rew_antiphase
        
        # ---------------------------------------------------------------------
        # G5.5 步態頻率一致性獎勵
        # ---------------------------------------------------------------------
        # 整體的「平均轉速」應該接近目標頻率
        mean_abs_vel = torch.abs(main_drive_vel * self._direction_multiplier).mean(dim=1)
        
        # 目標平均速度（考慮 duty cycle 的加權平均）
        target_mean_vel = (self.cfg.stance_duty_cycle * self.stance_velocity + 
                          (1 - self.cfg.stance_duty_cycle) * self.swing_velocity)
        
        freq_error = torch.abs(mean_abs_vel - target_mean_vel) / target_mean_vel
        freq_match = torch.exp(-2.0 * freq_error)
        rew_frequency = freq_match * getattr(self.cfg, 'rew_scale_gait_frequency', 1.0) * dt
        total_reward += rew_frequency
        
        # ---------------------------------------------------------------------
        # 診斷：記錄步態狀態
        # ---------------------------------------------------------------------
        if not hasattr(self, '_gait_debug_counter'):
            self._gait_debug_counter = 0
        self._gait_debug_counter += 1
        
        # 每 500 步打印一次步態診斷
        if self._gait_debug_counter % 500 == 1:
            print(f"[步態診斷] A組著地: {stance_count_a[0]:.0f}/3, B組著地: {stance_count_b[0]:.0f}/3, "
                  f"相位差: {phase_diff[0]:.2f} rad ({phase_diff[0]*180/math.pi:.1f}°), "
                  f"平均速度: {mean_abs_vel[0]:.2f} rad/s")

        # =================================================================
        # G6: ABAD 使用策略獎勵
        # =================================================================
        # ABAD 關節的作用：幫助機器人側移和轉彎
        # 
        # 【設計原則 - 2025年大改版】
        # ★★★ 核心變化 ★★★
        # 1. 直走時：ABAD 應該保持在零度附近（用戶明確要求）
        # 2. 斜向移動時：用 ABAD 產生側向分量
        # 3. 純側移時：用 ABAD 配合側併步推動
        # 4. 旋轉時：用 ABAD 輔助旋轉
        
        # 計算 ABAD 的「使用量」（關節動得多不多）
        U_abad = torch.sum(torch.square(abad_vel), dim=1)  # 用速度平方和表示
        abad_magnitude = torch.abs(abad_pos).mean(dim=1)   # 用位置絕對值表示
        
        # ★★★ G6.0 直走時 ABAD 歸零獎勵（最重要的新獎勵！）★★★
        # 用戶特別強調：「直走時 ABAD 維持在一個正常零度」
        # 
        # 判斷直走條件：
        # - |vx| > 0.1（有前進命令）
        # - |vy| < 0.1（側移很小）
        # - |wz| < 0.2（旋轉很小）
        is_forward_walk_abad = (
            (torch.abs(cmd_vx) > 0.1) &
            (torch.abs(cmd_vy) < 0.1) &
            (torch.abs(cmd_wz) < 0.2)
        )
        
        # 計算 ABAD 偏離零度的程度
        abad_deviation = torch.sum(torch.square(abad_pos), dim=1)  # 所有 ABAD 位置的平方和
        
        # 直走時獎勵 ABAD 接近零度
        # 使用 exp(-deviation) 讓越接近零獎勵越高
        abad_zero_reward = torch.exp(-abad_deviation * 10.0)  # deviation=0 時獎勵=1
        rew_abad_zero_forward = torch.where(
            is_forward_walk_abad,
            abad_zero_reward * getattr(self.cfg, 'rew_scale_abad_zero_forward', 3.0),
            torch.zeros_like(abad_zero_reward)
        ) * dt
        total_reward += rew_abad_zero_forward
        
        # ★★★ G6.0.5 斜向移動時獎勵使用 ABAD ★★★
        # 用戶說：「左前右前就是要在直走的步態下,多加使用ABAD自由度來達成這個目標」
        # 判斷斜向移動：同時有前進和側移命令
        is_diagonal = (
            (torch.abs(cmd_vx) > 0.1) &   # 有前進
            (torch.abs(cmd_vy) > 0.1) &   # 有側移
            (torch.abs(cmd_wz) < 0.2)     # 不旋轉
        )
        
        # 斜向時獎勵 ABAD 有適當幅度
        # ABAD 幅度應該與側移命令成正比
        expected_abad_for_diagonal = torch.abs(cmd_vy) * 0.3  # 預期的 ABAD 幅度
        abad_diagonal_reward = torch.where(
            abad_magnitude > expected_abad_for_diagonal * 0.5,  # 至少要有一半
            torch.clamp(abad_magnitude / (expected_abad_for_diagonal + 0.01), max=2.0),
            torch.zeros_like(abad_magnitude)
        )
        rew_abad_diagonal = torch.where(
            is_diagonal,
            abad_diagonal_reward * getattr(self.cfg, 'rew_scale_abad_diagonal_use', 2.0),
            torch.zeros_like(abad_diagonal_reward)
        ) * dt
        total_reward += rew_abad_diagonal
        
        # G6.1 聰明使用獎勵（需要側移/轉彎時用 ABAD）
        # S 代表「任務複雜度」，S 越大 = 越需要 ABAD
        # 當 S 大且 ABAD 有在用 → 給獎勵
        rew_abad_smart = S * torch.tanh(0.5 * U_abad) * self.cfg.rew_scale_abad_smart_use * dt
        total_reward += rew_abad_smart
        
        # G6.2 浪費懲罰（不需要時亂用 ABAD）
        # 當 S 小（直走）但 ABAD 亂動 → 給懲罰
        # 加強：直走時（is_forward_walk_abad）額外懲罰
        waste_factor = 1.0 - torch.clamp(S / S0, max=1.0)
        # Deprecated velocity-squared ABAD effort penalty, not used in total reward.
        rew_abad_waste = torch.zeros(self.num_envs, device=self.device)
        
        # G6.3 側向速度追蹤獎勵（ABAD 產生側向速度）
        vy_sign_match = (cmd_vy * actual_vy) > 0
        lateral_tracking = torch.where(
            torch.abs(cmd_vy) > 0.05,
            vy_sign_match.float() * torch.abs(actual_vy) * 2.0,
            torch.zeros_like(actual_vy)
        ) * dt
        total_reward += lateral_tracking

        # =================================================================
        # G6.5: 側移專用獎勵 ★★★ 時間基準步態版本 ★★★
        # =================================================================
        # 核心改變：側移現在使用時間基準的交替步態（0.3 Hz 週期）
        # 
        # 新策略優勢：
        # 1. 使用全局步態相位控制左右交替，不依賴 ABAD 角度
        # 2. 使用 sin 曲線平滑插值，避免硬切換導致的抖動
        # 3. ABAD 只負責提供側向推力，不控制步態切換
        # 
        # 獎勵目標：
        # 1. 獎勵 ABAD 產生足夠的側向推力
        # 2. 獎勵跟隨時間基準步態的正確相位
        # 3. 懲罰高頻動作變化（但不要太嚴格以免凍住）
        
        # 檢測是否處於純側移模式
        is_lateral_mode = getattr(self, '_is_lateral_mode', torch.zeros(self.num_envs, dtype=torch.bool, device=self.device))
        
        # 計算 ABAD 幅度（對所有模式）
        abad_amplitude = torch.abs(abad_pos).mean(dim=1)
        
        # abad_right, abad_left, abad_right_mean, abad_left_mean 已在函數開頭定義
        
        if is_lateral_mode.any():
            # ==============================================================
            # G6.5.1 ABAD 交替獎勵（外八/內八）
            # ==============================================================
            # 獎勵左右 ABAD 反向動作，產生側向推力
            # 不再是控制步態的核心，只是輔助推力
            abad_product = abad_right_mean * abad_left_mean
            
            # 乘積為負數 = 反向 = 好 → 給獎勵
            abad_alternation_reward = torch.where(
                abad_product < -0.01,  # 降低閾值，更容易達成
                torch.sqrt(-abad_product + 0.01) * 2.0,
                torch.zeros_like(abad_product)
            )
            rew_abad_alternation = abad_alternation_reward * getattr(self.cfg, 'rew_scale_abad_alternation', 2.0) * dt
            rew_abad_alternation = torch.where(is_lateral_mode, rew_abad_alternation, torch.zeros_like(rew_abad_alternation))
            total_reward += rew_abad_alternation
            
            # ==============================================================
            # G6.5.2 ABAD 幅度獎勵
            # ==============================================================
            min_abad_amplitude = getattr(self.cfg, 'lateral_min_abad_amplitude', 0.15)
            
            # 獎勵公式：幅度超過閾值後給獎勵
            amplitude_bonus = torch.clamp(abad_amplitude - min_abad_amplitude, min=0.0)
            rew_abad_amplitude = amplitude_bonus * getattr(self.cfg, 'rew_scale_abad_amplitude', 2.0) * dt
            rew_abad_amplitude = torch.where(is_lateral_mode, rew_abad_amplitude, torch.zeros_like(rew_abad_amplitude))
            total_reward += rew_abad_amplitude
            
            # ==============================================================
            # G6.5.3 時間基準步態相位獎勵 ★★★ 新增 ★★★
            # ==============================================================
            # 獎勵機器人跟隨時間基準步態的正確相位
            # 使用 _lateral_lift_mask 來判斷腿是否在正確的抬起/著地狀態
            
            if hasattr(self, '_lateral_lift_mask') and hasattr(self, '_current_leg_in_stance'):
                expected_lift = self._lateral_lift_mask  # [N, 6] 根據時間相位，哪些腿應該抬起
                actual_stance = self._current_leg_in_stance  # [N, 6] 實際哪些腿著地
                
                # 正確的狀態：應該抬起的腿不著地，應該著地的腿著地
                # expected_lift=True → 應該抬起 → actual_stance=False 是正確的
                # expected_lift=False → 應該著地 → actual_stance=True 是正確的
                correct_phase = (expected_lift != actual_stance).float()  # [N, 6]
                phase_correctness = correct_phase.mean(dim=1)  # [N]
                
                rew_gait_phase = phase_correctness * getattr(self.cfg, 'rew_scale_lateral_gait_phase', 1.5) * dt
                rew_gait_phase = torch.where(is_lateral_mode, rew_gait_phase, torch.zeros_like(rew_gait_phase))
                total_reward += rew_gait_phase
            else:
                rew_gait_phase = torch.zeros(self.num_envs, device=self.device)
            
            # ==============================================================
            # G6.5.4 左右交替著地獎勵
            # ==============================================================
            # 現在由時間基準步態保證，這裡只是確認
            if hasattr(self, '_current_leg_in_stance'):
                right_legs_stance = self._current_leg_in_stance[:, :3].float().mean(dim=1)
                left_legs_stance = self._current_leg_in_stance[:, 3:].float().mean(dim=1)
            else:
                right_legs_stance = leg_in_stance[:, :3].float().mean(dim=1)
                left_legs_stance = leg_in_stance[:, 3:].float().mean(dim=1)
            
            # 獎勵一側著地另一側懸空
            one_side_stance = (
                (right_legs_stance > 0.5) & (left_legs_stance < 0.5) |
                (left_legs_stance > 0.5) & (right_legs_stance < 0.5)
            ).float()
            rew_lateral_alternating_stance = one_side_stance * getattr(self.cfg, 'rew_scale_lateral_alternating_stance', 3.0) * dt
            rew_lateral_alternating_stance = torch.where(is_lateral_mode, rew_lateral_alternating_stance, torch.zeros_like(rew_lateral_alternating_stance))
            total_reward += rew_lateral_alternating_stance
            
            # 懲罰兩側都著地的狀態（抖動特徵）
            both_stance = (right_legs_stance > 0.7) & (left_legs_stance > 0.7)
            rew_both_stance_penalty = -both_stance.float() * 3.0 * dt
            rew_both_stance_penalty = torch.where(is_lateral_mode, rew_both_stance_penalty, torch.zeros_like(rew_both_stance_penalty))
            total_reward += rew_both_stance_penalty
            
            # ==============================================================
            # G6.5.4.5 ★★★ 新增：側移時主驅動低速獎勵 ★★★
            # ==============================================================
            # 用戶說：「純側移應該是腿不轉，只有 ABAD 在推」
            # 獎勵主驅動保持低速（接近零）
            main_drive_speed = torch.abs(main_drive_vel).mean(dim=1)
            
            # 主驅動速度越小獎勵越高
            drive_low_speed_reward = torch.exp(-main_drive_speed * 2.0)  # speed=0 時獎勵=1
            rew_lateral_drive_lock = drive_low_speed_reward * getattr(self.cfg, 'rew_scale_lateral_drive_lock', 3.0) * dt
            rew_lateral_drive_lock = torch.where(is_lateral_mode, rew_lateral_drive_lock, torch.zeros_like(rew_lateral_drive_lock))
            total_reward += rew_lateral_drive_lock
            
            # ==============================================================
            # G6.5.4.6 ★★★ 新增：側移低頻獎勵 ★★★
            # ==============================================================
            # 用戶說：「頻率要慢，一步一步來」
            # 使用側移步態相位的變化率來判斷頻率
            # 側移相位增量越接近目標（低頻）獎勵越高
            rew_lateral_low_freq = torch.zeros(self.num_envs, device=self.device)  # 預先初始化
            if hasattr(self, '_lateral_gait_phase'):
                # 目標側移頻率是 0.3 Hz（在 config 中定義）
                target_lateral_freq = getattr(self.cfg, 'lateral_gait_frequency', 0.3)
                
                # 獎勵較慢的動作變化（ABAD 變化率低）
                if hasattr(self, 'last_actions'):
                    abad_rate = torch.sqrt(
                        torch.sum(
                            torch.square(
                                self.actions[:, self._abad_action_slice]
                                - self.last_actions[:, self._abad_action_slice]
                            ),
                            dim=1,
                        )
                    )
                    # 變化率低獎勵高
                    low_freq_reward = torch.exp(-abad_rate * 3.0)
                    rew_lateral_low_freq = low_freq_reward * getattr(self.cfg, 'rew_scale_lateral_low_freq', 2.0) * dt
                    rew_lateral_low_freq = torch.where(is_lateral_mode, rew_lateral_low_freq, torch.zeros_like(rew_lateral_low_freq))
                    # Deprecated action-smoothness reward, not used in total reward.
                    rew_lateral_low_freq = torch.zeros_like(rew_lateral_low_freq)
            
            # ==============================================================
            # G6.5.4.7 ★★★ 新增：側移正確方向大獎勵 ★★★
            # ==============================================================
            # 用戶說側移效果很差，大幅獎勵實際產生正確的側移速度
            lateral_speed_correct = torch.sign(cmd_vy) * actual_vy  # 方向正確時為正
            rew_lateral_correct_dir = torch.where(
                torch.abs(cmd_vy) > 0.05,  # 有側移命令時
                torch.clamp(lateral_speed_correct * getattr(self.cfg, 'rew_scale_lateral_correct_dir', 5.0), min=-3.0, max=5.0),
                torch.zeros_like(lateral_speed_correct)
            ) * dt
            rew_lateral_correct_dir = torch.where(is_lateral_mode, rew_lateral_correct_dir, torch.zeros_like(rew_lateral_correct_dir))
            total_reward += rew_lateral_correct_dir
            
            # ==============================================================
            # G6.5.5 動作平滑獎勵（代替嚴格的抖動懲罰）
            # ==============================================================
            # 使用更溫和的方式：獎勵平滑動作而非嚴厲懲罰抖動
            if hasattr(self, 'last_actions'):
                abad_action_current = self.actions[:, self._abad_action_slice]
                abad_action_last = self.last_actions[:, self._abad_action_slice]
                abad_action_rate = torch.sum(torch.square(abad_action_current - abad_action_last), dim=1)
                
                # 動作越平滑獎勵越高
                smoothness = torch.exp(-abad_action_rate * 5.0)  # [0, 1]
                rew_abad_smooth = smoothness * 0.5 * dt
                rew_abad_smooth = torch.where(is_lateral_mode, rew_abad_smooth, torch.zeros_like(rew_abad_smooth))
                # Deprecated action-smoothness reward, not used in total reward.
                rew_abad_smooth = torch.zeros_like(rew_abad_smooth)
                
                # 只對極端抖動給予懲罰
                extreme_jitter = (abad_action_rate > 0.2) & (abad_amplitude < 0.1)
                rew_abad_jitter = -extreme_jitter.float() * getattr(self.cfg, 'rew_scale_abad_jitter', -5.0) * dt
                rew_abad_jitter = torch.where(is_lateral_mode, rew_abad_jitter, torch.zeros_like(rew_abad_jitter))
                # Deprecated action-rate jitter penalty, not used in total reward.
                rew_abad_jitter = torch.zeros_like(rew_abad_jitter)
            else:
                rew_abad_smooth = torch.zeros(self.num_envs, device=self.device)
                rew_abad_jitter = torch.zeros(self.num_envs, device=self.device)
            
            # (G6.5.6 側移方向一致性獎勵原本在此重複出現一次，導致同一獎勵被累加兩次；
            #  已移除，保留下方較完整的版本。)

            # 全身同步抖動懲罰（只對極端情況）
            all_action_rate = torch.sum(torch.square(self.actions - self.last_actions), dim=1)
            main_drive_amplitude = torch.abs(main_drive_vel).mean(dim=1)
            
            # 如果所有動作變化都大且沒有有效移動 → 全身抖動
            is_sync_jitter = (all_action_rate > 0.3) & (main_drive_amplitude < 0.5) & (abad_amplitude < 0.15)
            rew_sync_jitter = is_sync_jitter.float() * getattr(self.cfg, 'rew_scale_sync_jitter', -20.0) * dt
            rew_sync_jitter = torch.where(is_lateral_mode, rew_sync_jitter, torch.zeros_like(rew_sync_jitter))
            # Deprecated action-rate jitter penalty, not used in total reward.
            rew_sync_jitter = torch.zeros_like(rew_sync_jitter)
            
            # ==============================================================
            # G6.5.6 側移方向一致性獎勵
            # ==============================================================
            # 確保 ABAD 的外展方向與側移方向一致
            # 向左側移（cmd_vy > 0）：左側應該內收（推動身體向左）
            # 向右側移（cmd_vy < 0）：右側應該內收（推動身體向右）
            lateral_direction = torch.sign(cmd_vy)
            
            # 正確的 ABAD 配置：
            # cmd_vy > 0（向左）→ 左側內收（abad_left < 0），右側外展（abad_right > 0）→ 推身體向左
            # cmd_vy < 0（向右）→ 左側外展（abad_left > 0），右側內收（abad_right < 0）→ 推身體向右
            abad_direction_correct = (lateral_direction * (abad_right_mean - abad_left_mean)) > 0.1
            rew_lateral_direction = abad_direction_correct.float() * 1.5 * dt
            rew_lateral_direction = torch.where(is_lateral_mode, rew_lateral_direction, torch.zeros_like(rew_lateral_direction))
            total_reward += rew_lateral_direction
        else:
            # 初始化這些獎勵為零
            rew_abad_alternation = torch.zeros(self.num_envs, device=self.device)
            rew_abad_amplitude = torch.zeros(self.num_envs, device=self.device)
            rew_abad_jitter = torch.zeros(self.num_envs, device=self.device)
            rew_sync_jitter = torch.zeros(self.num_envs, device=self.device)
            rew_lateral_alternating_stance = torch.zeros(self.num_envs, device=self.device)
            # ★★★ 新增：時間基準步態獎勵初始化 ★★★
            rew_gait_phase = torch.zeros(self.num_envs, device=self.device)
            rew_abad_smooth = torch.zeros(self.num_envs, device=self.device)
            rew_both_stance_penalty = torch.zeros(self.num_envs, device=self.device)
            rew_lateral_direction = torch.zeros(self.num_envs, device=self.device)
            # ★★★ 新增：側移專用獎勵初始化 ★★★
            rew_lateral_drive_lock = torch.zeros(self.num_envs, device=self.device)
            rew_lateral_low_freq = torch.zeros(self.num_envs, device=self.device)
            rew_lateral_correct_dir = torch.zeros(self.num_envs, device=self.device)
        
        # G6.6 ABAD 動作變化率額外懲罰（對所有模式生效）
        if hasattr(self, 'last_actions'):
            abad_action_rate_all = torch.sum(
                torch.square(
                    self.actions[:, self._abad_action_slice] - self.last_actions[:, self._abad_action_slice]
                ),
                dim=1,
            )
            # Deprecated action-rate penalty, not used in total reward.
            rew_abad_action_rate = torch.zeros_like(abad_action_rate_all)
        else:
            rew_abad_action_rate = torch.zeros(self.num_envs, device=self.device)

        # ========================================================
        # 存活獎勵
        # ========================================================
        rew_alive = torch.ones(self.num_envs, device=self.device) * self.cfg.rew_scale_alive * dt
        if self._is_reward_enabled("alive"):  # 簡化模式下保留
            total_reward += rew_alive

        # =================================================================
        # ★★★ G9: 移動獎勵（防止消極的關鍵！）★★★
        # =================================================================
        # 參考 ANYmal/Cassie：用「移動獎勵」代替「靜止懲罰」
        # 核心原則：獎勵好行為 > 懲罰壞行為
        
        # 計算命令要求的速度
        cmd_speed = torch.sqrt(cmd_vx**2 + cmd_vy**2 + 0.1 * cmd_wz**2)
        # 計算機器人實際移動速度
        actual_speed = torch.sqrt(actual_vx**2 + actual_vy**2)
        
        # G9.1 靜止懲罰（大幅降低！）
        # 只懲罰極端不動的情況
        not_moving = (cmd_speed > 0.15) & (actual_speed < 0.02)
        rew_stationary_penalty = not_moving.float() * (-1.0) * dt  # ★ 從 -3.0 降低到 -1.0
        total_reward += rew_stationary_penalty
        
        # G9.2 ★★★ 腿轉動獎勵（核心防消極獎勵！）★★★
        # 只要腿在轉就給獎勵，不管方向對不對
        # 這會讓機器人願意嘗試移動
        actual_leg_vel = torch.abs(main_drive_vel * self._direction_multiplier).mean(dim=1)
        
        # 線性獎勵：腳轉越快獎勵越高（有上限）
        rew_leg_moving = torch.clamp(actual_leg_vel * getattr(self.cfg, 'rew_scale_leg_moving', 2.0), max=3.0) * dt
        if self._is_reward_enabled("leg_moving"):  # 簡化模式下保留
            total_reward += rew_leg_moving
        
        # G9.3 方向正確的移動額外獎勵
        # 如果實際速度方向與命令一致，給更大獎勵
        velocity_direction_correct = (
            (cmd_vx * actual_vx > 0) |  # 前後方向正確
            (cmd_vy * actual_vy > 0)    # 左右方向正確
        ).float()
        rew_direction_bonus = velocity_direction_correct * actual_speed * 3.0 * dt
        total_reward += rew_direction_bonus
        
        # G9.4 旋轉時的移動獎勵
        # 旋轉時只要在轉就給獎勵
        rotation_moving_reward = torch.where(
            torch.abs(cmd_wz) > 0.1,
            torch.clamp(torch.abs(actual_wz) * 2.0, max=2.0),
            torch.zeros_like(actual_wz)
        ) * dt
        total_reward += rotation_moving_reward

        # ========================================================
        # NaN 保護
        # ========================================================
        total_reward = torch.nan_to_num(total_reward, nan=0.0, posinf=10.0, neginf=-10.0)

        # ========================================================
        # 更新 TensorBoard 記錄（兼容舊格式）
        # ========================================================
        # 計算兼容舊版的變量
        vel_error_2d = torch.sqrt(lin_vel_error)
        mean_vel = torch.abs(main_drive_vel * self._direction_multiplier).mean(dim=1)
        num_active_legs = (torch.abs(main_drive_vel) > 0.3).float().sum(dim=1)
        min_vel = torch.abs(main_drive_vel).min(dim=1).values
        tilt = body_tilt  # 使用新的傾斜計算
        
        # 兼容舊版獎勵名稱
        rew_forward_vel = actual_vx * torch.sign(cmd_vx) * 3.0 * dt
        rew_vel_tracking = lin_vel_error_mapped * 2.0 * dt
        rew_gait_sync = rew_alternation  # 使用新的交替步態獎勵
        rew_rotation_dir = rew_track_ang_vel
        rew_all_legs = num_active_legs * 0.2 * dt
        rew_correct_dir = lateral_tracking
        rew_mean_vel = mean_vel * 0.2 * dt
        rew_min_vel = min_vel * 0.3 * dt
        rew_continuous_support = (coherence_a + coherence_b > 1.0).float() * 0.15 * dt
        rew_smooth_rotation = torch.zeros(self.num_envs, device=self.device)
        rew_orientation = rew_upright
        rew_lin_vel_z = rew_z_vel
        rew_abad_action = rew_abad_smart
        rew_abad_stability = rew_abad_waste
        
        self.episode_sums["rew_alive"] += rew_alive
        self.episode_sums["rew_forward_vel"] += rew_forward_vel
        self.episode_sums["rew_vel_tracking"] += rew_vel_tracking
        self.episode_sums["rew_gait_sync"] += rew_gait_sync
        self.episode_sums["rew_rotation_dir"] += rew_rotation_dir
        self.episode_sums["rew_all_legs"] += rew_all_legs
        self.episode_sums["rew_correct_dir"] += rew_correct_dir
        self.episode_sums["rew_tripod_sync"] += rew_tripod_sync
        self.episode_sums["rew_mean_vel"] += rew_mean_vel
        self.episode_sums["rew_min_vel"] += rew_min_vel
        self.episode_sums["rew_continuous_support"] += rew_continuous_support
        self.episode_sums["rew_smooth_rotation"] += rew_smooth_rotation
        self.episode_sums["rew_orientation"] += rew_orientation
        self.episode_sums["rew_base_height"] += rew_base_height
        self.episode_sums["rew_lin_vel_z"] += rew_lin_vel_z
        self.episode_sums["rew_ang_vel_xy"] += rew_ang_vel_xy
        self.episode_sums["rew_abad_action"] += rew_abad_action
        self.episode_sums["rew_abad_stability"] += rew_abad_stability
        self.episode_sums["rew_action_rate"] += rew_action_rate
        self.episode_sums["rew_energy_per_distance"] += rew_energy_per_distance
        self.episode_sums["diag_energy_cost"] += energy_cost
        self.episode_sums["diag_progress_distance"] += progress_distance
        self.episode_sums["diag_energy_per_distance"] += energy_per_distance
        self.episode_sums["diag_damper_pos_error"] += damper_pos_error
        self.episode_sums["diag_damper_vel_rms"] += damper_vel_rms
        self.episode_sums["diag_damper_pos_mean"] += damper_pos_mean
        self.episode_sums["diag_spring_deflection_mean"] += spring_diag["deflection_mean"]
        self.episode_sums["diag_spring_torque_rms"] += spring_diag["torque_rms"]
        self.episode_sums["diag_spring_energy"] += spring_diag["energy"]
        self.episode_sums["diag_spring_power"] += spring_diag["power"]
        self.episode_sums["diag_spring_passivity_residual"] += spring_diag[
            "passivity_residual"
        ]
        self.episode_sums["diag_spring_unwrap_ambiguous"] += spring_diag[
            "unwrap_ambiguous"
        ]
        self.episode_sums["diag_abad_target_max_abs"] += abad_target_max_abs
        self.episode_sums["diag_abad_pos_max_abs"] += abad_pos_max_abs
        self.episode_sums["diag_abad_pos_limit_violation"] += abad_pos_limit_violation
        self.episode_sums["diag_abad_forward_lock_error"] += abad_forward_lock_error
        
        # ★★★ 新增：RHex 步態獎勵記錄 ★★★
        self.episode_sums["rew_tripod_support"] += rew_tripod_support
        self.episode_sums["rew_airborne_penalty"] += rew_airborne_penalty
        self.episode_sums["rew_double_support"] += rew_double_support
        self.episode_sums["rew_velocity_match"] += rew_velocity
        self.episode_sums["rew_alternation"] += rew_alternation
        self.episode_sums["rew_frequency"] += rew_frequency
        
        # ★★★ 新增：側移專用獎勵記錄 ★★★
        self.episode_sums["rew_abad_alternation"] += rew_abad_alternation
        self.episode_sums["rew_abad_amplitude"] += rew_abad_amplitude
        self.episode_sums["rew_abad_jitter"] += rew_abad_jitter
        self.episode_sums["rew_sync_jitter"] += rew_sync_jitter
        self.episode_sums["rew_abad_action_rate"] += rew_abad_action_rate
        self.episode_sums["rew_lateral_alternating_stance"] += rew_lateral_alternating_stance
        
        # ★★★ 新增：時間基準步態獎勵記錄 ★★★
        self.episode_sums["rew_gait_phase"] += rew_gait_phase
        self.episode_sums["rew_abad_smooth"] += rew_abad_smooth
        self.episode_sums["rew_both_stance_penalty"] += rew_both_stance_penalty
        self.episode_sums["rew_lateral_direction"] += rew_lateral_direction
        
        # ★★★ 新增：直走專用獎勵記錄 ★★★
        self.episode_sums["rew_high_stance"] += rew_high_stance
        self.episode_sums["rew_abad_zero_forward"] += rew_abad_zero_forward
        self.episode_sums["rew_abad_diagonal"] += rew_abad_diagonal
        
        # ★★★ 新增：側移專用獎勵記錄 ★★★
        # 使用 locals() 檢查變數是否存在
        if 'rew_lateral_drive_lock' not in dir():
            rew_lateral_drive_lock = torch.zeros(self.num_envs, device=self.device)
        if 'rew_lateral_low_freq' not in dir():
            rew_lateral_low_freq = torch.zeros(self.num_envs, device=self.device)
        if 'rew_lateral_correct_dir' not in dir():
            rew_lateral_correct_dir = torch.zeros(self.num_envs, device=self.device)
        self.episode_sums["rew_lateral_drive_lock"] += rew_lateral_drive_lock
        self.episode_sums["rew_lateral_low_freq"] += rew_lateral_low_freq
        self.episode_sums["rew_lateral_correct_dir"] += rew_lateral_correct_dir
        
        # ★★★ 新增：旋轉專用獎勵記錄 ★★★
        self.episode_sums["rew_rotation_slow_penalty"] += rew_rotation_slow_penalty
        self.episode_sums["rew_rotation_abad_assist"] += rew_rotation_abad_assist
        self.episode_sums["rew_rotation_correct"] += rew_rotation_correct
        
        # ★★★ 新增：移動獎勵記錄（防消極）★★★
        self.episode_sums["rew_leg_moving"] += rew_leg_moving
        self.episode_sums["rew_direction_bonus"] += rew_direction_bonus
        
        # 診斷
        self.episode_sums["diag_forward_vel"] += actual_vx
        self.episode_sums["diag_lateral_vel"] += actual_vy
        self.episode_sums["diag_cmd_vx"] += cmd_vx
        self.episode_sums["diag_cmd_vy"] += cmd_vy
        self.episode_sums["diag_vel_error"] += vel_error_2d
        self.episode_sums["diag_base_height"] += base_height
        self.episode_sums["diag_tilt"] += tilt
        self.episode_sums["diag_drive_vel_mean"] += mean_vel
        self.episode_sums["diag_rotating_legs"] += num_active_legs
        self.episode_sums["diag_min_leg_vel"] += min_vel
        self.episode_sums["diag_abad_magnitude"] += abad_magnitude
        self.episode_sums["diag_cmd_wz"] += cmd_wz
        self.episode_sums["diag_actual_wz"] += actual_wz
        self.episode_sums["diag_wz_error"] += torch.abs(actual_wz - cmd_wz)
        
        # 腿速度診斷
        target_leg_vel_abs = torch.abs(self._target_drive_vel).mean(dim=1)
        leg_vel_error = torch.abs(torch.abs(main_drive_vel) - torch.abs(self._target_drive_vel)).mean(dim=1)
        main_drive_target_vel_mean = target_leg_vel_abs
        main_drive_vel_mean = torch.abs(main_drive_vel).mean(dim=1)
        main_drive_vel_error = torch.abs(main_drive_vel - self._target_drive_vel).mean(dim=1)
        action_nan_count = getattr(
            self,
            "_action_nan_count",
            torch.zeros(self.num_envs, device=self.device),
        )
        
        self.episode_sums["diag_target_leg_vel"] += target_leg_vel_abs
        self.episode_sums["diag_leg_vel_error"] += leg_vel_error
        self.episode_sums["diag_main_drive_target_vel_mean"] += main_drive_target_vel_mean
        self.episode_sums["diag_main_drive_vel_mean"] += main_drive_vel_mean
        self.episode_sums["diag_main_drive_vel_error"] += main_drive_vel_error
        
        # ★★★ 新增：RHex 步態診斷 ★★★
        self.episode_sums["diag_stance_count_a"] += stance_count_a
        self.episode_sums["diag_stance_count_b"] += stance_count_b
        self.episode_sums["diag_phase_diff"] += phase_diff
        self.episode_sums["diag_mean_velocity"] += mean_abs_vel
        self.episode_sums["diag_airborne_count"] += both_airborne
        
        # 計算著地/擺動組的平均速度
        stance_mask = leg_in_stance.float()
        swing_mask = (~leg_in_stance).float()
        actual_abs_vel = torch.abs(main_drive_vel * self._direction_multiplier)
        
        stance_vel_sum = (actual_abs_vel * stance_mask).sum(dim=1)
        stance_count = stance_mask.sum(dim=1).clamp(min=1)  # 避免除以0
        swing_vel_sum = (actual_abs_vel * swing_mask).sum(dim=1)
        swing_count = swing_mask.sum(dim=1).clamp(min=1)
        
        self.episode_sums["diag_stance_velocity"] += stance_vel_sum / stance_count
        self.episode_sums["diag_swing_velocity"] += swing_vel_sum / swing_count
        self.episode_sums["diag_mode_id"] += self._mode_id.float()
        self.episode_sums["diag_contact_count"] += self._contact_count
        self.episode_sums["diag_pose_error"] += self._stand_pose_error
        self.episode_sums["diag_masked_action_norm_main"] += self._masked_action_norm_main
        self.episode_sums["diag_masked_action_norm_abad"] += self._masked_action_norm_abad
        self.episode_sums["diag_curriculum_stage"] += self._dr_stage_id
        self.episode_sums["diag_dr_mass_scale"] += self._mass_scale
        self.episode_sums["diag_dr_friction_scale"] += self._friction_scale
        self.episode_sums["diag_dr_main_strength"] += self._main_strength_scale
        self.episode_sums["diag_dr_abad_strength"] += self._abad_strength_scale
        self.episode_sums["diag_fault_active"] += self._fault_mask.any(dim=1).float()
        self.episode_sums["diag_fault_strength"] += self._fault_strength_scale.min(dim=1).values
        self.episode_sums["diag_obs_latency_steps"] += self._obs_latency_steps.float()
        self.episode_sums["diag_push_events"] += self._push_events_step
        self.episode_sums["diag_terrain_level"] += self._terrain_level
        self.episode_sums["diag_action_nan_count"] += action_nan_count
        
        self.last_main_drive_vel = main_drive_vel.clone()

        return total_reward

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        """
        =================================================================
        【判斷是否結束】
        =================================================================
        
        強化學習中的「Episode」（回合）什麼時候結束？
        
        1. 超時：玩太久了（例如 30 秒），強制結束
        2. 終止：發生嚴重問題（摔倒、飛走、物理爆炸），提前結束
        
        【為什麼要區分這兩種？】
        • 超時 = 正常結束，不代表失敗
        • 終止 = 失敗！AI 要學會避免這種情況
        
        返回：
            terminated: 哪些環境因為「失敗」而結束
            time_out: 哪些環境因為「超時」而結束
        """
        # 【超時檢查】已經玩了最大時間步數了嗎？
        time_out = self.episode_length_buf >= self.max_episode_length - 1

        # 初始化終止標記（全部設為 False，等等再根據條件設為 True）
        terminated = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)

        # 讀取機器人當前狀態
        root_pos = self.robot.data.root_pos_w    # 機身位置
        root_vel = self.robot.data.root_lin_vel_w # 機身速度
        
        # =================================================================
        # 終止條件 1：物理模擬爆炸（出現 NaN 或 Inf）
        # =================================================================
        # NaN = Not a Number（計算錯誤的結果）
        # Inf = Infinity（無限大）
        # 這些都是模擬器出問題的徵兆，必須立即終止
        pos_invalid = torch.any(torch.isnan(root_pos) | torch.isinf(root_pos), dim=1)
        vel_invalid = torch.any(torch.isnan(root_vel) | torch.isinf(root_vel), dim=1)
        
        # =================================================================
        # 終止條件 2：速度過快（物理失控）
        # =================================================================
        # 如果速度超過 30 m/s，肯定是出問題了（正常機器人不可能這麼快）
        vel_too_fast = torch.any(torch.abs(root_vel) > 30.0, dim=1)

        # =================================================================
        # 終止條件 3：翻車（傾斜太大）
        # =================================================================
        # 使用之前計算的 body_tilt 來判斷
        # ★★★ 放寬到 1.5（約 115 度），配合 config 中的 max_tilt_magnitude ★★★
        if hasattr(self, '_body_tilt'):
            max_tilt = float(self._get_stage_value("stage_max_tilt_magnitude", getattr(self.cfg, 'max_tilt_magnitude', 2.0)))
            flipped_over = self._body_tilt > max_tilt
        else:
            # 回退方案：第一次調用時可能還沒有 _body_tilt
            gravity_alignment = torch.sum(
                self.projected_gravity * self.reference_projected_gravity, dim=1
            )
            flipped_over = gravity_alignment < -0.5  # 放寬

        # =================================================================
        # 終止條件 4：高度異常
        # =================================================================
        base_height = root_pos[:, 2]   # 機身高度（Z 座標）
        min_height = float(self._get_stage_value("stage_min_base_height", getattr(self.cfg, 'min_base_height', -0.05)))
        if self._curriculum_stage == 1:
            min_height = float(getattr(self.cfg, "stage1_min_base_height", min_height))
        too_low = base_height < min_height  # 使用 config 中的值
        too_high = base_height > float(getattr(self.cfg, "max_base_height", 2.0))  # 飛上天了？
        
        # =================================================================
        # 終止條件 5：身體觸地（摔倒）
        # =================================================================
        # 這是最重要的終止條件！
        # 機器人摔倒了就應該結束，不然它會學會「躺著不動」的偷懶策略
        body_contact_terminated = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        if self.cfg.terminate_on_body_contact and hasattr(self, '_body_contact'):
            body_contact_terminated = self._body_contact

        # 啟動保護期：避免 reset 剛落地/數值瞬態造成「一出生就死亡」
        grace_steps = int(self._get_stage_value("stage_termination_grace_steps", getattr(self.cfg, "termination_grace_steps", 0)))
        if self._curriculum_stage == 1:
            grace_steps = max(grace_steps, int(getattr(self.cfg, "stage1_termination_grace_steps", grace_steps)))
        if grace_steps > 0:
            in_grace = self.episode_length_buf < grace_steps
            flipped_over = flipped_over & (~in_grace)
            too_low = too_low & (~in_grace)
            body_contact_terminated = body_contact_terminated & (~in_grace)
        
        # 每隔一段時間打印一次終止原因統計
        if not hasattr(self, '_term_debug_counter'):
            self._term_debug_counter = 0
        self._term_debug_counter += 1
        if self._term_debug_counter % 1000 == 1:
            print(f"[Term Debug] pos_invalid: {pos_invalid.sum().item()}, "
                  f"vel_invalid: {vel_invalid.sum().item()}, "
                  f"vel_too_fast: {vel_too_fast.sum().item()}, "
                  f"flipped: {flipped_over.sum().item()}, "
                  f"too_low: {too_low.sum().item()}, "
                  f"too_high: {too_high.sum().item()}, "
                  f"body_contact: {body_contact_terminated.sum().item()}, "
                  f"base_h_mean: {base_height.mean().item():.3f}")
        
        terminated = pos_invalid | vel_invalid | vel_too_fast | flipped_over | too_low | too_high | body_contact_terminated

        return terminated, time_out

    def _reset_idx(self, env_ids: Sequence[int] | None):
        """
        【重置環境】
        
        當一個環境結束（超時或終止）後，需要「重置」它：
        • 把機器人放回起點
        • 清除所有狀態
        • 給一個新的速度命令
        
        這樣這個環境就可以開始新的一輪訓練了！
        
        參數：
            env_ids: 需要重置的環境編號列表
        """
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES  # 如果沒指定，就重置全部

        # super() 會重置 episode_length_buf，因此先保存「本回合實際步數」供 logging 正規化
        episode_len_before_reset = self.episode_length_buf[env_ids].clone().float().clamp(min=1.0)
        super()._reset_idx(env_ids)  # 呼叫父類別的重置方法

        num_reset = len(env_ids)
        env_ids_tensor = self._as_env_id_tensor(env_ids)

        # 重置關節狀態 - 使用配置文件中定義的默認位置
        joint_pos = self.robot.data.default_joint_pos[env_ids].clone()
        joint_vel = torch.zeros((num_reset, self.robot.num_joints), device=self.device)
        
        # Debug: 打印第一次重置時的初始關節位置
        if not hasattr(self, '_printed_init_pos'):
            self._printed_init_pos = True
            print("\n[DEBUG] Initial joint positions from config:")
            joint_names = self.robot.data.joint_names
            for i, name in enumerate(joint_names):
                pos_deg = joint_pos[0, i].item() * 180 / math.pi
                print(f"  {name}: {joint_pos[0, i].item():.3f} rad ({pos_deg:.1f}°)")
            print("")

        # 減少隨機擾動
        joint_pos += sample_uniform(-0.02, 0.02, joint_pos.shape, device=self.device)
        # ABAD joints reset to the configured rest pose; policy commands offsets from here.
        abad_rest_reset = self._abad_rest_pos.expand(num_reset, -1)
        joint_pos[:, self._abad_indices] = abad_rest_reset
        joint_vel[:, self._abad_indices] = 0.0
        # Damper/spring-leg joints reset exactly to their passive rest pose, with zero velocity.
        damper_rest_reset = self._damper_rest_pos.expand(num_reset, -1)
        joint_pos[:, self._damper_indices] = damper_rest_reset
        joint_vel[:, self._damper_indices] = 0.0

        # 重置根狀態
        default_root_state = self.robot.data.default_root_state[env_ids].clone()
        default_root_state[:, :3] += self._terrain.env_origins[env_ids]

        default_root_state[:, 0] += sample_uniform(-0.1, 0.1, (num_reset,), device=self.device)
        default_root_state[:, 1] += sample_uniform(-0.1, 0.1, (num_reset,), device=self.device)

        # 初始 yaw 隨機化（預設關閉，避免姿態偏置造成「一出生就死亡」）
        if getattr(self.cfg, "randomize_initial_yaw", False):
            yaw_range = getattr(self.cfg, "initial_yaw_range", [-0.20, 0.20])
            yaw_low = float(yaw_range[0])
            yaw_high = float(yaw_range[1])
            if yaw_low > yaw_high:
                yaw_low, yaw_high = yaw_high, yaw_low

            random_yaw = sample_uniform(yaw_low, yaw_high, (num_reset,), device=self.device)
            zeros = torch.zeros_like(random_yaw)
            yaw_quat = math_utils.quat_from_euler_xyz(zeros, zeros, random_yaw)

            # q_out = q_yaw * q_default（保留原本姿態，只繞世界 Z 轉）
            q_default = default_root_state[:, 3:7].clone()
            w1, x1, y1, z1 = yaw_quat.unbind(dim=1)
            w2, x2, y2, z2 = q_default.unbind(dim=1)
            q_out = torch.stack(
                (
                    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                ),
                dim=1,
            )
            q_out = q_out / torch.linalg.norm(q_out, dim=1, keepdim=True).clamp(min=1e-6)
            default_root_state[:, 3:7] = q_out

        # 寫入模擬
        self.robot.write_root_pose_to_sim(default_root_state[:, :7], env_ids)
        self.robot.write_root_velocity_to_sim(default_root_state[:, 7:], env_ids)
        self.robot.write_joint_state_to_sim(joint_pos, joint_vel, None, env_ids)

        # 重置內部緩衝
        self.joint_pos[env_ids] = joint_pos
        self.joint_vel[env_ids] = joint_vel

        self.actions[env_ids] = 0.0
        self.last_actions[env_ids] = 0.0
        self.last_main_drive_vel[env_ids] = 0.0  # 從零開始
        self._requested_target_drive_vel[env_ids] = 0.0
        self._requested_target_abad_pos[env_ids_tensor] = abad_rest_reset
        self._target_drive_vel[env_ids] = 0.0
        self._target_abad_pos[env_ids_tensor] = abad_rest_reset
        if self._sim2real_command_delay_steps:
            self._drive_command_delay_history[env_ids_tensor] = 0.0
            self._abad_command_delay_history[env_ids_tensor] = abad_rest_reset.unsqueeze(1)
        self.robot.set_joint_velocity_target(
            self._target_drive_vel[env_ids_tensor],
            joint_ids=self._main_drive_indices,
            env_ids=env_ids_tensor,
        )
        self.robot.set_joint_position_target(abad_rest_reset, joint_ids=self._abad_indices, env_ids=env_ids_tensor)
        self._reset_torsion_spring_backend(env_ids_tensor)
        self._base_velocity[env_ids] = 0.0
        
        # 重置模式與側移 state machine 狀態
        self._mode_id[env_ids] = 4
        self._mode_fwd[env_ids] = False
        self._mode_lat[env_ids] = False
        self._mode_diag[env_ids] = False
        self._mode_yaw[env_ids] = False
        self._is_lateral_mode[env_ids] = False
        self._is_lateral_preparing[env_ids] = False
        self._lateral_ready[env_ids] = False
        self._lateral_gait_phase[env_ids] = 0.0
        self._lateral_fsm_state[env_ids] = 0
        self._lateral_state_time[env_ids] = 0.0
        self._lateral_timeout_cooldown[env_ids] = 0
        self._contact_count[env_ids] = 0.0
        self._stand_pose_error[env_ids] = 0.0
        self._roll_rms[env_ids] = 0.0
        self._pitch_rms[env_ids] = 0.0
        self._yaw_slip_proxy[env_ids] = 0.0
        self._body_contact[env_ids] = False
        self._body_tilt[env_ids] = 0.0
        self._forward_stance_frac_ema[env_ids] = float(
            getattr(self.cfg, "forward_duty_target", self.cfg.stance_duty_cycle)
        )
        self._forward_vel_ratio_proxy[env_ids] = 0.0
        self._forward_transition_weight[env_ids] = 0.0
        self._action_warmup_scale[env_ids] = 0.0
        self._push_events[env_ids] = 0.0
        self._push_events_step[env_ids] = 0.0
        self._current_leg_in_stance[env_ids] = False
        self._obs_history[env_ids] = 0.0
        self._policy_obs_history[env_ids] = 0.0
        self._main_strength_scale_per_leg[env_ids] = 1.0
        self._abad_strength_scale_per_leg[env_ids] = 1.0
        self._fault_mask[env_ids] = False
        self._fault_strength_scale[env_ids] = 1.0

        # 隨機化步態相位
        self.gait_phase[env_ids] = sample_uniform(0, 2 * math.pi, (num_reset,), device=self.device)

        # 更新 stage 並套用課程配置
        stage = self._update_curriculum_stage()
        self._apply_terrain_curriculum_if_available(stage)

        # 每回合重採樣 DR 參數
        self._sample_domain_randomization(env_ids)

        # 採樣新的速度命令
        # ★★★ 外部控制時不重新採樣命令，保持用戶設置的命令 ★★★
        if not self.external_control:
            self._resample_commands(env_ids)

        # ===== TensorBoard Logging =====
        # 計算並記錄 episode 獎勵總和到 extras["log"]
        # RSL-RL 的 Logger 會自動從 extras["log"] 讀取並寫入 TensorBoard
        extras = dict()
        mean_episode_len_steps = torch.mean(episode_len_before_reset).item()
        
        for key in self.episode_sums.keys():
            # 計算被重置環境的平均 episode 指標，並強制轉成有限 float，
            # 確保 TensorBoard 不會因 nan/inf 或裝置 tensor 而漏記。
            episodic_sum_avg = torch.mean(self.episode_sums[key][env_ids])
            if key.startswith("diag_"):
                value = episodic_sum_avg / max(mean_episode_len_steps, 1.0)
            else:
                value = episodic_sum_avg / self.max_episode_length_s
            value = torch.nan_to_num(value.detach(), nan=0.0, posinf=0.0, neginf=0.0).item()
            extras["Episode_Reward/" + key] = value
        
        # 初始化 extras["log"] 並更新
        self.extras["log"] = dict()
        self.extras["log"].update(extras)
        
        # 記錄終止原因統計
        termination_extras = dict()
        termination_extras["Episode_Termination/terminated"] = torch.count_nonzero(self.reset_terminated[env_ids]).item()
        termination_extras["Episode_Termination/time_out"] = torch.count_nonzero(self.reset_time_outs[env_ids]).item()
        self.extras["log"].update(termination_extras)
        
        # 重置獎勵追蹤 (在記錄後重置)
        for key in self.episode_sums:
            self.episode_sums[key][env_ids] = 0.0

    # ===================================================================
    # 【調試可視化功能】
    # ===================================================================
    # 這個功能會在模擬畫面上畫出箭頭，幫助我們「看見」機器人的狀態：
    # • 綠色箭頭 = 目標速度（你要它往哪走）
    # • 紅色箭頭 = 實際速度（它實際往哪走）
    # 
    # 如果兩個箭頭方向一致 = 追蹤得很好！
    # 如果兩個箭頭方向不同 = 還在學習中...
    
    def _set_debug_vis_impl(self, debug_vis: bool):
        """
        【開啟或關閉調試可視化】
        
        這是 Isaac Lab 的官方介面，用來控制畫面上的調試標記。
        
        參數：
            debug_vis: True = 顯示箭頭，False = 隱藏箭頭
        """
        if debug_vis:
            # 第一次創建 markers
            if not hasattr(self, "goal_vel_visualizer"):
                # 目標速度箭頭（綠色）- 細長箭頭
                goal_marker_cfg = GREEN_ARROW_X_MARKER_CFG.copy()
                goal_marker_cfg.prim_path = "/Visuals/Command/velocity_goal"
                goal_marker_cfg.markers["arrow"].scale = (0.8, 0.25, 0.25)  # 長=0.8, 寬高=0.25
                self.goal_vel_visualizer = VisualizationMarkers(goal_marker_cfg)
                
                # 實際速度箭頭（紅色）- 細長箭頭
                current_marker_cfg = RED_ARROW_X_MARKER_CFG.copy()
                current_marker_cfg.prim_path = "/Visuals/Command/velocity_current"
                current_marker_cfg.markers["arrow"].scale = (0.8, 0.2, 0.2)  # 稍小以區分
                self.current_vel_visualizer = VisualizationMarkers(current_marker_cfg)
                
                print("[可視化] Debug visualization markers 創建成功")
                print("   綠色箭頭 = 目標速度方向")
                print("   紅色箭頭 = 實際速度方向")
            
            # 設置可見
            self.goal_vel_visualizer.set_visibility(True)
            self.current_vel_visualizer.set_visibility(True)
        else:
            # 隱藏 markers
            if hasattr(self, "goal_vel_visualizer"):
                self.goal_vel_visualizer.set_visibility(False)
                self.current_vel_visualizer.set_visibility(False)
    
    def _debug_vis_callback(self, event):
        """
        【更新調試箭頭】每一幀都會被呼叫
        
        這個函數會：
        1. 讀取機器人當前位置
        2. 計算目標速度和實際速度的方向
        3. 更新箭頭的位置和旋轉
        
        這樣箭頭就會跟著機器人移動，並且指向正確的方向！
        
        ★★★ 原地旋轉 vs 側移 的視覺區分 ★★★
        
        【側移命令】(vx≈0, vy≠0, wz=0)
        - 箭頭「固定」指向左或右
        - 靜止不動的箭頭 = 線性移動
        
        【旋轉命令】(vx=0, vy=0, wz≠0)  
        - 箭頭會「持續繞圈旋轉」！
        - 逆時針命令 (wz>0)：箭頭逆時針轉
        - 順時針命令 (wz<0)：箭頭順時針轉
        - 旋轉的箭頭 = 旋轉命令！
        """
        # 檢查機器人是否已初始化
        if not self.robot.is_initialized:
            return
        
        # 獲取機器人位置（箭頭起點在機器人上方）
        base_pos_w = self.robot.data.root_pos_w.clone()
        base_pos_w[:, 2] += 0.5  # 箭頭高度
        
        # 計算目標速度箭頭的縮放和旋轉
        # 傳入完整命令 (vx, vy, wz) 以便處理旋轉視覺化
        goal_arrow_scale, goal_arrow_quat = self._resolve_xy_velocity_to_arrow(
            self.commands[:, :2], is_goal=True, ang_vel=self.commands[:, 2]
        )
        
        # 計算實際速度箭頭的縮放和旋轉
        current_arrow_scale, current_arrow_quat = self._resolve_xy_velocity_to_arrow(
            self.base_lin_vel[:, :2], is_goal=False, ang_vel=self.base_ang_vel[:, 2]
        )
        
        # 更新可視化 markers
        self.goal_vel_visualizer.visualize(base_pos_w, goal_arrow_quat, goal_arrow_scale)
        
        # 實際速度箭頭稍微高一點，避免重疊
        base_pos_w_current = base_pos_w.clone()
        base_pos_w_current[:, 2] += 0.1
        self.current_vel_visualizer.visualize(base_pos_w_current, current_arrow_quat, current_arrow_scale)
    
    def _resolve_xy_velocity_to_arrow(self, xy_velocity: torch.Tensor, is_goal: bool = True, ang_vel: torch.Tensor = None) -> tuple[torch.Tensor, torch.Tensor]:
        """
        【把速度向量轉換成箭頭的外觀】
        
        這個函數計算箭頭應該「多長」和「指向哪裡」。
        
        參數：
            xy_velocity: XY 方向的速度向量 [環境數, 2]
            is_goal: 是不是目標速度的箭頭？
                    （True = 綠色目標箭頭，False = 紅色實際箭頭）
            ang_vel: 角速度 wz [環境數]（可選，用於旋轉可視化）
        
        返回：
            arrow_scale: 箭頭的大小 [環境數, 3]（長、寬、高）
            arrow_quat: 箭頭的旋轉（四元數格式）[環境數, 4]
        
        ★★★ 視覺區分：側移 vs 旋轉 ★★★
        
        【側移】箭頭固定指向移動方向
        ┌─────────────────────────────┐
        │    ← ← ← 🤖                 │  向左側移：箭頭靜止指左
        │            → → →           │  向右側移：箭頭靜止指右
        └─────────────────────────────┘
        
        【旋轉】箭頭持續繞圈轉動！
        ┌─────────────────────────────┐
        │      ↖ ↑ ↗                  │  
        │    ←  🤖  →   逆時針：      │  箭頭逆時針繞圈
        │      ↙ ↓ ↘                  │  
        └─────────────────────────────┘
        
        這樣一眼就能看出：
        - 箭頭不動 = 線性移動命令
        - 箭頭繞圈 = 旋轉命令！
        """
        # 基礎縮放：只改變長度，寬高固定
        if is_goal:
            base_length = 0.8   # 綠色目標箭頭基礎長度
            width_height = 0.25  # 固定寬高
        else:
            base_length = 0.8   # 紅色實際箭頭基礎長度
            width_height = 0.2  # 固定寬高（稍小）
        
        # 計算 XY 速度大小
        speed = torch.linalg.norm(xy_velocity, dim=1)
        
        # 判斷是否為「純旋轉」命令（XY 速度很小，但有角速度）
        is_pure_rotation = (speed < 0.05)  # XY 速度閾值
        
        # 處理角速度可視化
        if ang_vel is not None:
            # 對於純旋轉命令，用 |wz| 來決定箭頭長度
            rotation_speed = torch.abs(ang_vel)
            # 純旋轉時使用角速度決定長度，否則使用線速度
            effective_speed = torch.where(is_pure_rotation, rotation_speed * 0.5, speed)
        else:
            effective_speed = speed
        
        # 箭頭長度根據速度調整：最小 0.3 倍，速度加成 2.0x
        length_scale = base_length * (0.3 + effective_speed * 2.0)
        
        # 創建 scale tensor: [length, width, height]
        arrow_scale = torch.zeros(xy_velocity.shape[0], 3, device=self.device)
        arrow_scale[:, 0] = length_scale  # 長度隨速度變化
        arrow_scale[:, 1] = width_height  # 寬度固定
        arrow_scale[:, 2] = width_height  # 高度固定
        
        # =====================================================================
        # 箭頭方向計算 - 只使用 YAW 角度，忽略 pitch/roll
        # =====================================================================
        # 
        # ★★★ 重要修正 ★★★
        # 之前的方法用 quat_apply 會把 pitch/roll 也應用上去，
        # 導致當機器人晃動時，箭頭方向會瘋狂抖動甚至反向！
        # 
        # 正確做法：只提取 yaw 角度，用純 yaw 旋轉來轉換速度向量
        # 這樣箭頭才會穩定地指向機器人的本體坐標系方向
        #
        
        # 獲取機器人的姿態四元數
        base_quat_w = self.robot.data.root_quat_w
        
        # ★★★ 只提取 YAW 角度（忽略 pitch 和 roll）★★★
        # Isaac Lab 四元數格式: [w, x, y, z]
        w = base_quat_w[:, 0]
        x = base_quat_w[:, 1]
        y = base_quat_w[:, 2]
        z = base_quat_w[:, 3]
        base_yaw = torch.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        
        # 計算本體座標系速度的方向角度（相對於機器人前方）
        # atan2(vy, vx) 給出本體座標系中的速度方向
        body_heading = torch.atan2(xy_velocity[:, 1], xy_velocity[:, 0])
        
        # 世界座標系的方向 = 機器人 yaw + 本體速度方向
        linear_world_angle = base_yaw + body_heading
        
        # 處理純旋轉的特殊情況
        if ang_vel is not None:
            # 使用模擬時間讓箭頭持續旋轉
            sim_time = self.episode_length_buf.float() * self.cfg.sim.dt * self.cfg.decimation
            
            # 純旋轉時的角度：箭頭以 wz 速度持續旋轉（相對於機器人朝向）
            rotation_angle = ang_vel * sim_time * 2.0  # 乘以 2 讓旋轉更明顯
            
            # 純旋轉時的世界座標系角度（繞圈動畫）
            rotation_world_angle = base_yaw + rotation_angle
            
            # 根據是否純旋轉選擇角度
            world_heading = torch.where(is_pure_rotation, rotation_world_angle, linear_world_angle)
        else:
            world_heading = linear_world_angle
        
        # 創建只有 yaw 旋轉的四元數（箭頭永遠水平）
        zeros = torch.zeros_like(world_heading)
        arrow_quat = math_utils.quat_from_euler_xyz(zeros, zeros, world_heading)
        
        return arrow_scale, arrow_quat
