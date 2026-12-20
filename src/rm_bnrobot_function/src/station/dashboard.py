import math, time
from .widgets import write, RED, GREEN, AMBER, FG, MUTED, BLUE
from PyQt5.QtCore import Qt
from .telemetry import seconds, yaw

STATES = {
    "checking_orbit": "检查圆弧",
    "orbit_blocked": "圆周巡检受阻",
    "through_incomplete": "仍有途经点未通过",
    "waiting_observations": "等待障碍物观测",
    "recovering": "自动脱困",
    "waiting_mapping": "等待建图",
    "waiting": "等待 / 停留",
    "waiting_server": "等待 Nav2",
    "waiting_motion": "等待底盘",
    "waiting_localization": "等待定位",
    "sending": "下发中",
    "executing": "导航中",
    "complete": "已完成",
    "failed": "导航失败",
    "rejected": "目标被拒绝",
    "paused": "已暂停",
    "stopped": "已取消",
    "ready": "配置就绪",
    "emergency": "急停",
}
EXPLORE = {
    "waiting_client": "等待客户端",
    "waiting_map": "等待 SLAM 地图",
    "waiting_motion": "等待底盘",
    "waiting_costmap": "等待代价地图",
    "waiting_pose": "等待定位",
    "pose_out_of_map": "定位超出地图",
    "inactive": "未启用",
    "paused": "已暂停",
    "waiting_destination": "等待探索目的地",
    "destination_reached": "已到达",
    "destination_blocked": "目的地被占用",
    "replanning": "正在换目标",
    "navigating": "探索中",
    "no_reachable_frontiers": "没有可达前沿",
}


class Dashboard:
    def refresh(self):
        b = self.bus
        v = self.map_view
        msg = b.get("map", math.inf)
        if msg and msg is not v.message:
            v.show_map(msg)
        pose = b.tf("base_link") if b.get("lio", 0.65) else None
        od = b.get("odom", 0.6)
        a = b.tf("odom")
        velocity = (0.0, 0.0)
        if od and a:
            speed = od.twist.twist.linear
            c, s = math.cos(a[3]), math.sin(a[3])
            velocity = (c * speed.x - s * speed.y, s * speed.x + c * speed.y)
        v.refresh(pose, velocity)

    def monitor_tick(self):
        b = self.bus
        v = self.map_view
        state = b.get("status", 1.5)

        def val(key, t="—", color=FG):
            write(self.values[key], t, color)

        self.clock_label.setText(time.strftime("%H:%M:%S"))
        dry = b.params.get("dry_run")
        write(
            self.env,
            (
                "仿真 · DRY RUN"
                if dry is True
                else (
                    "实机 · CAN"
                    if dry is False
                    else ("仿真时钟 · 待核验" if self.sim else "系统时钟 · 待核验")
                )
            ),
            BLUE if dry is True else AMBER,
        )
        tree = b.params.get("default_nav_to_pose_bt_xml")
        write(
            self.strategy,
            ("快速避障" if "/fast_" in tree else "标准导航") if tree else "策略待确认",
            BLUE if tree else MUTED,
        )
        write(
            self.connected,
            "●  导航在线" if state else "●  导航离线",
            GREEN if state else AMBER,
        )
        locked = state.emergency_stop if state else None
        if state and self.pending_stop is not None and self.pending_stop == locked:
            self.note("导航端已确认急停" if locked else "导航端已解除，任务保持暂停")
            self.pending_stop = None
        lock_text = (
            "待确认急停"
            if self.pending_stop is True
            else (
                "等待解除反馈"
                if self.pending_stop is False
                else "急停已锁定" if locked else "急停状态未知" if not state else ""
            )
        )
        write(
            self.lock,
            lock_text,
            RED if locked or self.pending_stop is not None else AMBER,
        )
        self.release.setVisible(bool(locked))
        self.release.setEnabled(self.pending_stop is None)
        val("estop", lock_text or "未触发", RED if locked else MUTED)
        can_send = bool(state and not self.busy)
        self.apply.setEnabled(can_send and not locked and self.pending_stop is None)
        self.start.setEnabled(
            self.apply.isEnabled()
            and not (
                self.applied
                and not state.paused
                and (
                    state.active or state.state in ("waiting", "sending", "recovering")
                )
            )
        )
        self.pause.setEnabled(can_send and not locked and not state.paused)
        self.stop.setEnabled(can_send and not locked)
        self.start.setText(
            "继续导航"
            if state and state.paused and self.applied and state.state == "paused"
            else (
                "更新并开始"
                if state and state.active and not self.applied
                else "开始导航"
            )
        )
        if state:
            key = (state.mode, state.state, state.point_name, state.message)
            if key != self.last_client_state:
                if state.message:
                    self.note(state.message)
                self.last_client_state = key
            write(
                self.state_label,
                STATES.get(state.state, state.state),
                (
                    RED
                    if state.state in ("emergency", "failed", "rejected")
                    else GREEN if state.active or state.state == "complete" else BLUE
                ),
            )
            self.state_label.setToolTip(state.message)
            target = state.target
            v.active = (
                (target.goal_x, target.goal_y)
                if state.active or state.state in ("sending", "recovering")
                else None
            )
            dist = (
                f"  ·  剩余 {state.distance_remaining:.2f} m"
                if state.active and state.distance_remaining >= 0
                else ""
            )
            target_text = state.point_name or (
                f"({target.goal_x:.2f}, {target.goal_y:.2f})" if v.active else "—"
            )
            write(self.target_label, target_text[:24] + dist)
            if state.active and self.run_start is None:
                self.run_start = b.clock()
            if state.state in ("stopped", "ready", "complete", "failed"):
                self.run_start = None
            if self.applied:
                total = state.point_count
                done = min(state.point_index, total)
                if state.state == "complete" and state.mode == "manual":
                    done = total
                write(
                    self.progress_text,
                    (
                        f"已完成  {done} / {total}"
                        if state.mode == "test"
                        else STATES.get(state.state, state.state)
                    ),
                )
                self.progress.setValue(int(100 * done / max(total, 1)))
                v.completed = done if state.mode == "test" else 0
                for i in range(self.list.count()):
                    item = self.list.item(i)
                    tag = (
                        "done"
                        if i < v.completed
                        else (
                            "now"
                            if state.active
                            and item.data(Qt.UserRole)[0] == state.point_name
                            else None
                        )
                    )
                    if item.data(Qt.UserRole + 1) != tag:
                        item.setData(Qt.UserRole + 1, tag)
        else:
            write(self.state_label, "状态未知", AMBER)
            self.target_label.clear()
            v.active = None
            self.applied = False
            self.run_start = None
        self.elapsed.setText(
            f"{int(max(0,b.clock()-self.run_start))//60:02}:{int(max(0,b.clock()-self.run_start))%60:02}"
            if self.run_start is not None
            else ""
        )
        self.last_status = state
        if self.mode.currentData() in ("explore", "explore_goal"):
            info = b.report("explore")
            self.explore_label.setText(
                (
                    EXPLORE.get(info.get("state"), "等待探索器")
                    + f" · 前沿 {info.get('frontiers',0)}\n到达 {info.get('completed',0)}   失败 {info.get('failed',0)}"
                )
                if info
                else "需要以 explore 模式启动"
            )
            if self.mode.currentData() == "explore":
                v.show_points(
                    [("next", *info["goal"], 0.0)] if info.get("goal") else [], False
                )
        od = b.get("odom", 0.6)
        lio = b.get("lio", 0.6)
        velocity = od.twist.twist.linear if od else None
        self.meter.push((velocity.x, velocity.y) if velocity else None)
        val(
            "velocity",
            f"{velocity.x:+.2f} / {velocity.y:+.2f} m/s" if velocity else "—",
        )
        if v.robot:
            x, y, z, a = v.robot
            val("xy", f"{x:.2f} / {y:.2f} m")
            val("height", f"{z:.2f} m / {math.degrees(a):.1f}°")
            val(
                "direction",
                (
                    f"{math.degrees(math.atan2(v.vel[1],v.vel[0])):.1f}°"
                    if math.hypot(*v.vel) > 0.025
                    else "—"
                ),
            )
            val("tf", "有效", GREEN)
        else:
            for k in ["xy", "height", "direction", "tf"]:
                val(k)
        omega = "—"
        if lio:
            t = seconds(lio.header.stamp)
            y = yaw(lio.pose.pose.orientation)
            if self.last_yaw and 0.001 < t - self.last_yaw[0] < 0.6:
                omega = f"{math.remainder(y-self.last_yaw[1],math.tau)/(t-self.last_yaw[0]):+.2f} rad/s"
            self.last_yaw = (t, y)
        val("omega", omega)
        spin = b.data("spin")
        duration = b.params.get("spin_duration")
        start = b.spin_start
        eta = (
            f" · 约 {max(0,duration-b.clock()+start):.1f}s"
            if spin and duration and start is not None
            else ""
        )
        val(
            "spin",
            "自旋中" + eta if spin else "待命" if spin is False else "—",
            AMBER if spin else FG,
        )
        val("lio", "在线" if lio else "无数据", GREEN if lio else AMBER)
        reg = b.report("reg")
        mapping = b.data("mapping", math.inf)
        loc = (
            "TF 不可用"
            if not v.robot
            else (
                ("建图中" if mapping else "等待建图")
                if self.exploring
                else (
                    "配准正常"
                    if reg.get("accepted")
                    else "配准未通过" if reg else "等待配准"
                )
            )
        )
        val("loc", loc, GREEN if loc in ("建图中", "配准正常") else AMBER)
        val(
            "gicp",
            ("接受" if reg["accepted"] else "拒绝") if "accepted" in reg else "—",
        )
        val("inlier", f"{reg['inlier_ratio']:.1%}" if "inlier_ratio" in reg else "—")
        val("fitness", f"{reg['fitness_m2']:.5f}" if "fitness_m2" in reg else "—")
        val("mapping", "就绪" if mapping else "等待" if mapping is False else "—")
        if v.message:
            i = v.message.info
            val("map", f"{i.width} × {i.height}")
            val("grid", f"{i.resolution:.3f} m")
        if self.exploring:
            self.save_map.setEnabled(
                bool(mapping and self.maps.service_is_ready() and not self.map_pending)
            )
            try:
                import json

                info = json.loads(b.data("pgo", math.inf) or "{}")
                val(
                    "keyframes",
                    f"{info['keyframes']} / {info['loops']}" if info else "—",
                )
            except (ValueError, KeyError, TypeError):
                val("keyframes")
            val("frontiers", str(b.report("explore").get("frontiers", "—")))
        plan = b.get("plan", 4.0)
        val("plan", f"{len(plan.poses)} 点" if plan and v.active else "—")
        for k, cloud, frame in [
            ("scan", "primary", "mid360"),
            ("scan2", "secondary", "mid360_secondary"),
        ]:
            scan = b.get(k, 0.55)
            pc = b.get(cloud, 0.75)
            age = b.age(k)
            rate = f"{b.rates[k]:.1f} Hz" if scan and k in b.rates else "—"
            val(
                k,
                (
                    "在线  " + rate
                    if scan
                    else (
                        "超时"
                        if math.isfinite(age)
                        else (
                            "未启用"
                            if k == "scan2" and b.params.get("dual_lidar") is False
                            else "无数据"
                        )
                    )
                ),
                GREEN if scan else AMBER,
            )
            val(k + "freq", rate)
            val(
                k + "delay",
                (
                    f"{1000*(b.clock()-seconds(scan.header.stamp)):.0f} ms"
                    if scan
                    else "—"
                ),
            )
            val(
                k + "last",
                (
                    f"{age*1000:.0f} ms"
                    if age < 10
                    else "> 10 s" if math.isfinite(age) else "—"
                ),
            )
            val(k + "cloud", f"{pc.width*pc.height:,}" if pc else "—")
            val(k + "tf", "有效" if b.tf(frame) else "—")
        permit = b.data("permit", 0.5)
        hp = b.get("hp", 2.0)
        cmd = b.get("cmd", 0.5)
        val("permission", "允许" if permit else "受限" if permit is False else "—")
        val("hp", f"{hp.current_hp} / {hp.maximum_hp}" if hp else "—")
        val(
            "command",
            f"{math.hypot(cmd.linear.x,cmd.linear.y):.2f} m/s" if cmd else "—",
        )
        val("can", f"{b.rates.get('can',0):.1f} Hz" if b.get("can", 0.4) else "无心跳")
        recovery = b.report("recovery")
        val(
            "avoidance",
            (
                "脱困中"
                if recovery.get("active") or state and state.state == "recovering"
                else "待命" if recovery else "—"
            ),
        )
        self.values["avoidance"].setToolTip(str(recovery.get("reason", "")))
        command = b.get("effective", 0.4)
        if "effective" in self.values:
            val(
                "effective",
                (
                    f"{math.hypot(command.linear.x,command.linear.y):.2f} m/s"
                    if command
                    else "—"
                ),
            )
        self.diagnostics.setText(
            (state.message if state else "导航状态超时，检查 ROS 域和导航节点。")
            + "\n"
            + (b.params.get("map_path") or "")
        )
