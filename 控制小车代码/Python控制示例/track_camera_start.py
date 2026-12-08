"""保持底盘静止，寻找能看到两侧黄边的相机姿态。"""

from time import perf_counter

from ep_gimbal import follow_chassis, move_for_aim
from track_drive import MAX_FRAME_AGE, START_FRAMES


INITIAL_VIEW_SECONDS = 5.0
SWEEP_YAW = 12.0


def sweep_link_issue(feed, aim):
    lane = feed.tracking().lane
    now = perf_counter()
    if lane is None or now - lane.received_at > MAX_FRAME_AGE:
        return "图传未更新，结束本次云台扫视 · 底盘保持静止"
    if not aim.has_fresh_feedback(now):
        return "云台角度未更新，结束本次扫视 · 底盘保持静止"
    return None


def wait_for_track(feed, aim, stop, pitch, yaw, since, timeout, *, confirm_route=False):
    deadline = perf_counter() + timeout
    last_stamp = None
    last_interruption = None
    consecutive = 0
    while not stop.is_set():
        snapshot = feed.tracking()
        lane = snapshot.lane
        now = perf_counter()
        if confirm_route and snapshot.interruption != last_interruption:
            last_interruption = snapshot.interruption
            consecutive = 0
        if (lane is None or lane.received_at < since or now - lane.received_at > MAX_FRAME_AGE
                or not aim.matches(pitch, yaw, now, since)):
            consecutive = 0
        elif last_stamp != lane.received_at:
            last_stamp = lane.received_at
            if lane.pairs and (not confirm_route or not lane.route_fault):
                consecutive += 1
                if consecutive >= START_FRAMES:
                    return True
            else:
                consecutive = 0
        if now >= deadline:
            return False
        stop.wait(min(0.015, deadline - now))
    return False


def find_track_view(ep, feed, aim, stop, report, *, home_pitch, free_mode, follow_mode, home_since):
    """Try the home pose, then one limited sweep. Return a reason if starting is unsafe."""
    report("云台初始位俯仰 {:+g}°、偏航 0° · 等待双黄边".format(home_pitch))
    if wait_for_track(feed, aim, stop, home_pitch, 0, home_since, INITIAL_VIEW_SECONDS, confirm_route=True):
        return None
    if stop.is_set():
        return "手动停止"
    issue = sweep_link_issue(feed, aim)
    if issue:
        return issue
    if not ep.set_robot_mode(mode=free_mode) or ep.get_robot_mode() != free_mode:
        return "未能切入云台自由模式，底盘保持静止"

    report("5 秒内未确认初始视角的双黄边 · 开始扫视")
    down, up = max(-20.0, home_pitch - 5), min(0.0, home_pitch + 5)
    positions = [(pitch, 0.0) for pitch in (down, up) if pitch != home_pitch]
    positions.extend(((home_pitch, -SWEEP_YAW), (home_pitch, SWEEP_YAW)))
    chosen = None
    side_seen = False
    for pitch, yaw in positions:
        if stop.is_set():
            return "手动停止"
        issue = sweep_link_issue(feed, aim)
        if issue:
            return issue
        report("云台搜索 · 俯仰 {:+g}°、偏航 {:+g}°".format(pitch, yaw))
        move_for_aim(ep.gimbal, aim, pitch, yaw, timeout=3)
        since = perf_counter()
        if wait_for_track(feed, aim, stop, pitch, yaw, since, 0.9, confirm_route=yaw == 0):
            if yaw == 0:
                chosen = pitch
                break
            side_seen = True

    if stop.is_set():
        return "手动停止"
    issue = sweep_link_issue(feed, aim)
    if issue:
        return issue
    pitch = home_pitch if chosen is None else chosen
    report("复核正前方视角 · 俯仰 {:+g}°、偏航 0°".format(pitch))
    move_for_aim(ep.gimbal, aim, pitch, timeout=3)
    if stop.is_set():
        return "手动停止"
    follow_chassis(ep, follow_mode)
    if wait_for_track(feed, aim, stop, pitch, 0, perf_counter(), 1.2, confirm_route=True):
        aim.pitch = pitch
        report("已确认双黄边 · 循迹俯仰 {:+g}°".format(pitch))
        return None
    if stop.is_set():
        return "手动停止"
    if pitch != home_pitch:
        issue = sweep_link_issue(feed, aim)
        if issue:
            return issue
        if not ep.set_robot_mode(mode=free_mode) or ep.get_robot_mode() != free_mode:
            return "云台无法切回自由模式，底盘保持静止"
        move_for_aim(ep.gimbal, aim, home_pitch, timeout=3)
        follow_chassis(ep, follow_mode)
    if side_seen:
        return "侧面发现黄线，车头正前方未确认双黄边 · 底盘保持静止"
    return "搜索结束，正前方未确认双黄边 · 底盘保持静止"
