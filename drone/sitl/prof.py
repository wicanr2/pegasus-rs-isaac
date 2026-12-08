"""Pegasus 每個物理步的 Python 計時：以包裝類別方法的方式累計各段耗時，不改 Pegasus 原始碼。

分類：
  read_state     Vehicle.update_state：讀機身位姿與速度
  sensors        Vehicle.update_sensors：IMU、GPS、氣壓計、磁力計
  backend_state  Vehicle.update_sim_state：把狀態交給 backend
  dynamics       Multirotor.update 扣掉 backend.update：推力、阻力、施力、旋翼動畫
  mavlink_wait   PX4MavlinkBackend.poll_mavlink_messages：收訊息，lockstep 時含等待飛控
  mavlink_send   send_sensor_msgs、send_gps_msgs、send_heartbeat
  backend_other  backend.update 扣掉 mavlink_wait 與 mavlink_send
python_total 是以上各段的和，python_compute 再扣掉 mavlink_wait。

--impl rs 時 fly.py 自己用 add() 記錄：read_state（Isaac 讀取）、rs_step（整個 Core.step）、apply（Isaac 寫入）；
結束時以 Core.stats() 的 mavlink_wait 拆出 rs_compute = rs_step − mavlink_wait。
"""
import time

ACC = {}
CNT = {}


def add(key, dt):
    ACC[key] = ACC.get(key, 0.0) + dt
    CNT[key] = CNT.get(key, 0) + 1


def _wrap(cls, name, key):
    orig = getattr(cls, name)

    def wrapped(self, *args, **kwargs):
        t = time.perf_counter()
        try:
            return orig(self, *args, **kwargs)
        finally:
            add(key, time.perf_counter() - t)

    wrapped.__wrapped__ = orig
    setattr(cls, name, wrapped)


def install():
    from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend
    from pegasus.simulator.logic.vehicles.multirotor import Multirotor
    from pegasus.simulator.logic.vehicles.vehicle import Vehicle

    _wrap(Vehicle, "update_state", "read_state")
    _wrap(Vehicle, "update_sensors", "sensors")
    _wrap(Vehicle, "update_sim_state", "backend_state")
    _wrap(Multirotor, "update", "multirotor_update")
    _wrap(PX4MavlinkBackend, "update", "backend_update")
    _wrap(PX4MavlinkBackend, "poll_mavlink_messages", "mavlink_wait")
    for n in ("send_sensor_msgs", "send_gps_msgs", "send_heartbeat"):
        _wrap(PX4MavlinkBackend, n, "mavlink_send")


def snapshot(rs_wait=None):
    """回傳目前累計值（秒）與呼叫次數，含推導出的 dynamics 與 backend_other。rs_wait 是 Core 統計的等待秒數。"""
    acc = dict(ACC)
    if "multirotor_update" in acc:
        mu = acc.pop("multirotor_update", 0.0)
        bu = acc.pop("backend_update", 0.0)
        acc["dynamics"] = mu - bu
        acc["backend_other"] = bu - acc.get("mavlink_wait", 0.0) - acc.get("mavlink_send", 0.0)
    if rs_wait is not None:
        acc["mavlink_wait"] = rs_wait
        acc["rs_compute"] = acc.pop("rs_step", 0.0) - rs_wait
    acc["python_total"] = sum(v for k, v in acc.items())
    # mavlink_wait 在 lockstep 時大多是等 PX4 算完回傳致動命令，不算 Python 計算
    acc["python_compute"] = acc["python_total"] - acc.get("mavlink_wait", 0.0)
    return {"seconds": acc, "calls": dict(CNT)}


def reset():
    ACC.clear()
    CNT.clear()
