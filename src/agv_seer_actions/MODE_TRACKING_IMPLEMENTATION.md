# Implementation: Mode Tracking & Task Validation

## 🎯 Mục đích
Giải quyết vấn đề **"hoàn thành giả"** khi AGV chuyển từ AUTO → MANUAL → AUTO:
- AGV đang thực hiện task (ví dụ: lùi ra matehan)
- User ấn PAUSE, chuyển MANUAL, thao tác bàn nâng
- Chuyển lại AUTO, AGV **LẦM TƯỞNG** đã hoàn thành task cũ
- Gây nhảy state → sai chu trình

## 🔧 Giải pháp đã implement

### 1. **Tracking Robot Mode**
```python
class RobotMode(Enum):
    AUTO = "auto"
    MANUAL = "manual"
    UNKNOWN = "unknown"
```

**Biến quản lý:**
- `self.robot_mode`: Mode hiện tại (AUTO/MANUAL)
- `self.previous_robot_mode`: Mode trước đó
- `self.task_valid`: Flag đánh dấu task có valid không
- `self.auto_mode_start_time`: Thời điểm bắt đầu ở AUTO mode
- `self.min_auto_duration`: Thời gian tối thiểu ở AUTO để accept completion (2s)
- `self.manual_intervention_flag`: Đánh dấu có manual intervention

### 2. **Subscriber & Callback**

**Subscribe:**
```python
self.robot_mode_sub = rospy.Subscriber(
    f'/{self.agv_name}/robot_status', 
    StringStamped, 
    self.robot_mode_callback
)
```

**Parse mode từ robot_status:**
```python
def robot_mode_callback(self, msg):
    robot_status_dict = json.loads(msg.data)
    mode_str = robot_status_dict.get("detail_status", {}).get("mode", "auto").lower()
    
    if "auto" in mode_str:
        new_mode = RobotMode.AUTO
    elif "manual" in mode_str:
        new_mode = RobotMode.MANUAL
```

### 3. **Handle Mode Change**

#### Case 1: AUTO → MANUAL
```python
if old_mode == RobotMode.AUTO and new_mode == RobotMode.MANUAL:
    rospy.logwarn("⚠️ Chuyển từ AUTO → MANUAL: Invalidating task state")
    self.task_valid = False  # ❌ Invalidate task
    self.manual_intervention_flag = True
    self._pause_robot_at_current_position()  # 🛑 Stop robot
```

**Hành động:**
- ❌ Set `task_valid = False` → Mọi completion signal sẽ bị REJECT
- 🛑 Gửi lệnh stop robot
- 🏴 Đánh dấu có manual intervention

#### Case 2: MANUAL → AUTO
```python
elif old_mode == RobotMode.MANUAL and new_mode == RobotMode.AUTO:
    rospy.logwarn("✅ Chuyển từ MANUAL → AUTO: Resetting task validity")
    self.task_valid = True  # ✅ Reset validity
    self.auto_mode_start_time = rospy.get_time()  # ⏱️ Reset timer
```

**Hành động:**
- ✅ Reset `task_valid = True`
- ⏱️ Reset auto mode timer
- **Lưu ý:** Chưa clear `manual_intervention_flag` → Task sẽ phải restart

### 4. **Validation Method**

```python
def _is_task_completion_valid(self, action_name=""):
    """
    Kiểm tra xem task completion signal có hợp lệ không.
    Returns: (valid, reason_if_invalid)
    """
    # Check 1: Phải ở AUTO mode
    if self.robot_mode != RobotMode.AUTO:
        return False, f"Robot đang ở {self.robot_mode.value} mode"
    
    # Check 2: Task phải valid
    if not self.task_valid:
        return False, "Task đã bị invalidate do mode change"
    
    # Check 3: Phải ở AUTO mode đủ lâu
    auto_duration = rospy.get_time() - self.auto_mode_start_time
    if auto_duration < self.min_auto_duration:
        return False, f"Chỉ ở AUTO {auto_duration:.1f}s (cần {self.min_auto_duration}s)"
    
    # Check 4: Không có manual intervention
    if self.manual_intervention_flag:
        return False, "Có manual intervention, cần restart task"
    
    return True, ""
```

### 5. **Apply vào States**

#### Đã implement: LIFT_MAX, LIFT_MIN

**Trước:**
```python
if status == 4 and status != pre_status:
    feedback.feedback = f"Completed JackLoad, Success: True"
    # ... accept completion
```

**Sau:**
```python
if status == 4 and status != pre_status:
    # ✅ VALIDATE TRƯỚC KHI ACCEPT
    is_valid, reason = self._is_task_completion_valid("LIFT_MAX")
    if not is_valid:
        rospy.logwarn(f"⚠️ Completion rejected: {reason}")
        pre_status = status
        rate.sleep()
        continue  # ← Bỏ qua completion signal
    
    # Accept completion chỉ khi valid
    feedback.feedback = f"Completed JackLoad, Success: True"
    # ...
```

#### Cần apply: 
- ✅ LIFT_MAX
- ✅ LIFT_MIN  
- ⚠️ DOCKING_TO_HUB (cần update)
- ⚠️ GOING_TO_OUT_OF_HUB (cần update)
- ⚠️ LIFT_MAX_END (cần update)
- ⚠️ LIFT_MIN_END (cần update)
- ⚠️ CART_HOME (cần update)

## 📋 Cách Apply cho các State khác

**Template:**
```python
if status == 4 and status != pre_status:
    # ✅ ADD THIS VALIDATION
    is_valid, reason = self._is_task_completion_valid("STATE_NAME")
    if not is_valid:
        rospy.logwarn(f"⚠️ {STATE_NAME} completion rejected: {reason}")
        rospy.logwarn("⚠️ Ignoring completion signal...")
        pre_status = status
        rate.sleep()
        continue
    
    # Original code...
    feedback.feedback = f"Completed..., Success: True"
    # ...
```

**Áp dụng cho:**

1. **DOCKING_TO_HUB** (line ~960):
```python
if status == 4 and status != pre_status:
    is_valid, reason = self._is_task_completion_valid("DOCKING_TO_HUB")
    if not is_valid:
        rospy.logwarn(f"⚠️ DOCKING_TO_HUB rejected: {reason}")
        pre_status = status
        rate.sleep()
        continue
    # ... rest of code
```

2. **GOING_TO_OUT_OF_HUB** (line ~1200):
```python
if status == 4 and status != pre_status:
    is_valid, reason = self._is_task_completion_valid("GOING_TO_OUT_OF_HUB")
    if not is_valid:
        rospy.logwarn(f"⚠️ GOING_TO_OUT_OF_HUB rejected: {reason}")
        pre_status = status
        rate.sleep()
        continue
    # ... rest of code
```

3. **LIFT_MIN_END, LIFT_MAX_END, CART_HOME**: Tương tự

## 🧪 Testing

### Test Case 1: Normal Operation (Không có mode change)
```
1. AGV AUTO mode
2. Bắt đầu task DOCKING_TO_HUB
3. Task hoàn thành → status = 4
4. Validation: ✅ PASS
   - robot_mode = AUTO
   - task_valid = True
   - auto_duration >= 2s
   - no manual intervention
5. Accept completion → Chuyển state tiếp theo
```

### Test Case 2: Mode Change During Task (BUG CASE)
```
1. AGV AUTO mode, đang DOCKING_TO_HUB
2. Status = 2 (executing)
3. User chuyển MANUAL mode
   → Callback detect: AUTO → MANUAL
   → Set task_valid = False
   → Pause robot
4. User thao tác bàn nâng (lift up/down)
5. User chuyển lại AUTO mode
   → Callback detect: MANUAL → AUTO
   → Set task_valid = True
   → Reset auto_mode_start_time
   → manual_intervention_flag = True
6. SEER gửi completion signal (status = 4)
7. Validation: ❌ REJECT
   - Reason: "Có manual intervention, cần restart task"
8. AGV KHÔNG chuyển state
9. Task cần restart từ đầu
```

### Test Case 3: Quick Mode Toggle (< 2s)
```
1. AUTO mode, task executing
2. Chuyển MANUAL → AUTO rất nhanh (< 2s)
3. SEER gửi completion
4. Validation: ❌ REJECT
   - Reason: "Chỉ ở AUTO 0.5s (cần 2s)"
5. Chờ đủ 2s → validation ✅ PASS
```

## 🔍 Debugging

### Log patterns để theo dõi:

**Mode change:**
```
🔄 MODE CHANGE: auto → manual
⚠️ Chuyển từ AUTO → MANUAL: Invalidating task state
🛑 Đã gửi lệnh stop robot tại vị trí hiện tại
❌ Task completion signals sẽ bị REJECT cho đến khi quay lại AUTO
```

**Completion rejected:**
```
❌ [LIFT_MAX] Completion REJECTED: Có manual intervention trước đó, cần restart task
⚠️ LIFT_MAX completion rejected: Task đã bị invalidate do mode change
⚠️ Ignoring completion signal, waiting for valid state...
```

**Completion accepted:**
```
✅ [LIFT_MAX] Completion ACCEPTED (AUTO mode, valid task, 5.2s duration)
```

### Check biến trong runtime:
```bash
rostopic echo /{agv_name}/robot_status | grep mode
```

## 📝 Lưu ý Implementation

### 1. **robot_status format cần có:**
```json
{
  "detail_status": {
    "mode": "auto"  // hoặc "manual"
  }
}
```

Nếu format khác, sửa trong `robot_mode_callback()`.

### 2. **Cấu hình min_auto_duration:**
```python
self.min_auto_duration = 2.0  # Có thể điều chỉnh
```
- Quá nhỏ: Dễ false positive
- Quá lớn: Chậm response

### 3. **Clear manual_intervention_flag:**
Hiện tại flag này **không tự clear**. Để clear:

**Option A:** Clear khi restart task
```python
# Ở đầu execute_cb()
self.manual_intervention_flag = False
```

**Option B:** Clear sau khi hoàn thành task
```python
# Ở state DONE
if _state == MainState.DONE:
    self.manual_intervention_flag = False
```

### 4. **Stop command có thể cần customize:**
```python
def _pause_robot_at_current_position(self):
    stop_cmd = {
        "dist": 0.0,
        "vx": 0.0,
        "vy": 0.0,
        "mode": 0
    }
    self.send_json_obj(stop_cmd, msg_type=3055, req_id=9999)
```

Kiểm tra API SEER xem có cần params khác không.

## 🎯 Next Steps

1. ✅ Đã implement: LIFT_MAX, LIFT_MIN
2. ⚠️ Cần apply cho: DOCKING_TO_HUB, GOING_TO_OUT_OF_HUB, LIFT_MAX_END, LIFT_MIN_END, CART_HOME
3. 🧪 Test kỹ lưỡng với real robot
4. 📊 Monitor logs để tune `min_auto_duration`
5. 🔧 Adjust logic clear `manual_intervention_flag` nếu cần

## 📞 Support

Nếu gặp vấn đề:
1. Check logs: `rostopic echo /{agv_name}/robot_status`
2. Verify mode detection: Xem log "MODE CHANGE"
3. Check validation: Xem log "Completion REJECTED/ACCEPTED"
4. Test với các scenario khác nhau

---

**Implemented:** 2026-01-06  
**Version:** 1.0  
**File:** `matehand_action_server_base.py`
