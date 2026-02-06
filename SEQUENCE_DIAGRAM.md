# SEER_1000_WS System Sequence Diagram

## Tổng quan hệ thống

Hệ thống SEER_1000_WS là hệ thống điều khiển AGV (Automated Guided Vehicle) sử dụng ROS (Robot Operating System) với kiến trúc Action-based và continuous status monitoring.

## Các thành phần chính

- **External Server**: Server bên ngoài gửi mission và nhận status
- **Mission Manager**: Điều phối toàn bộ mission, quản lý workflow
- **Update Status**: Module đọc status từ SEER robot qua socket
- **Control System**: Giám sát hệ thống và gửi status lên server
- **Move Action**: Action server xử lý di chuyển đến waypoint
- **Hub Action**: Action server xử lý lấy/đặt pallet (jack up/down)
- **Charger Action**: Action server xử lý docking vào trạm sạc
- **Fastech IO**: Module điều khiển IO (jack, sensors, v.v.)
- **SEER Robot**: Robot vật lý SEER1000

---

## Luồng hoạt động chính

```mermaid
sequenceDiagram
    participant Server as External Server
    participant MM as Mission Manager
    participant US as Update Status
    participant CS as Control System
    participant MA as Move Action
    participant HA as Hub Action
    participant CA as Charger Action
    participant IO as Fastech IO
    participant SEER as SEER Robot

    Note over Server,SEER: 1. SYSTEM INITIALIZATION
    US->>SEER: Connect Socket (Status Port)
    US->>US: Subscribe mission_cancel_done
    US->>US: Subscribe mission_manager_status
    MM->>MM: Initialize Action Server<br/>(/{agv_name}/mission_server)
    MM->>MM: Initialize Action Client
    MA->>MA: Initialize Move Action Server<br/>(/{agv_name}/move)
    HA->>HA: Initialize Hub Action Server<br/>(/{agv_name}/hub)
    CA->>CA: Initialize Charger Action Server<br/>(/{agv_name}/docking_charger)
    IO->>SEER: Initialize Ethernet IO Connection

    Note over Server,SEER: 2. STATUS MONITORING LOOP (Continuous)
    loop Every Status Update (~100ms)
        SEER-->>US: Robot Status (Socket msg_type: 3004)
        SEER-->>US: Robot Pose (x, y, theta)
        SEER-->>US: Battery Status (voltage, percentage)
        SEER-->>US: Jack Status (up/down)
        SEER-->>US: IO Status (sensors, outputs)
        SEER-->>US: Task Status (running/idle/error)
        US->>US: Parse & Process Status Data
        US->>MM: Publish /{agv_name}/robot_status
        US->>MM: Publish /{agv_name}/robot_mode
        US->>MA: Publish /{agv_name}/status_code
        US->>HA: Publish /{agv_name}/status_code
        US->>CA: Publish /{agv_name}/status_code
        US->>HA: Publish /{agv_name}/jack_status
        US->>MM: Publish /{agv_name}/robot_pose
        US->>CS: Publish /{agv_name}/battery_status
    end

    Note over Server,SEER: 3. MISSION EXECUTION FLOW
    Server->>MM: Send Mission JSON<br/>Topic: /{agv_name}/mission_from_server
    MM->>MM: Parse Mission JSON<br/>{mission_id, actions[], params}
    MM->>MM: Extract Actions List<br/>[move, hub, charger, etc.]
    MM->>MM: Set running_mission_id
    MM->>Server: Publish Mission Started<br/>/{agv_name}/mission_manager_status
    
    rect rgb(200, 220, 255)
        Note over MM,SEER: ACTION EXECUTION LOOP
        loop For Each Action in Mission
            MM->>MM: Get Action:<br/>- type: move/hub/charger<br/>- params: waypoint/mode/etc.
            MM->>Server: Update Progress<br/>{action_num}/{total_action}
            
            alt Action Type = "move"
                MM->>MA: Send Action Goal<br/>- waypoint_name<br/>- speed<br/>- move_mode (forward/backward)
                activate MA
                MA->>MA: Validate Parameters<br/>Check waypoint exists
                MA->>MA: Build JSON Template<br/>(3051_send_move_template.json)
                MA->>SEER: Send Move Command<br/>Socket msg_type: 3051<br/>{waypoint, speed, mode}
                SEER-->>MA: ACK Response
                
                loop Monitor Move Progress
                    SEER-->>US: Task Status Update<br/>(running/arrived/error)
                    US->>MA: Publish /{agv_name}/status_code
                    MA->>MA: Check Task Status:<br/>- status = 1 (running)<br/>- status = 2 (arrived)<br/>- status = 3 (error)
                    MA->>MM: Send Feedback<br/>progress: X%
                    MM->>Server: Update Mission Progress
                    
                    alt Robot at EMG
                        US->>MA: Publish EMG Status
                        MA->>SEER: Send Cancel Task<br/>msg_type: 3003
                        MA->>MM: Return Failed<br/>error: "EMG_STOP"
                        MM->>Server: Mission Failed
                    end
                end
                
                alt Move Success (Status = 2)
                    SEER-->>US: Arrived at Waypoint
                    US->>MA: Publish status_code: 2
                    MA->>MA: Set Result: Success
                    MA->>MM: Return Action Result<br/>success: true
                    deactivate MA
                else Move Failed (Status = 3)
                    SEER-->>US: Move Error
                    US->>MA: Publish status_code: 3
                    MA->>SEER: Send Cancel Task<br/>msg_type: 3003
                    MA->>MM: Return Action Result<br/>success: false
                    deactivate MA
                    MM->>Server: Mission Failed
                end
                
            else Action Type = "hub"
                MM->>HA: Send Action Goal<br/>- action: hub_in/hub_out<br/>- distance: 0.5m
                activate HA
                HA->>HA: Validate Parameters
                HA->>HA: Get Current Pose
                
                alt hub_in (Lấy pallet)
                    HA->>SEER: Move Forward<br/>(distance: 0.5m)
                    loop Wait Move Complete
                        SEER-->>US: Task Status
                        US->>HA: Publish status_code
                        HA->>HA: Check Status = 2
                    end
                    
                    HA->>IO: Jack Up Command<br/>Set Output: Jack_Up = 1
                    IO->>SEER: Send IO Command<br/>(Fastech Protocol)
                    loop Wait Jack Up Complete
                        SEER-->>US: Jack Status
                        US->>HA: Publish jack_status
                        HA->>HA: Check jack_status = "up"
                    end
                    
                    HA->>HA: Calculate Backward Distance
                    HA->>SEER: Move Backward<br/>(distance: 0.5m)
                    loop Wait Move Complete
                        SEER-->>US: Task Status
                        US->>HA: Publish status_code
                        HA->>HA: Check Status = 2
                    end
                    
                    HA->>MM: Return Success<br/>hub_in complete
                    
                else hub_out (Đặt pallet)
                    HA->>SEER: Move Forward<br/>(distance: 0.5m)
                    loop Wait Move Complete
                        SEER-->>US: Task Status
                        US->>HA: Publish status_code
                    end
                    
                    HA->>IO: Jack Down Command<br/>Set Output: Jack_Down = 1
                    IO->>SEER: Send IO Command
                    loop Wait Jack Down Complete
                        SEER-->>US: Jack Status
                        US->>HA: Publish jack_status
                        HA->>HA: Check jack_status = "down"
                    end
                    
                    HA->>SEER: Move Backward<br/>(distance: 0.5m)
                    loop Wait Move Complete
                        SEER-->>US: Task Status
                        US->>HA: Publish status_code
                    end
                    
                    HA->>MM: Return Success<br/>hub_out complete
                end
                deactivate HA
                
            else Action Type = "charger"
                MM->>CA: Send Action Goal<br/>- charger_waypoint<br/>- charging_time
                activate CA
                CA->>CA: Load Template JSON<br/>(3051_send_move_template.json)
                CA->>CA: Build Docking Params
                CA->>SEER: Send Docking Command<br/>msg_type: 3051<br/>{waypoint, docking_mode}
                
                loop Monitor Charging
                    SEER-->>US: Charging Status<br/>(docking/charging/complete)
                    US->>CA: Publish status_code
                    US->>CA: Publish battery_status
                    CA->>CA: Check:<br/>- Docked successfully<br/>- Battery charging<br/>- Time elapsed
                    CA->>MM: Send Feedback<br/>charging: X%
                end
                
                alt Charging Complete
                    CA->>SEER: Undock Command
                    CA->>MM: Return Success<br/>charging complete
                    deactivate CA
                else Charging Failed
                    CA->>MM: Return Failed<br/>error: "DOCKING_FAILED"
                    deactivate CA
                end
            end
            
            MM->>MM: Increment action_num<br/>current_action_num++
            MM->>Server: Update Progress<br/>{action_num}/{total_action}
        end
    end
    
    Note over Server,SEER: 4. MISSION COMPLETION
    MM->>MM: All Actions Complete
    MM->>MM: Set last_completed_mission_id
    MM->>MM: Reset running_mission_id = ""
    MM->>MM: Reset current_action_num = 0
    MM->>Server: Mission Done<br/>Topic: /{agv_name}/mission_manager_status<br/>{progress: "done", mission_id}
    Server-->>MM: ACK Mission Complete
    
    Note over Server,SEER: 5. EMERGENCY & CANCEL HANDLING
    alt Emergency Stop (EMG Button Pressed)
        SEER-->>US: EMG Status<br/>(robot_status: "EMG")
        US->>MA: Publish /{agv_name}/robot_status: "EMG"
        US->>HA: Publish /{agv_name}/robot_status: "EMG"
        US->>CA: Publish /{agv_name}/robot_status: "EMG"
        
        par Action Servers Cancel
            MA->>SEER: Send Cancel Task<br/>msg_type: 3003
            MA->>MM: Action Aborted
        and
            HA->>SEER: Send Cancel Task<br/>msg_type: 3003
            HA->>MM: Action Aborted
        and
            CA->>SEER: Send Cancel Task<br/>msg_type: 3003
            CA->>MM: Action Aborted
        end
        
        MM->>MM: Mission Failed
        MM->>Server: Mission Cancelled<br/>{progress: "cancel", reason: "EMG"}
        
    else External Stop Command (from Server)
        Server->>MM: Send STOP Command<br/>Topic: /{agv_name}/request_start_mission<br/>{command: "STOP"}
        MM->>MM: Set force_reset = True
        MM->>MM: Cancel Active Goal<br/>mission_client.cancel_goal()
        MM->>US: Publish /{agv_name}/mission_cancel_done<br/>{data: "done"}
        US->>US: Reset cancel_mission_flag
        MM->>MM: Reset all variables:<br/>- running_mission_id = ""<br/>- current_action_num = 0
        MM->>Server: Mission Cancelled<br/>{progress: "cancel"}
        Server-->>MM: ACK Cancel Done
    end

    Note over Server,SEER: 6. CONTINUOUS SYSTEM MONITORING
    loop Every Monitor Cycle
        CS->>MM: Subscribe /{agv_name}/mission_manager_status
        CS->>US: Subscribe /{agv_name}/robot_status
        CS->>CS: Aggregate System State:<br/>- Robot status<br/>- Mission progress<br/>- Battery level<br/>- Error flags
        CS->>Server: Send Robot State Update<br/>{status, position, battery}
        CS->>Server: Send Mission Progress<br/>{mission_id, action_num, progress}
        CS->>Server: Send Error/Warning Logs<br/>{timestamp, level, message}
    end
```

---

## Chi tiết các Message Types (SEER Protocol)

### Socket Communication với SEER Robot

| Msg Type | Direction | Description | Data Format |
|----------|-----------|-------------|-------------|
| 3051 | PC → Robot | Send Move Command | JSON: waypoint, speed, mode |
| 3052 | Robot → PC | Move Command Response | ACK/NACK |
| 3003 | PC → Robot | Cancel Task | Empty payload |
| 3004 | Robot → PC | Robot Status | JSON: pose, battery, task_status |
| 3020 | PC → Robot | Set IO Output | JSON: output_id, value |
| 3021 | Robot → PC | IO Status | JSON: inputs[], outputs[] |

---

## ROS Topics

### Published by Update Status (`update_status_common.py`)
- `/{agv_name}/robot_status` - StringStamped: {"status": "RUNNING/PAUSED/EMG/ERROR"}
- `/{agv_name}/robot_mode` - StringStamped: {"mode": "AUTO/MANUAL"}
- `/{agv_name}/robot_pose` - PoseStamped: {x, y, z, orientation}
- `/{agv_name}/battery_status` - BatteryState: {voltage, percentage}
- `/{agv_name}/status_code` - StringStamped: Task status code (1=running, 2=arrived, 3=error)
- `/{agv_name}/jack_status` - StringStamped: {"status": "up/down"}
- `/{agv_name}/agv_io` - StringStamped: IO states
- `/{agv_name}/cancel_mission_flag` - StringStamped: Cancel flag

### Published by Mission Manager (`mission_manager.py`)
- `/{agv_name}/mission_manager_status` - StringStamped: Mission progress
- `/{agv_name}/mission_cancel_done` - StringStamped: Cancel done signal

### Subscribed by Mission Manager
- `/{agv_name}/mission_from_server` - StringStamped: Mission JSON from server
- `/{agv_name}/robot_status` - StringStamped: Robot status
- `/{agv_name}/robot_mode` - StringStamped: Robot mode
- `/{agv_name}/request_start_mission` - StringStamped: Start/Stop commands

---

## Action Servers

### Move Action Server
- **Action Name**: `/{agv_name}/move`
- **Action Type**: `MissionAction`
- **Goal Parameters**:
  - `waypoint_name`: Tên điểm đến
  - `speed`: Tốc độ di chuyển (m/s)
  - `move_mode`: "forward" hoặc "backward"
- **Feedback**: Progress percentage
- **Result**: Success/Failed with error message

### Hub Action Server
- **Action Name**: `/{agv_name}/hub`
- **Action Type**: `MissionAction`
- **Goal Parameters**:
  - `action`: "hub_in" (lấy pallet) hoặc "hub_out" (đặt pallet)
  - `distance`: Khoảng cách di chuyển (m)
- **Steps**:
  1. Move forward
  2. Jack up/down
  3. Move backward
- **Result**: Success/Failed

### Charger Action Server
- **Action Name**: `/{agv_name}/docking_charger`
- **Action Type**: `MissionAction`
- **Goal Parameters**:
  - `charger_waypoint`: Vị trí trạm sạc
  - `charging_time`: Thời gian sạc (seconds)
- **Steps**:
  1. Docking to charger
  2. Wait for charging complete
  3. Undocking
- **Result**: Success/Failed

---

## Mission JSON Format

```json
{
  "mission_id": "M001",
  "robot_id": "SEER1000_01",
  "actions": [
    {
      "action_num": 1,
      "action_type": "move",
      "action_name": "goto_pickup",
      "params": {
        "waypoint": "WP_001",
        "speed": 1.0,
        "mode": "forward"
      }
    },
    {
      "action_num": 2,
      "action_type": "hub",
      "action_name": "pickup_pallet",
      "params": {
        "action": "hub_in",
        "distance": 0.5
      }
    },
    {
      "action_num": 3,
      "action_type": "move",
      "action_name": "goto_dropoff",
      "params": {
        "waypoint": "WP_002",
        "speed": 0.8,
        "mode": "forward"
      }
    },
    {
      "action_num": 4,
      "action_type": "hub",
      "action_name": "dropoff_pallet",
      "params": {
        "action": "hub_out",
        "distance": 0.5
      }
    }
  ]
}
```

---

## Error Handling

### Robot Status States
- **RUNNING**: Robot đang thực hiện task
- **WAITING**: Robot chờ lệnh mới
- **PAUSED**: Robot bị tạm dừng
- **EMG**: Emergency stop activated
- **ERROR**: Robot gặp lỗi

### Recovery Procedures
1. **EMG Stop**: 
   - Cancel all running actions
   - Wait for EMG release
   - Resume or restart mission

2. **Task Failed**:
   - Retry action (max 3 times)
   - If still failed, abort mission
   - Notify server

3. **Communication Lost**:
   - Reconnect socket (max 10 retries)
   - If reconnect fails, shutdown node

---

## System Architecture Diagram

```
┌─────────────────────────────────────────────────────────────┐
│                     External Server                          │
│                  (Mission Scheduler)                         │
└────────────────┬────────────────────────────────────────────┘
                 │ HTTP/WebSocket
                 │ Mission JSON
                 ▼
┌─────────────────────────────────────────────────────────────┐
│                    ROS NETWORK                               │
│  ┌────────────────────────────────────────────────────┐     │
│  │           Mission Manager                           │     │
│  │  - Parse mission                                    │     │
│  │  - Call action servers                              │     │
│  │  - Track progress                                   │     │
│  └──┬──────────────────────┬──────────────────────┬───┘     │
│     │                      │                      │          │
│     ▼                      ▼                      ▼          │
│  ┌─────────┐          ┌─────────┐          ┌──────────┐    │
│  │  Move   │          │   Hub   │          │ Charger  │    │
│  │ Action  │          │ Action  │          │  Action  │    │
│  └────┬────┘          └────┬────┘          └─────┬────┘    │
│       │                    │                      │          │
│       └────────────────────┼──────────────────────┘          │
│                            ▼                                 │
│                   ┌─────────────────┐                        │
│                   │  Update Status  │                        │
│                   │  - Socket comm  │                        │
│                   │  - Publish data │                        │
│                   └────────┬────────┘                        │
└────────────────────────────┼─────────────────────────────────┘
                             │ Socket (TCP)
                             ▼
                    ┌─────────────────┐
                    │   SEER Robot    │
                    │  - Navigation   │
                    │  - IO Control   │
                    │  - Status       │
                    └─────────────────┘
```

---

## Ghi chú
- Tất cả communication với SEER robot sử dụng TCP socket với binary protocol
- ROS topics sử dụng `StringStamped` để bao gồm timestamp
- Action servers có auto-restart (respawn=true) để tăng độ tin cậy
- System hỗ trợ multi-robot với namespace `/{agv_name}/`

---

*Tài liệu này được tạo tự động từ phân tích source code SEER_1000_WS workspace*
