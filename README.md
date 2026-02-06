# SEER 1000 Workspace

ROS workspace for SEER 1000 AGV control system.

## 📦 Clone Repository

```bash
# Clone với tất cả submodules
git clone --recursive https://gitlab.com/seer1000/seer_1000_ws.git

# Hoặc clone trước rồi init submodules sau
git clone https://gitlab.com/seer1000/seer_1000_ws.git
cd seer_1000_ws
git submodule update --init --recursive
```

## 🔄 Làm việc với Submodules

### Hiểu về Submodule

> **Quan trọng:** Repo chính chỉ lưu **con trỏ (pointer)** đến một commit cụ thể của submodule, KHÔNG phải code của submodule.

### Cập nhật Submodules

| Mục đích | Lệnh |
|----------|------|
| Lấy submodule theo commit mà repo chính đang trỏ | `git submodule update --init --recursive` |
| Lấy commit **mới nhất** từ remote của submodule | `git submodule update --remote` |
| Cập nhật một submodule cụ thể | `cd src/<submodule> && git pull` |

### Quy trình Commit khi thay đổi Submodule

```bash
# Bước 1: Commit trong submodule
cd src/<submodule_name>
git add -A
git commit -m "Your commit message"
git push

# Bước 2: Cập nhật reference trong repo chính (BẮT BUỘC!)
cd ../..  # Quay về repo chính
git add src/<submodule_name>
git commit -m "Update <submodule_name> submodule"
git push
```

⚠️ **Nếu bỏ qua Bước 2**, người khác clone repo sẽ nhận submodule ở commit cũ!

### Commit tất cả Submodules cùng lúc

```bash
# Commit tất cả submodules
git submodule foreach 'git add -A && git commit -m "Your message" || true'
git submodule foreach 'git push || true'

# Cập nhật references trong repo chính
git add -A
git commit -m "Update all submodules"
git push
```

### Kiểm tra trạng thái Submodules

```bash
# Xem submodules nào có thay đổi
git status

# Xem chi tiết từng submodule
git submodule status

# Hoặc dùng script quick_check.sh
./quick_check.sh
```

## 🏗️ Build

```bash
cd ~/seer_1000_ws
catkin_make
source devel/setup.bash
```

## 📁 Cấu trúc Submodules

| Submodule | Mô tả |
|-----------|-------|
| `src/agv_arduino_ros` | Arduino ROS interface |
| `src/agv_common_library` | Common libraries |
| `src/agv_msgs` | Custom ROS messages |
| `src/agv_seer_actions` | SEER action definitions |
| `src/agv_seer_common_library` | SEER common library |
| `src/agv_seer_status` | SEER status monitoring |
| `src/config_moxa` | Moxa configuration |
| `src/fastech_io` | Fastech I/O control |
| `src/gen_map` | Map generation |
| `src/run_multiple_seer` | Multi-SEER launcher |
| `src/seer_adapter` | SEER adapter node |
| `src/std_stamped_msgs` | Standard stamped messages |

## ❓ FAQ

**Q: Tại sao sau khi clone, submodule không có code?**
```bash
git submodule update --init --recursive
```

**Q: Làm sao để lấy commit mới nhất của tất cả submodules?**
```bash
git submodule update --remote
```

**Q: Commit của submodule trên GitLab khác với local?**
- Đảm bảo đã push submodule
- Đảm bảo đã commit reference trong repo chính và push

---

*Last updated: January 2026*
