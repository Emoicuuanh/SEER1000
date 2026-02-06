#!/usr/bin/env python3
import subprocess
import time
import os
import re
import glob
from datetime import datetime, timedelta

# Địa chỉ cần ping
TARGETS = {
    "Arduino": "192.168.0.80",
    "Moxa": "192.168.0.1",
    "SEER": "192.168.0.100",
    "Moxa-Server": "192.86.10.191",
    "Moxa-testLocal": "192.86.10.2"
}

# Thư mục lưu log
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "network_logs")
os.makedirs(LOG_DIR, exist_ok=True)

# Cấu hình
LOG_DURATION_HOURS = 1  # Mỗi file log 1 tiếng
LOG_RETENTION_DAYS = 3  # Xóa log sau 3 ngày

def get_log_filename(start_time):
    """Tạo tên file log dựa trên thời gian bắt đầu và kết thúc"""
    end_time = start_time + timedelta(hours=LOG_DURATION_HOURS)
    start_str = start_time.strftime('%Y-%m-%d_%H-%M-%S')
    end_str = end_time.strftime('%Y-%m-%d_%H-%M-%S')
    return os.path.join(LOG_DIR, f"network_ping_{start_str}_to_{end_str}.txt")

def delete_old_logs():
    """Xóa các file log cũ hơn 3 ngày"""
    try:
        cutoff_time = datetime.now() - timedelta(days=LOG_RETENTION_DAYS)
        log_files = glob.glob(os.path.join(LOG_DIR, "network_ping_*.txt"))
        
        deleted_count = 0
        for log_file in log_files:
            file_mtime = datetime.fromtimestamp(os.path.getmtime(log_file))
            if file_mtime < cutoff_time:
                os.remove(log_file)
                deleted_count += 1
                print(f"Deleted old log: {os.path.basename(log_file)}")
        
        if deleted_count > 0:
            print(f"Total deleted: {deleted_count} log file(s)")
    except Exception as e:
        print(f"Error deleting old logs: {e}")

def ping_host(ip_address):
    """Ping một địa chỉ IP và trả về thời gian phản hồi (ms)"""
    try:
        # Sử dụng ping với count=1, timeout=2s
        result = subprocess.run(
            ['ping', '-c', '1', '-W', '2', ip_address],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=3
        )
        
        if result.returncode == 0:
            # Parse output để lấy thời gian
            # Format: time=XX.XX ms
            match = re.search(r'time[=<](\d+\.?\d*)\s*ms', result.stdout)
            if match:
                return float(match.group(1))
            return 0.0  # Thành công nhưng không parse được time
        else:
            return None  # Ping failed
            
    except subprocess.TimeoutExpired:
        return None  # Timeout
    except Exception as e:
        print(f"Error pinging {ip_address}: {e}")
        return None

def log_ping_results(log_file):
    """Ping tất cả các địa chỉ và ghi log"""
    timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    log_lines = []
    
    log_lines.append(f"[{timestamp}] ")
    
    for name, ip in TARGETS.items():
        ping_time = ping_host(ip)
        
        if ping_time is not None:
            status = f"{name}({ip}): {ping_time:.2f}ms"
        else:
            status = f"{name}({ip}): TIMEOUT/FAIL"
        
        log_lines.append(status)
    
    # Ghép thành một dòng
    log_entry = " | ".join(log_lines) + "\n"
    
    # Ghi vào file
    try:
        with open(log_file, 'a') as f:
            f.write(log_entry)
            f.flush()
        print(log_entry.strip())
    except Exception as e:
        print(f"Failed to write log: {e}")

def main():
    """Main function - chạy ping liên tục"""
    print(f"Starting network ping monitor...")
    print(f"Log directory: {LOG_DIR}")
    print(f"Log duration: {LOG_DURATION_HOURS} hour(s) per file")
    print(f"Log retention: {LOG_RETENTION_DAYS} days")
    print(f"Targets: {', '.join([f'{k}={v}' for k, v in TARGETS.items()])}")
    print("Press Ctrl+C to stop\n")
    
    # Xóa log cũ khi khởi động
    print("Checking for old logs to delete...")
    delete_old_logs()
    print("")
    
    try:
        while True:
            # Tính thời điểm bắt đầu file log (làm tròn giờ)
            now = datetime.now()
            file_start_time = now.replace(minute=0, second=0, microsecond=0)
            file_end_time = file_start_time + timedelta(hours=LOG_DURATION_HOURS)
            
            # Tạo tên file log
            current_log_file = get_log_filename(file_start_time)
            
            # Tạo file mới với header nếu chưa có
            if not os.path.exists(current_log_file):
                with open(current_log_file, 'w') as f:
                    f.write("=" * 120 + "\n")
                    f.write("Network Ping Monitor Log\n")
                    f.write(f"Period: {file_start_time.strftime('%Y-%m-%d %H:%M:%S')} to {file_end_time.strftime('%Y-%m-%d %H:%M:%S')}\n")
                    f.write("=" * 120 + "\n\n")
                print(f"\n📝 New log file created: {os.path.basename(current_log_file)}\n")
            
            # Ghi log cho đến khi hết thời gian của file
            while datetime.now() < file_end_time:
                log_ping_results(current_log_file)
                time.sleep(3)  # Ping mỗi 3 giây
            
            # Đóng file hiện tại và ghi footer
            with open(current_log_file, 'a') as f:
                f.write(f"\n[{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}] Log period ended\n")
                f.write("=" * 120 + "\n\n")
            
            print(f"\n✅ Log file completed: {os.path.basename(current_log_file)}\n")
            
            # Xóa log cũ sau mỗi lần chuyển file
            delete_old_logs()
            
    except KeyboardInterrupt:
        print("\n\nStopping network monitor...")
        # Ghi footer vào file cuối cùng
        try:
            now = datetime.now()
            file_start_time = now.replace(minute=0, second=0, microsecond=0)
            current_log_file = get_log_filename(file_start_time)
            with open(current_log_file, 'a') as f:
                f.write(f"\n[{now.strftime('%Y-%m-%d %H:%M:%S')}] Monitor stopped by user\n\n")
        except:
            pass

if __name__ == '__main__':
    main()
