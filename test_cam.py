import pyrealsense2 as rs
import numpy as np
import cv2

# Cấu hình pipeline để stream dữ liệu
pipeline = rs.pipeline()
config = rs.config()

# Lấy thông tin thiết bị đang kết nối
pipeline_wrapper = rs.pipeline_wrapper(pipeline)
pipeline_profile = config.resolve(pipeline_wrapper)
device = pipeline_profile.get_device()
device_product_line = str(device.get_info(rs.camera_info.product_line))

print(f"Đã tìm thấy camera: {device_product_line}")

# Bật luồng dữ liệu Depth và Color (độ phân giải 640x480, 30 fps)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

# Khởi động camera
pipeline.start(config)

try:
    print("Đang đọc luồng hình ảnh. Nhấn phím 'q' để thoát.")
    while True:
        # Chờ các khung hình (frames) đến từ camera
        frames = pipeline.wait_for_frames()
        
        # Lấy frame chiều sâu và frame màu
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()

        if not depth_frame or not color_frame:
            continue

        # Chuyển đổi dữ liệu thô sang mảng numpy để xử lý với OpenCV
        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())

        # Phủ màu cho ảnh depth để mắt người dễ quan sát (heatmap)
        # Hệ số alpha điều chỉnh độ sáng/tương phản của bản đồ chiều sâu
        depth_colormap = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET)

        # Đảm bảo 2 ảnh có cùng số kênh màu trước khi ghép (chỉ cần nếu kích thước khác nhau)
        depth_colormap_dim = depth_colormap.shape
        color_colormap_dim = color_image.shape

        # Ghép 2 ảnh cạnh nhau theo chiều ngang
        if depth_colormap_dim == color_colormap_dim:
            images = np.hstack((color_image, depth_colormap))
        else:
            # Nếu độ phân giải khác nhau thì resize lại trước khi ghép
            images = color_image

        # Hiển thị cửa sổ
        cv2.namedWindow('RealSense D435i', cv2.WINDOW_AUTOSIZE)
        cv2.imshow('RealSense D435i', images)

        # Nhấn phím 'q' để thoát vòng lặp
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

finally:
    # Dừng luồng dữ liệu một cách an toàn khi thoát
    pipeline.stop()
    cv2.destroyAllWindows()