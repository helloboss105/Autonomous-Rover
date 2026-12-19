"""Optional Raspberry Pi camera publisher. Requires Picamera2 on the Pi."""
import io,time,rclpy
from picamera2 import Picamera2
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from PIL import Image
rclpy.init()
node=rclpy.create_node('osr_pi_camera')
pub=node.create_publisher(CompressedImage,'/mission/jpeg',qos_profile_sensor_data)
camera=Picamera2()
camera.configure(camera.create_video_configuration(main={'size':(640,360),'format':'RGB888'},controls={'FrameRate':12.0}))
camera.start()
try:
    while rclpy.ok():
        request=camera.capture_request()
        try:
            stamp=node.get_clock().now()
            pixels=request.make_array('main')
            buf=io.BytesIO()
            Image.fromarray(pixels[:,:,::-1]).save(buf,format='JPEG',quality=78)
        finally:request.release()
        msg=CompressedImage();msg.header.stamp=stamp.to_msg()
        msg.header.frame_id='camera_optical';msg.format='jpeg';msg.data=buf.getvalue()
        pub.publish(msg);rclpy.spin_once(node,timeout_sec=0.)
finally:
    camera.stop();node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
