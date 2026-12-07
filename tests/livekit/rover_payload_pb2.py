"""Protobuf message definitions for rover_payload.proto without ROS or generated code version lock."""

from google.protobuf import descriptor_pool, message_factory

_FILE_DESC_BYTES = (
    b'\n\x13rover_payload.proto\x12\x0erover.protocol"4\n\x08Vector3f\x12\x0c\n\x01x\x18\x01 \x01(\x02R\x01x\x12\x0c\n\x01y\x18\x02 \x01(\x02R\x01y\x12\x0c\n\x01z\x18\x03 \x01(\x02R\x01z"E\n\x0bQuaternionf\x12\x0c\n\x01x\x18\x01 \x01(\x02R\x01x\x12\x0c\n\x01y\x18\x02 \x01(\x02R\x01y\x12\x0c\n\x01z\x18\x03 \x01(\x02R\x01z\x12\x0c\n\x01w\x18\x04 \x01(\x02R\x01w"\xfd\x02\n\x0bRobotConfig\x12%\n\x0eschema_version\x18\x01 \x01(\rR\rschemaVersion\x12\x1f\n\x0bjoint_names\x18\x02 \x03(\tR\njointNames\x12 \n\x0cimu_frame_id\x18\x03 \x01(\tR\nimuFrameId\x12.\n\x13imu_orientation_cov\x18\x04 \x03(\x01R\x11imuOrientationCov\x12-\n\x13imu_angular_vel_cov\x18\x05 \x03(\x01R\x10imuAngularVelCov\x12+\n\x12imu_linear_acc_cov\x18\x06 \x03(\x01R\x0fimuLinearAccCov\x12=\n\x0cdepth_camera\x18\x07 \x01(\x0b2\x1a.rover.protocol.CameraInfoR\x0bdepthCamera\x129\n\nrgb_camera\x18\x08 \x01(\x0b2\x1a.rover.protocol.CameraInfoR\trgbCamera"\xdc\x01\n\nCameraInfo\x12\x19\n\x08frame_id\x18\x01 \x01(\tR\x07frameId\x12\x14\n\x05width\x18\x02 \x01(\rR\x05width\x12\x16\n\x06height\x18\x03 \x01(\rR\x06height\x12)\n\x10distortion_model\x18\x04 \x01(\tR\x0fdistortionModel\x12\x0c\n\x01d\x18\x05 \x03(\x01R\x01d\x12\x0c\n\x01k\x18\x06 \x03(\x01R\x01k\x12\x0c\n\x01r\x18\x07 \x03(\x01R\x01r\x12\x0c\n\x01p\x18\x08 \x03(\x01R\x01p\x12"\n\rdepth_scale_m\x18\t \x01(\x02R\x0bdepthScaleM"\xd8\x01\n\x07IMUData\x12I\n\x13linear_acceleration\x18\x01 \x01(\x0b2\x18.rover.protocol.Vector3fR\x12linearAcceleration\x12C\n\x10angular_velocity\x18\x02 \x01(\x0b2\x18.rover.protocol.Vector3fR\x0fangularVelocity\x12=\n\x0borientation\x18\x03 \x01(\x0b2\x1b.rover.protocol.QuaternionfR\x0borientation"\x96\x01\n\x0fEnvironmentData\x12/\n\x13temperature_celsius\x18\x01 \x01(\x02R\x12temperatureCelsius\x12/\n\x13humidity_percentage\x18\x02 \x01(\x02R\x12humidityPercentage\x12!\n\x0cpressure_hpa\x18\x03 \x01(\x02R\x0bpressureHpa"\x89\x01\n\x0cLocationData\x12!\n\x0clatitude_deg\x18\x01 \x01(\x01R\x0blatitudeDeg\x12#\n\rlongitude_deg\x18\x02 \x01(\x01R\x0clongitudeDeg\x12\x1d\n\naltitude_m\x18\x03 \x01(\x02R\taltitudeM\x12\x12\n\x04hdop\x18\x04 \x01(\x02R\x04hdop"\xf2\x03\n\x10VehicleTelemetry\x12\x1f\n\x0bsequence_id\x18\x01 \x01(\rR\nsequenceId\x12!\n\x0ctimestamp_us\x18\x02 \x01(\x04R\x0btimestampUs\x12,\n\x12joint_position_rad\x18\x03 \x03(\x02R\x10jointPositionRad\x12/\n\x14joint_velocity_rad_s\x18\x04 \x03(\x02R\x11jointVelocityRadS\x12&\n\x0fjoint_effort_nm\x18\x05 \x03(\x02R\rjointEffortNm\x12)\n\x03imu\x18\x06 \x01(\x0b2\x17.rover.protocol.IMUDataR\x03imu\x12D\n\x11magnetic_field_ut\x18\x07 \x01(\x0b2\x18.rover.protocol.Vector3fR\x0fmagneticFieldUt\x12F\n\x0benvironment\x18\x08 \x01(\x0b2\x1f.rover.protocol.EnvironmentDataH\x00R\x0benvironment\x88\x01\x01\x12=\n\x08location\x18\t \x01(\x0b2\x1c.rover.protocol.LocationDataH\x01R\x08location\x88\x01\x01B\x0e\n\x0c_environmentB\x0b\n\t_location"\xbd\x02\n\nDepthFrame\x12\x1f\n\x0bsequence_id\x18\x01 \x01(\rR\nsequenceId\x12!\n\x0ctimestamp_us\x18\x02 \x01(\x04R\x0btimestampUs\x12\x14\n\x05width\x18\x03 \x01(\rR\x05width\x12\x16\n\x06height\x18\x04 \x01(\rR\x06height\x129\n\x08encoding\x18\x05 \x01(\x0e2\x1d.rover.protocol.DepthEncodingR\x08encoding\x12A\n\x0bcompression\x18\x06 \x01(\x0e2\x1f.rover.protocol.CompressionTypeR\x0bcompression\x12+\n\x11uncompressed_size\x18\x07 \x01(\rR\x10uncompressedSize\x12\x12\n\x04data\x18\x08 \x01(\x0cR\x04data*R\n\x0fCompressionType\x12\x14\n\x10COMPRESSION_NONE\x10\x00\x12\x13\n\x0fCOMPRESSION_LZ4\x10\x01\x12\x14\n\x10COMPRESSION_ZSTD\x10\x02*M\n\rDepthEncoding\x12\x14\n\x10ENCODING_UNKNOWN\x10\x00\x12\x12\n\x0eENCODING_16UC1\x10\x01\x12\x12\n\x0eENCODING_32FC1\x10\x02b\x06proto3'
)

_POOL = descriptor_pool.Default()
try:
    _FILE_DESC = _POOL.FindFileByName("rover_payload.proto")
except KeyError:
    _FILE_DESC = _POOL.AddSerializedFile(_FILE_DESC_BYTES)

Vector3f = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.Vector3f"))
Quaternionf = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.Quaternionf"))
RobotConfig = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.RobotConfig"))
CameraInfo = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.CameraInfo"))
IMUData = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.IMUData"))
EnvironmentData = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.EnvironmentData"))
LocationData = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.LocationData"))
VehicleTelemetry = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.VehicleTelemetry"))
DepthFrame = message_factory.GetMessageClass(_POOL.FindMessageTypeByName("rover.protocol.DepthFrame"))

COMPRESSION_NONE = 0
COMPRESSION_LZ4 = 1
COMPRESSION_ZSTD = 2

ENCODING_UNKNOWN = 0
ENCODING_16UC1 = 1
ENCODING_32FC1 = 2
