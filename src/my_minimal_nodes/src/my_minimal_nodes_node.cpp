// 生成ros发布imu主题的代码
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <tf2/LinearMath/Quaternion.h>


// 生成c++串口初始化和读取代码
#include <iostream>
#include <string>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <stdio.h>

using namespace std;
int serial_fd = -1;

// 常见波特率 -> termios 速度常量映射，由参数 baud_rate 决定
speed_t baud_to_speed(int baud_rate)
{
    switch (baud_rate)
    {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        default:     return B115200;
    }
}

int open_serial(string port, int baud_rate)
{
    serial_fd = open(port.c_str(), O_RDWR | O_NOCTTY); // 打开串口
    if (serial_fd == -1)
    {
        cout << "Failed to open serial port!" << endl;
        return -1;
    }
    else
    {
        cout << "Serial port opened." << endl;
    }
    struct termios options; // 串口配置结构体
    tcgetattr(serial_fd, &options);
    options.c_cflag |= CLOCAL; // 忽略调制解调器状态行
    options.c_cflag |= CREAD;  // 启用接收器
    options.c_cflag &= ~CSIZE; // 字符长度掩码。取值为CS5, CS6, CS7或CS8
    options.c_cflag |= CS8;    // 8位数据位
    options.c_cflag &= ~PARENB; // 校验位
    options.c_cflag &= ~CSTOPB; // 停止位
    options.c_iflag |= IGNPAR;  // 忽略帧错误和奇偶校验错
    options.c_oflag = 0;        // 输出模式
    options.c_lflag = 0;        // 不激活终端模式
    options.c_cc[VTIME] = 0; // 读取一个字符等待1*(1/10)s
    options.c_cc[VMIN] = 1;  // 读取字符的最少个数为1
    cfsetospeed(&options, baud_to_speed(baud_rate)); // 波特率由参数决定
    cfsetispeed(&options, baud_to_speed(baud_rate));
    tcflush(serial_fd, TCIFLUSH); // 清空输入缓存区
    if (tcsetattr(serial_fd, TCSANOW, &options) != 0) // TCSANOW：不等数据传输完毕就立即改变属性
    {
        cout << "Failed to configure serial port!" << endl;
        return -1;
    }
    else
    {
        cout << "Serial port configured." << endl;
    }
    return 0;
}

// int read_serial(char *buffer, int buffer length)
// {
//     int bytes_read = 0;
//     int bytes_count = 0;
//     while (bytes_count < buffer_length)
//     {
//         bytes_read = read(serial_fd, buffer + bytes_count, buffer_length - bytes_count);
//         if (bytes_read > 0)
//         {
//             bytes_count += bytes_read;
//         }
//         else
//         {
//             cout << "串口读取失败！" << endl;
//             return -1;
//         }
//     }
//     return 0;
// }


int main(int argc, char **argv)
{
    unsigned char buffer[16];
    short ax[6] = {0};
    short gx[6] = {0};
    short sAngle[6] = {0};
    sensor_msgs::Imu imu_msg; // 声明一个名为imu_msg的imu消息

    ros::init(argc, argv, "imu_pub"); // 初始化ROS节点
    ros::NodeHandle nh;               // 创建节点句柄
    ros::NodeHandle nh_private("~");
    ros::Publisher imu_pub = nh.advertise<sensor_msgs::Imu>("imu", 1000); // 创建一个Publisher，发布名为/imu的topic，消息类型为sensor_msgs::Imu，队列长度1000
  
    // ros::Rate loop_rate(10); // 设置循环的频率为10Hz
    // 外置IMU参数（由launch传入，可在launch里改配置切换数据源）：
    // serial_port 串口设备名 / baud_rate 波特率 / frame_id IMU的TF坐标系
    string serial_port, frame_id;
    int baud_rate = 115200;
    nh_private.param<std::string>("serial_port", serial_port, "/dev/ttyUSB0");
    nh_private.param<int>("baud_rate", baud_rate, 115200);
    nh_private.param<std::string>("frame_id", frame_id, "gyro_link");
    ROS_INFO("External IMU node started: port=%s baud=%d frame_id=%s, publishing topic /imu",
             serial_port.c_str(), baud_rate, frame_id.c_str());

    open_serial(serial_port, baud_rate);

    if (serial_fd < 0)
        ROS_ERROR("Failed to open external IMU serial port: %s - node idles and retries, check device name/permissions", serial_port.c_str());

    imu_msg.header.frame_id = frame_id;   // 填充imu_msg的头部坐标系，默认gyro_link与板载IMU一致，可由launch参数修改
    imu_msg.orientation.x = 0.0;             // 填充imu_msg的四元数
    imu_msg.orientation.y = 0.0;
    imu_msg.orientation.z = 0.0;
    imu_msg.orientation.w = 1.0;

    // 协方差约定与 wheeltec_robot 板载IMU节点保持一致：横滚/俯仰不可观(1e6)，偏航可靠(1e-6)
    // 供 robot_pose_ekf 等融合节点使用
    imu_msg.orientation_covariance[0] = 1e6;
    imu_msg.orientation_covariance[4] = 1e6;
    imu_msg.orientation_covariance[8] = 1e-6;
    imu_msg.angular_velocity_covariance[0] = 1e6;
    imu_msg.angular_velocity_covariance[4] = 1e6;
    imu_msg.angular_velocity_covariance[8] = 1e-6;

    while (ros::ok())
    {
                // 串口未成功打开时不再空转刷屏，限速等待后重试
        if (serial_fd < 0)
        {
            ros::Duration(1.0).sleep();
            ros::spinOnce();
            continue;
        }

        int ret = read(serial_fd, buffer, 1);
        if (ret != 1)
        {
            // 串口无数据或读取失败：静默限速重试。
            // 原实现在此 printf("%d\r\n", ret)，串口异常时会以极高频率刷屏，现已去掉。
            ros::Duration(0.01).sleep();
            ros::spinOnce();
            continue;
        }

        if (buffer[0] == 0x55)
        {
            read(serial_fd, buffer + 1, 1);
            if (buffer[1] == 0x51)
            {
                read(serial_fd, buffer+2, 1);
                read(serial_fd, buffer+3, 1);
                read(serial_fd, buffer+4, 1);
                read(serial_fd, buffer+5, 1);
                read(serial_fd, buffer+6, 1);
                read(serial_fd, buffer+7, 1);
                read(serial_fd, buffer+8, 1);
                read(serial_fd, buffer+9, 1);
                read(serial_fd, buffer+10, 1);
                unsigned char i, sum;
                for(sum=0,i=0; i<10; i++) sum += buffer[i];
                if(buffer[i] == sum)
                {
                    memcpy(ax, buffer+2, 8);
                    // cout << "ax: " << ax[0] / 32768.0 * 16 << endl;
                    // cout << "ay: " << ax[1] / 32768.0 * 16 << endl;
                    // cout << "az: " << ax[2] / 32768.0 * 16 << endl;
                    // imu_msg.header.stamp = ros::Time::now(); // 填充imu_msg的头部时间戳
                    imu_msg.linear_acceleration.x = ax[0] / 32768.0 * 16.0 * 9.80665; // 填充imu_msg的线性加速度
                    imu_msg.linear_acceleration.y = ax[1] / 32768.0 * 16.0 * 9.80665;
                    imu_msg.linear_acceleration.z = ax[2] / 32768.0 * 16.0 * 9.80665;
                    // imu_pub.publish(imu_msg); // 发布imu消息
                }
            }
            else if (buffer[1] == 0x52)
            {
                read(serial_fd, buffer+2, 1);
                read(serial_fd, buffer+3, 1);
                read(serial_fd, buffer+4, 1);
                read(serial_fd, buffer+5, 1);
                read(serial_fd, buffer+6, 1);
                read(serial_fd, buffer+7, 1);
                read(serial_fd, buffer+8, 1);
                read(serial_fd, buffer+9, 1);
                read(serial_fd, buffer+10, 1);                unsigned char i, sum;
                for(sum=0,i=0; i<10; i++) sum += buffer[i];
                if(buffer[i] == sum)
                {
                    memcpy(gx, buffer+2, 8);
                    // cout << "gx: " << gx[0] / 32768.0 * 2000 << endl;
                    // cout << "gy: " << gx[1] / 32768.0 * 2000 << endl;
                    // cout << "gz: " << gx[2] / 32768.0 * 2000 << endl;
                    // imu_msg.header.stamp = ros::Time::now(); // 填充imu_msg的头部时间戳
                    imu_msg.angular_velocity.x = gx[0] / 32768.0 * 2000 * 3.1415926 / 180.0; // 填充imu_msg的角速度
                    imu_msg.angular_velocity.y = gx[1] / 32768.0 * 2000 * 3.1415926 / 180.0;
                    imu_msg.angular_velocity.z = gx[2] / 32768.0 * 2000 * 3.1415926 / 180.0;
                    // imu_pub.publish(imu_msg); // 发布imu消息
                }
            }
	       else if (buffer[1] == 0x53)
            {
                read(serial_fd, buffer+2, 1);
                read(serial_fd, buffer+3, 1);
                read(serial_fd, buffer+4, 1);
                read(serial_fd, buffer+5, 1);
                read(serial_fd, buffer+6, 1);
                read(serial_fd, buffer+7, 1);
                read(serial_fd, buffer+8, 1);
                read(serial_fd, buffer+9, 1);
                read(serial_fd, buffer+10, 1);                unsigned char i, sum;
                for(sum=0,i=0; i<10; i++) sum += buffer[i];
                if(buffer[i] == sum)
                {
                    memcpy(sAngle, buffer+2, 8);
            		imu_msg.header.stamp = ros::Time::now(); // 填充imu_msg的头部时间戳
                    double roll = sAngle[0] / 32768.0 * 180.0 * M_PI / 180.0; // 将角度转换为弧度
                    double pitch = sAngle[1] / 32768.0 * 180.0 * M_PI / 180.0;
                    double yaw = sAngle[2] / 32768.0 * 180.0 * M_PI / 180.0;

                    tf2::Quaternion quat;
                    quat.setRPY(roll, pitch, yaw); // 将欧拉角转换为四元数

                    imu_msg.orientation.x = quat.x(); // 填充imu_msg的四元数
                    imu_msg.orientation.y = quat.y();
                    imu_msg.orientation.z = quat.z();
                    imu_msg.orientation.w = quat.w();
                    imu_pub.publish(imu_msg); // 发布imu消息
                //     printf("R %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X \r\n", buffer[0], buffer[1], buffer[2], buffer[3], buffer[4]
                // , buffer[5], buffer[6], buffer[7], buffer[8], buffer[9], buffer[10]);
                }
                // printf("E %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X \r\n", buffer[0], buffer[1], buffer[2], buffer[3], buffer[4]
                // , buffer[5], buffer[6], buffer[7], buffer[8], buffer[9], buffer[10]);
            }
	
        }
        ros::spinOnce();          // 处理ROS的信息，比如订阅消息,并调用回调函数
        // loop_rate.sleep();        // 按照循环频率延时
    }
    close(serial_fd);
    return 0;
}
