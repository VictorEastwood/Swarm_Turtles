#!/bin/bash
# load_drivers.sh
# Set the driver directory (modify according to your actual path)

CH343_DRIVER_DIR="/home/ubuntu/Source/ch343ser_linux/driver"
CH341_DRIVER_DIR="/home/ubuntu/Source/ch341ser_linux/driver"

# 删除可能存在的错误链接
sudo rm -f /lib/modules/$(uname -r)/build

# 创建指向你内核源码目录的符号链接
# 示例： sudo ln -sf /home/ubuntu/drivers/WSL2-Linux-Kernel-linux-msft-wsl-6.6.87.2 /lib/modules/$(uname -r)/build
sudo ln -sf /home/ubuntu/Source/WSL2-Linux-Kernel-linux-msft-wsl-6.6.87.2 /lib/modules/$(uname -r)/build

# 验证链接
ls -la /lib/modules/$(uname -r)/build

# 删除旧的ch343/ch341驱动模块
sudo rm -rf /lib/modules/$(uname -r)/kernel/drivers/usb/serial/ch341.ko
sudo rm -rf /lib/modules/$(uname -r)/kernel/drivers/usb/serial/ch343.ko

# 编译并安装CH343驱动
cd $CH343_DRIVER_DIR
make clean
make
sudo make install

# 编译并安装CH341驱动
cd $CH341_DRIVER_DIR
make clean
make
sudo make install

# 更新模块依赖
sudo depmod -a

# 验证驱动是否安装成功
ls /lib/modules/$(uname -r)/kernel/drivers/usb/serial | grep ch34

# 显示是否加载成功
ls /dev/ttyCH34*
