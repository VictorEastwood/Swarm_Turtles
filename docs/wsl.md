
# WSL Setup Instructions

打开控制面板，进入“程序和功能”，点击左侧的“启用或关闭Windows功能”，确保已启用以下选项：
- 适用于Linux的Windows子系统
- 虚拟机平台
- Windows Hypervisor平台

打开网络和internet设置->网络和共享中心->更改适配器设置，找到连接激光雷达的网络适配器，点击属性，找到“Internet协议版本4（TCP/IPv4）”，双击打开，在弹出的窗口中选择“使用下面的IP地址”，将IP地址设置为:
- IP地址:192.168.1.5
- 子网掩码:255.255.255.0
- 默认网关:192.168.1.1

打开WSL设置，进入“网络”选项卡，把网络连接方式改为“桥接网络”。

```bash
Get-NetFirewallHyperVVMSetting | Format-Table Name, InstanceID -AutoSize
```

```bash
----                                   ----------
{40E0AC32-46A5-438A-A0B2-2B479E8F2E90} MSFT|FW|FirewallHyperVVMSetting|{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}
```

```bash
Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
```

```bash
Get-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' 
```

```bash
Name                  : {40E0AC32-46A5-438A-A0B2-2B479E8F2E90}
Enabled               : NotConfigured
DefaultInboundAction  : Allow
DefaultOutboundAction : NotConfigured
LoopbackEnabled       : NotConfigured
AllowHostPolicyMerge  : NotConfigured
```


```shell
usbipd list
```

```shell
usbipd bind --busid 3-4 --force
```

```shell
usbipd attach --wsl --busid 3-4
```
